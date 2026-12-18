import gtsam as gt 
import numpy as np 

from ...sensor_events import RangeObservation, TimedIMUSample
from ...custom_terminal import print 
from ...interfaces import Anchors, Pose
from ...estimator_clock import NANOSECONDS_PER_SECOND
from ...config import (ANCHOR_POS_UNCERTAINTY_M,
                       IMU_ACCEL_INITIAL_BIAS_MG, IMU_ACCEL_INITIAL_BIAS_STD_MG,
                       IMU_ACCEL_WALK_COV_MG2_PER_S, IMU_GYRO_WALK_COV_MDPS2_PER_S,
                       IMU_ACCEL_NOISE_INFLATION, IMU_GYRO_NOISE_INFLATION, INITIAL_YAW_STD_DEG,
                       FG_SMOOTHER_LAG_S, USER_HEIGHT_M)
ANCHORS = Anchors()

### Defining noise models
# GTSAM factors use SI units: m-based spatial units and radians for angular quantities.
# Pose converts the posterior angles back to degrees at the public boundary.
ANCHOR_POS_NOISE = gt.noiseModel.Diagonal.Sigmas([ANCHOR_POS_UNCERTAINTY_M] * 3)
RANGING_NOISE = gt.noiseModel.Isotropic.Sigma(1, 0.15)  # m
INITIAL_VELOCITY_NOISE = gt.noiseModel.Isotropic.Sigma(3, 0.01)  # m/s; stationary bootstrap
CONSTANT_VELOCITY_NOISE = gt.noiseModel.Isotropic.Sigma(3, 0.5)  # m/s; deliberately loose
# Initial pose prior, body-frame rotation (x, y, z) then position. Pitch/roll: 2deg (from gravity, LSM6 attitude err is 1.5).
# Yaw (z, ~world z while level): no absolute reference, tags start roughly facing +X; the loose std lets ranges + IMU motion correct it.
# Position left free in the expected ~~area of anchors (set by the ranges).
INITIAL_POSE_NOISE = gt.noiseModel.Diagonal.Sigmas([np.deg2rad(2)] * 2 + [np.deg2rad(INITIAL_YAW_STD_DEG)] + [50] * 3)
# Constant-velocity odometry: rotation (rad) then translation (m). Very loose, except on z where less movement is expected.
CONSTANT_VEL_ODOMETRY_NOISE = gt.noiseModel.Diagonal.Sigmas([0.05, 0.05, 0.05, 0.5, 0.5, 0.2])
# Pedometer 
STEP_LENGTH_M = 0.414 * USER_HEIGHT_M  # Usual height-based step length approximation
STEP_PIECE_NOISE_FLOOR_M = 0.1         # Independent per-piece error: pace changes within the window, step timing
# Relative std of the step length.
# Conservative because the step length is uncertain and the error is shared by every step. Steps are a weak global anchor. 
PEDOMETER_STEP_LENGTH_REL_STD = 0.20

GRAVITY_M_S2 = 9.80665  # m/s^2
MG_TO_M_PER_S2 = GRAVITY_M_S2 / 1000
MDPS_TO_RAD_PER_S = 0.001*np.pi/180
IMU_ACCEL_INITIAL_BIAS = IMU_ACCEL_INITIAL_BIAS_MG  * MG_TO_M_PER_S2
IMU_ACCEL_WALK_COV = IMU_ACCEL_WALK_COV_MG2_PER_S * MG_TO_M_PER_S2**2
IMU_GYRO_WALK_COV = IMU_GYRO_WALK_COV_MDPS2_PER_S * MDPS_TO_RAD_PER_S**2
IMU_ACCEL_INITIAL_BIAS_STD = IMU_ACCEL_INITIAL_BIAS_STD_MG * MG_TO_M_PER_S2
IMU_INTEGRATION_COVAR = (1e-4)**2 * np.eye(3) # m^2. Uncertainty from the discrete numerical integration method, hardware independent. Same value as the GTSAM examples (1e-8 m^2).

### Conditioning debug: keeps a copy of the full graph and prints the condition number of its whitened Jacobian A.
# Dense SVD, so cost grows ~states^3: only active for the first CONDITIONING_MAX_STATES states. Always prints if an update fails.
PRINT_CONDITIONING = False
CONDITIONING_MAX_STATES = 150
CONDITIONING_PERIOD = 10   # Print every N states
KEY_DIMS = {'x': 6, 'v': 3, 'b': 6, 'a': 3, 't': 3}  # Tangent dimension per variable type (x = [rot, pos])


class FactorGraph: 
    def __init__(self, range_observations:list[RangeObservation], prior_ypr:tuple[float, float, float], initial_state_time_ns:int, imu_accel_covar_density_mg2_s:float | None = None, imu_gyro_covar_density_mdps2_s:float | None = None,
                 imu_gyro_initial_bias_mdps:np.ndarray | None = None, imu_gyro_initial_bias_std_mdps:np.ndarray | None = None):
        """
        Factor Graph based 3D pose estimator.
        - range_observations: Range observations used to initialize the graph; at least 3 anchors are required to fully initialize the prior position.
        - prior_ypr: prior (yaw, pitch, roll) attitude on initialization **[deg]**
            - Expected in the **IMU convention** (as IMU.get_attitude()): Z=Yaw, X=Pitch, Y=Roll
            - Will be converted internally to radians and to the gtsam.Rot3.Ypr convention (Z=Yaw, Y=Pitch, X=Roll)
        - imu_accel_covar_density_mg2_s: accelerometer measurement covariance density in (mg^2)*s
        - imu_gyro_covar_density_mdps2_s: gyroscope measurement covariance density in (mdps^2)*s
        - imu_gyro_initial_bias_mdps: initial gyroscope bias in mdps (3,), required with an IMU
        - imu_gyro_initial_bias_std_mdps: per-axis std of the initial gyroscope bias in mdps (3,), required with an IMU
        - initial_state_time_ns: EstimatorClock timestamp of the initial graph state
        NOTE on units:
        - All internal angle units are **radians**
        - All spatial units are **m-based** 
            - IMU samples, covariance densities, the gyro bias and the attitude prior are converted from mg/mdps/deg-based units at the graph boundary.
        """
        self.last_state_time_ns = initial_state_time_ns
        self._initial_state_time_ns = initial_state_time_ns  # Origin of the smoother's key timestamps

        ## Graph trackers
        self._state_counter = -1   # How many state nodes have been added to the graph
        self.seen_anchors = set()  # Anchors we have previously seen; to avoid re-adding prior factors
        # iSAM2 inside a sliding window: keys older than the lag are marginalized into a linear prior on the window.
        # Per-key calculateEstimate*/marginalCovariance are read directly from the smoother, so no step copies the whole window.
        isam_params = gt.ISAM2Params()
        isam_params.findUnusedFactorSlots = True  # Reuse slots freed by marginalization, or the factor array keeps growing
        # As of Dec 12 using QR for now, more robust to poor conditionning (loose position with tight IMU), which Cholesky can't handle on sliding window marginalization 
        # I'll retry Cholesky once IMU is calibrated. If still not possible, we'll keep QR and use a smaller window for deployment. 
        # In any case, using QR costs a constant factor more per elimination.
        isam_params.setFactorization("QR")
        isam_params.setRelinearizeThreshold(0.01) 
        isam_params.relinearizeSkip = 1 
        
        self.smoother = gt.IncrementalFixedLagSmoother(FG_SMOOTHER_LAG_S, isam_params)
        # Conditioning debug copies of everything given to iSAM (see PRINT_CONDITIONING)
        self._debug_graph = gt.NonlinearFactorGraph()
        self._debug_values = gt.Values()

        ## Initializing graph 
        initial_state_key = self.state_counter 
        graph = gt.NonlinearFactorGraph() 
        initial_values = gt.Values()
        # Defining IMU objects if present 
        if imu_accel_covar_density_mg2_s is not None and imu_gyro_covar_density_mdps2_s is not None:
            if imu_gyro_initial_bias_mdps is None or imu_gyro_initial_bias_std_mdps is None:
                raise ValueError("An initial gyro bias and its std are required when the factor graph is initialized with an IMU")
            # Inflation factors scale the std, so the covariances scale by their square
            self.imu_accel_covar_density = imu_accel_covar_density_mg2_s * np.eye(3) * (IMU_ACCEL_NOISE_INFLATION * MG_TO_M_PER_S2)**2
            self.imu_gyro_covar_density = imu_gyro_covar_density_mdps2_s * np.eye(3) * (IMU_GYRO_NOISE_INFLATION * MDPS_TO_RAD_PER_S)**2
            gyro_initial_bias = np.asarray(imu_gyro_initial_bias_mdps, dtype=float) * MDPS_TO_RAD_PER_S
            gyro_initial_bias_std = np.asarray(imu_gyro_initial_bias_std_mdps, dtype=float) * MDPS_TO_RAD_PER_S
            self.pim  = self._create_imu_pim_obj(initial_state_key, graph, initial_values, gyro_initial_bias, gyro_initial_bias_std) # PreintegratedCombinedMeasurements object, used for IMU pre-integration.
        # Initializing the state by locking rotation and position 
        # Internal state tracker is a NavState for Pose3 and Velocity. Public access is the pose() property, which formats it into a Pose container.
        self._state = self._insert_init_prior(initial_state_key, graph, initial_values, prior_ypr, range_observations)

    ### Properties
    @property
    def state_counter(self)->int:
        self._state_counter += 1 
        return self._state_counter 

    @property
    def pose(self) -> Pose:
        """The posterior `Pose` in it's corresponding units after running the estimator, or the last estimate if we didn't run it yet"""
        position = self._state.position()  # 1D array [x, y, z]
        rot = self._state.attitude().ypr() # 1D array [yaw, pitch, roll]
        return Pose(position[0], position[1], position[2], heading=np.rad2deg(rot[0]), pitch=np.rad2deg(rot[1]), roll=np.rad2deg(rot[2]), covar=self.covars)

    ### -------------------------------------------------- EXTERNAL METHODS USED BY estimator.py --------------------------------------------------
    
    def advance_to(self, state_boundary_ns:int, imu_start_sample:TimedIMUSample | None,
                   imu_data:list[TimedIMUSample], range_observations:list[RangeObservation],
                   previous_range_observations:list[RangeObservation] = ()):
        """
        Creates a new state in the FG, linked to the previous by a motion factor and supported by external measurements if available.
        Optimizes the graph and internal data with the posterior.
        This function should be called every STATE_INTERVAL seconds by estimator.py

        ``range_observations`` are attached to the new state, ``previous_range_observations``
        (acquired just after the previous boundary) to the previous one.

        ``imu_start_sample`` is held from the prior state boundary until the
        first item in ``imu_data``.  It is ``None`` only before IMU bootstrap
        or when no IMU is configured, in which case the constant-velocity
        fallback is used.
        """
        if imu_start_sample is not None and not hasattr(self, "pim"):
            raise ValueError("IMU samples were provided to a factor graph initialized without IMU covariance densities")
        # state_boundary_ns is the timestamp of the new cadence state, not
        # the first/last IMU sample or a range timestamp.  The coordinator owns
        # measurement validity; this only protects the graph's state timeline.
        state_start_ns = self.last_state_time_ns
        dt_s = self._prepare_new_state(state_boundary_ns)
        
        ## Initialize the new section of the graph and the new state
        graph = gt.NonlinearFactorGraph()
        initial_values = gt.Values()

        new_state_id = self.state_counter
        x_new = gt.symbol('x', new_state_id)
        v_new = gt.symbol('v', new_state_id)

        ## Motion factor 
        if imu_start_sample is None:
            self._add_constant_velocity_link(new_state_id, graph, initial_values, dt_s)
        else:
            self._add_imu_link(
                new_state_id,
                graph,
                initial_values,
                state_start_ns,
                state_boundary_ns,
                imu_start_sample,
                imu_data,
            )

        ## External measurements
        previous_neighbor_keys = self._add_ranging_data(new_state_id - 1, graph, initial_values, previous_range_observations)
        self._add_ranging_data(new_state_id, graph, initial_values, range_observations)

        ## Updating graph and internal data with the posterior
        # Neighbor keys of the previous state get its time, so they are marginalized in the same step as that state
        self._update_isam(graph, initial_values, new_state_id, {key: state_start_ns for key in previous_neighbor_keys})
        self._read_posterior(new_state_id)

    def pedometer_update(self, piece_state_ids:list[int], steps:int):
        """
        Constrains the distance walked over a pedometer window.
        - piece_state_ids: state ids splitting the window in ~1-step pieces, first = window start, last = window end
        - steps: steps counted over the window

        Steps are spread evenly in time: piece k gets dₖ = steps · STEP_LENGTH_M · (its states / window states).
        Over ~1 step the chord between the piece's end states ~ the walked arc, even in turns, so each piece is a range.
        The range is 3D, but ~XY on level ground since the horizontal distance>>vertical. At most, it shortens the XY slightly. 
        Since this is a weak constraint, it should still << noise. Stairs/ramps break this, but not for this use case anyways. 

        The step length error is shared by all pieces, but separate factors treat their errors as independent,
        which would make the window's total length √N too confident. Each piece's std is inflated by √N to compensate:
        σₖ = √( N · rel² · dₖ² + σ_η² ), N pieces, rel = PEDOMETER_STEP_LENGTH_REL_STD, σ_η = STEP_PIECE_NOISE_FLOOR_M.
        """
        if piece_state_ids[-1] != self._state_counter:
            raise ValueError(f"Pedometer window must end on the newest state ({self._state_counter}), got {piece_state_ids[-1]}")
        n_pieces = len(piece_state_ids) - 1
        window_states = piece_state_ids[-1] - piece_state_ids[0]
        graph = gt.NonlinearFactorGraph()
        for start_id, end_id in zip(piece_state_ids[:-1], piece_state_ids[1:]):
            distance = steps * STEP_LENGTH_M * (end_id - start_id) / window_states
            sigma = np.sqrt(n_pieces * (PEDOMETER_STEP_LENGTH_REL_STD * distance)**2 + STEP_PIECE_NOISE_FLOOR_M**2)
            graph.add(gt.RangeFactorPose3(gt.symbol('x', start_id), gt.symbol('x', end_id), distance,
                                          gt.noiseModel.Isotropic.Sigma(1, sigma)))
        self._update_isam(graph, gt.Values(), self._state_counter)
        self._read_posterior(self._state_counter)
    
    def custom_odometry_update():
        pass

    ### -------------------------------------------------- INTERNAL COMPUTATION METHODS --------------------------------------------------
    def _read_posterior(self, state_id:int):
        """Updates the internal state, bias and covariance from the newest state's posterior. Only reads the specified keys for efficiency."""
        x, v = gt.symbol('x', state_id), gt.symbol('v', state_id)
        self._state = gt.NavState(self.smoother.calculateEstimatePose3(x), self.smoother.calculateEstimateVector(v))
        if hasattr(self, "pim"):
            # If IMU, updating bias 
            self._bias = self.smoother.calculateEstimateConstantBias(gt.symbol('b', state_id))
            self.pim.resetIntegrationAndSetBias(self._bias)
        # Updating covariance (m^2)
        covariance = self.smoother.marginalCovariance(x)
        self.covars = (
            covariance[3, 3],
            covariance[4, 4],
            covariance[5, 5],
            covariance[3, 4],
            covariance[3, 5],
            covariance[4, 5],
        )

    def _update_isam(self, graph, initial_values, state_id:int, key_times_ns:dict[int, int] | None = None):
        """
        Solver update plus the conditioning debug (see PRINT_CONDITIONING), which also prints if the update fails.
        Every new key is stamped with the time of the state it belongs to, so the smoother marginalizes it with that state:
        the current state time (self.last_state_time_ns) by default, or its EstimatorClock time in key_times_ns.
        Anchors are re-stamped on every update: they are shared by all states and their factors/values are added
        only once (see seen_anchors), so they must never leave the window. Re-stamping only updates the smoother's key->time
        bookkeeping, it adds no factor or value.
        """
        key_times_ns = key_times_ns or {}
        to_elapsed_s = lambda time_ns: (time_ns - self._initial_state_time_ns) / NANOSECONDS_PER_SECOND
        elapsed_s = to_elapsed_s(self.last_state_time_ns)
        # The debug copy holds the full graph, so it only matches the solver while nothing has been marginalized
        tracking = PRINT_CONDITIONING and state_id <= CONDITIONING_MAX_STATES and elapsed_s < FG_SMOOTHER_LAG_S
        if tracking:
            self._debug_graph.push_back(graph)
            self._debug_values.insert(initial_values)
        timestamps = gt.FixedLagSmootherKeyTimestampMap()
        for key in initial_values.keys():
            timestamps.insert((key, to_elapsed_s(key_times_ns[key]) if key in key_times_ns else elapsed_s))
        for anchor_id in self.seen_anchors:
            timestamps.insert((gt.symbol('a', anchor_id), elapsed_s))
        try:
            self.smoother.update(graph, initial_values, timestamps)
        except RuntimeError: # Catching errors if debug conditionning 
            if tracking:
                self._print_conditioning(f"FAILED update at state {state_id}", 'error')
            raise
        if tracking:
            self._debug_values = self.smoother.calculateEstimate() # Next update linearizes around the posterior, like iSAM
            if state_id % CONDITIONING_PERIOD == 0:
                self._print_conditioning(f"state {state_id}", 'info')

    def _print_conditioning(self, label:str, status:str):
        """
        Prints the condition number of the whitened Jacobian A of the full graph (Cholesky works on A^T A, so it sees kappa^2),
        the variables making up the weakest and strongest directions, and the smallest/largest column norms (scaling).
        """
        keys = list(self._debug_values.keys())
        ordering = gt.Ordering()
        for key in keys:
            ordering.push_back(key)
        A, _ = self._debug_graph.linearize(self._debug_values).jacobian(ordering)
        # Column labels, ex: x12[4] is the y position of state 12 (Pose3 tangent is [rot, pos])
        columns = [f"{name}[{i}]" for name in (gt.Symbol(key).string() for key in keys) for i in range(KEY_DIMS[name[0]])]
        _, s, vt = np.linalg.svd(A, full_matrices=False)
        kappa = s[0] / s[-1] if s[-1] > 0 else np.inf
        top = lambda v: ", ".join(f"{columns[i]}:{v[i]:+.2f}" for i in np.argsort(-np.abs(v))[:5])
        norms = np.linalg.norm(A, axis=0)
        print(f"Conditioning ({label}): A is {A.shape[0]}x{A.shape[1]}, kappa(A)={kappa:.2e}, kappa(A^T A)={kappa**2:.2e}\n"
              f"  weakest direction   (sv={s[-1]:.2e}): {top(vt[-1])}\n"
              f"  strongest direction (sv={s[0]:.2e}): {top(vt[0])}\n"
              f"  column norms: min {norms.min():.2e} ({columns[norms.argmin()]}), max {norms.max():.2e} ({columns[norms.argmax()]})",
              status, 'loc')

    def _insert_init_prior(self, state_key, graph, initial_values, prior_ypr:tuple[float, float, float], range_observations:list[RangeObservation])->gt.NavState:
        """
        Constrains the initial state of the graph with a rotation prior & sufficient range data to multilaterate the position.
        prior_ypr is (yaw, pitch, roll) in deg, IMU convention (see __init__).

        Only to be used in __init__! \n 
        NOTE: **Graph must be initialized while stationnary!**
        NOTE: To avoid imprecise/unstable measures, ensure anchors are geometrically separated enough to avoid ambiguity in the solution.
        """     
        x0 = gt.symbol('x', state_key)
        v0 = gt.symbol('v', state_key)
        # ROTATION PRIOR
        anchor_observations = [observation for observation in range_observations if observation.is_anchor]
        throwaway_pos = ANCHORS.get_centroid_for(*(observation.target_id for observation in anchor_observations))
        # Same ZYX decomposition, only named differently: Rot3.Ypr takes the (Z, Y, X) angles,
        # so the IMU's roll (about Y) is GTSAM's pitch and the IMU's pitch (about X) is GTSAM's roll
        yaw_z, pitch_x, roll_y = np.deg2rad(prior_ypr)
        prior_pose = gt.Pose3(gt.Rot3.Ypr(yaw_z, roll_y, pitch_x), gt.Point3(*throwaway_pos))
        graph.add(gt.PriorFactorPose3(x0, prior_pose, INITIAL_POSE_NOISE))
        initial_values.insert(x0, prior_pose)
        # Bootstrap is explicitly stationary.  This both seeds V(0) for the
        # first CombinedImuFactor and prevents an unconstrained velocity key.
        initial_velocity = np.zeros(3)
        graph.add(gt.PriorFactorVector(v0, initial_velocity, INITIAL_VELOCITY_NOISE))
        initial_values.insert(v0, initial_velocity)
        # POSITION LOCK 
        self._add_ranging_data(state_key, graph, initial_values, range_observations)
        # GETTING ESTIMATE AND UPDATING INTERNAL TRACKER
        self._update_isam(graph, initial_values, state_key)
        post_pose = self.smoother.calculateEstimatePose3(x0)
        if hasattr(self, "pim"):
            self._bias = self.smoother.calculateEstimateConstantBias(gt.symbol('b', state_key))
        covariance = self.smoother.marginalCovariance(x0)
        self.covars = (
            covariance[3, 3],
            covariance[4, 4],
            covariance[5, 5],
            covariance[3, 4],
            covariance[3, 5],
            covariance[4, 5],
        )
        return gt.NavState(post_pose, np.zeros(3))  

    def _create_imu_pim_obj(self, state_key, graph, initial, gyro_initial_bias:np.ndarray, gyro_initial_bias_std:np.ndarray):
        """
        Creates a gtsam.PreintegratedCombinedMeasurements object, which will be used to do IMU pre-integration with the CombinedImuFactor
        - gyro_initial_bias: initial gyroscope bias in rad/s
        - gyro_initial_bias_std: per-axis std of the initial gyroscope bias in rad/s
        """
        # Defining Z axis pointing up. The factor will then handle gravity measurements internally. 
        pim_params = gt.PreintegrationCombinedParams.MakeSharedU(GRAVITY_M_S2)
        # Defining covariances (noise models) 
        pim_params.setAccelerometerCovariance(self.imu_accel_covar_density)
        pim_params.setGyroscopeCovariance(self.imu_gyro_covar_density)
        pim_params.setIntegrationCovariance(IMU_INTEGRATION_COVAR) 
        pim_params.setBiasAccCovariance( IMU_ACCEL_WALK_COV * np.eye(3)) 
        pim_params.setBiasOmegaCovariance(IMU_GYRO_WALK_COV * np.eye(3)) 
        # Setting prior on IMU bias (calibration isn't perfect, this represents our confidence in it) 
        # Subsequent uses of CombinedImuFactor will allow the bias estimate to evolve through time  
        # NOTE biases will be SUBSTRACTED from readings (coherent with theory/def of 'bias')
        imu_bias = gt.imuBias.ConstantBias(IMU_ACCEL_INITIAL_BIAS, gyro_initial_bias)
        bias_noise = gt.noiseModel.Diagonal.Sigmas(np.concatenate((IMU_ACCEL_INITIAL_BIAS_STD, gyro_initial_bias_std)))
        graph.add(gt.PriorFactorConstantBias(gt.symbol('b', state_key), imu_bias, bias_noise))
        initial.insert(gt.symbol('b', state_key), imu_bias) 

        # Creating the preintegration object 
        # Using combined version as we'll use CombinedImuFactor later
        return gt.PreintegratedCombinedMeasurements(pim_params, imu_bias)

    def _prepare_new_state(self, state_boundary_ns: int) -> float:
        """Advance the graph-state clock and return its duration in seconds.

        ``state_boundary_ns`` must be the canonical EstimatorClock timestamp for
        the *new state boundary*.  It must not be a range timestamp or the first
        or last IMU sample timestamp.  A non-increasing boundary is a coordinator
        bug, so fail rather than silently omitting a scheduled graph state.
        """
        if state_boundary_ns <= self.last_state_time_ns:
            raise ValueError(
                "FactorGraph received a non-increasing state boundary: "
                f"{state_boundary_ns} <= {self.last_state_time_ns}"
            )

        dt_s = (state_boundary_ns - self.last_state_time_ns) / NANOSECONDS_PER_SECOND
        self.last_state_time_ns = state_boundary_ns
        return dt_s

    def _add_ranging_data(self, state_key, graph, initial_values, range_observations:list[RangeObservation]): 
        """
        Adds anchor and tag range observations to a graph state without adding a prior or solving for it.
        Returns the neighbor-tag keys it inserted, so the caller can stamp them with the state's time.
        """
        #range_str = lambda ro: f"{ro.target_id}: {ro.distance_m:.3f}m"
        #print(f"Adding range observations {[range_str(ro) for ro in range_observations]}", 'info', 'loc')
        x = gt.symbol('x', state_key)
        neighbor_keys = []
        for observation in range_observations:
            target_id = observation.target_id
            distance = observation.distance_m
            if observation.is_anchor:
                anchor = gt.symbol('a', target_id)
                if target_id not in self.seen_anchors:
                    # Add a prior only the first time this anchor is observed.
                    anchor_pos = ANCHORS.anchors_dict[target_id]
                    graph.add(gt.PriorFactorPoint3(anchor, gt.Point3(*anchor_pos), ANCHOR_POS_NOISE))
                    initial_values.insert(anchor, gt.Point3(*anchor_pos))
                    self.seen_anchors.add(target_id)
                graph.add(gt.RangeFactor3D(x, anchor, distance, RANGING_NOISE))
            else: 
                # Ranging data from tags is useful only when their pose estimate is known.
                if observation.target_pose is None:
                    continue
                n_pos = observation.target_pose.coordinates
                n_cov = observation.target_pose.covar
                if n_cov is None:
                    raise ValueError(f"Tag range observation for target {target_id} has no pose covariance. This shouldn't happen, check why the task.py check didn't work.")
                # Adding the other tag's position to the graph with a special ID that tracks it's position and the state
                neighbor = gt.symbol('t', int(f'{target_id}000{state_key}')) 
                # NOTE GTSAM needs a matrix of float types or it crashes out (builds the matrix as NaN -> indeterminate system)
                # If an indeterminate system is thrown when ranging with neighbors, printing out the matrix and checking that it's invertible 
                # is a good debugging step, as gt.noiseModel.Gaussian.Covariance will attempt to invert it to get the Information Matrix
                graph.add(gt.PriorFactorPoint3(neighbor, gt.Point3(*n_pos), gt.noiseModel.Gaussian.Covariance(n_cov.astype(float)))) 
                initial_values.insert(neighbor, gt.Point3(*n_pos))
                neighbor_keys.append(neighbor)
                # Adding range data
                graph.add(gt.RangeFactor3D(x, neighbor, distance, RANGING_NOISE))
        return neighbor_keys

    def _add_imu_link(self, state_id, graph, initial_values, interval_start_ns:int,
                      interval_end_ns:int, start_sample:TimedIMUSample,
                      timed_imu_samples:list[TimedIMUSample]):
        """
        Preintegrates IMU data to add a motion factor from the previous state to the next. \n 
        The new state is initialized with a prior defined by the preintegration. 
        - state_id: Key corresponding to the new state 
        - graph: Factor Graph object 
        - initial_values: Values object related to the graph 
        """
        x_old, v_old, b_old = gt.symbol('x', state_id-1), gt.symbol('v', state_id-1), gt.symbol('b', state_id-1)
        x_new, v_new, b_new = gt.symbol('x', state_id),   gt.symbol('v', state_id),   gt.symbol('b', state_id)
        # Zero-order hold: apply each measurement from its timestamp until the
        # next sample, including both graph-state boundaries.  Consequently the
        # integrated duration is exactly ``interval_end - interval_start``.
        cursor_ns = interval_start_ns
        held_sample = start_sample
        for imu_sample in timed_imu_samples:
            self._integrate_held_imu_sample(held_sample, imu_sample.timestamp_ns - cursor_ns)
            cursor_ns = imu_sample.timestamp_ns
            held_sample = imu_sample
        self._integrate_held_imu_sample(held_sample, interval_end_ns - cursor_ns)

        # Adding pre-integrated data to the graph as a CombinedImuFactor
        # This removes the need of an independent BetweenFactor to track the bias (needed with ImuFactor)
        # while still taking into account correlations between bias drift and IMU predictions
        graph.add( gt.CombinedImuFactor(x_old, v_old, x_new, v_new, b_old, b_new, self.pim) )

        # Using IMU preintegration as initial values. Bias is set to the latest posterior (b_old).
        dead_reckoned_state = self.pim.predict(self._state, self._bias)
        initial_values.insert(x_new, dead_reckoned_state.pose())
        initial_values.insert(v_new, dead_reckoned_state.velocity())
        initial_values.insert(b_new, self._bias)

    def _integrate_held_imu_sample(self, sample: TimedIMUSample, duration_ns: int) -> None:
        """Integrate one zero-order-held IMU value for a positive duration."""
        if duration_ns < 0:
            raise ValueError("IMU samples must be chronological within a state interval")
        if duration_ns == 0:
            return
        self.pim.integrateMeasurement(
            sample.acceleration * MG_TO_M_PER_S2,
            sample.angular_velocity * MDPS_TO_RAD_PER_S,
            duration_ns / NANOSECONDS_PER_SECOND,
        )

    def _add_constant_velocity_link(self, current_state_id, graph, initial_values, dt_s: float):
        """
        Uses a constant velocity model to loosely link states with a BetweenFactorPose and uses the relative movement to seed the solver. 

        Note that this simple model cannot track rotations so the orientation is left unchanged. 
        """
        def constant_velocity_model(nav_state): 
            """
            Supposes a constant velocity to estimate the motion of the next step. 
            NOTE: When using the velocity in self.x to compute the expected delta, the result is in the global reference frame. 
            However, BetweenFactor expects a relative movement between poses, in the local frame of the body. 
            If yaw is fixed at 0, this doesn't matter, because this simple model doesn't introduce rotation and the frames stay aligned. 
            However, at any other yaw, the global expected delta needs to be mapped into the local frame to be properly applied. 
            Ex: If the yaw is fixed at 90deg and we compute a movement of (5,0,0) in the global frame, if we don't map it to the relative frame
            then BetweenFactor will apply the 5 value to the local 'x' axis, which would result in global mvt along 'y'. 
            """
            pose, vel = nav_state.pose(), nav_state.velocity()
            # Expected delta in the global reference frame 
            delta_world = gt.Point3(vel[0]*dt_s, vel[1]*dt_s, vel[2]*dt_s)
            # Mapping it to the local frame so BetweenFactor can be applied 
            # this takes the orientation of the previous pose and uses it to convert the global displacement into a local one 
            delta_body = pose.rotation().unrotate(delta_world)
            return delta_body
        x = gt.symbol('x', current_state_id)
        v = gt.symbol('v', current_state_id)
        ## Using BetweenFactor to loosely link states. This is the structural analogue of a Kalman Filter's prediction step. 
        # If we didn't have any model here, then the graph would simply have individual state estimates based on ranges, 
        # which would directly be ~equivalent to blindly trilaterating and discarding each step. 
        # Having even a loose motion model allows us to link states and smooth the global trajectory, for example, correcting sudden bad trilaterations due to NLOS. 
        # Any information is useful information to include, as long as it's even slightly relevant, as it will affect the joint posterior. 
        x_prev = gt.symbol('x', current_state_id-1) # fetching past state (corresponding to the current value of self.x)
        # Motion model
        delta_local_frame = constant_velocity_model(self._state) # Supposing constant velocity, what would be the local vector to the new state?
        relative_mvt = gt.Pose3( gt.Rot3.Ypr(0,0,0), delta_local_frame )  
        graph.add(gt.BetweenFactorPose3(x_prev, x, relative_mvt, CONSTANT_VEL_ODOMETRY_NOISE))
        initial_values.insert(x, self._state.pose().compose(relative_mvt))
        # Carry the velocity through range-only intervals so every state has a
        # valid V(k), including the path used by ``advance_to`` to form NavState.
        v_prev = gt.symbol('v', current_state_id - 1)
        previous_velocity = self._state.velocity()
        graph.add(gt.BetweenFactorVector(v_prev, v, np.zeros(3), CONSTANT_VELOCITY_NOISE))
        initial_values.insert(v, previous_velocity)
        # With an IMU, carry the bias so every state has a B(k) for a later CombinedImuFactor.
        # The between noise is the bias random walk accumulated over dt_s.
        if hasattr(self, "pim"):
            b_prev, b = gt.symbol('b', current_state_id - 1), gt.symbol('b', current_state_id)
            bias_walk_noise = gt.noiseModel.Diagonal.Sigmas(np.concatenate((
                np.full(3, np.sqrt(IMU_ACCEL_WALK_COV * dt_s)),
                np.full(3, np.sqrt(IMU_GYRO_WALK_COV * dt_s)),
            )))
            graph.add(gt.BetweenFactorConstantBias(b_prev, b, gt.imuBias.ConstantBias(), bias_walk_noise))
            initial_values.insert(b, self._bias)

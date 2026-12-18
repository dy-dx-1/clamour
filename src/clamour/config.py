import numpy as np 
"""
Defines all configuration parameters for Clamour and validates they can be used by the application. 
- Tag type, ID and UWB settings if applicable
- IMU selection
- Terminal output control 
- Saving output to CSV
- Anchor definition 
"""
### Tag type and ID 
TAG_TYPE = "Synthetic"      # Manufacturer of the tag. Bitcraze, Pozyx or Synthetic
TAG_ID = 11                # Tag IDs must be >10. This ONLY applies for BC tags. Pozyx breaks ranging when enforcing IDs, dk why, already wasted 4h+ on it. 
### DW1000 and UWB config - only applicable for Bitcraze Tags
DW1000_BUS =  0            # SPI bus where the deck is connected 
DW1000_CS  =  0            # Chip select # where  the deck is connected  
SMART_TX_POWER = True      # Enable or disable smart TX power - Only works for 6.8Mbps bitrate 
TX_POWER_CONFIG = None     # Overwrites default TX power setting if different from None. MUST be a list[int] where each element is a byte value of the 0x1E register in LSB order (ex: [0x67, 0x67, 0x67, 0x67]) 

### State estimation control 
ESTIMATOR_TYPE = "FG"     # EKF or FG (Factor Graph)
# Yaw has no absolute reference (no magnetometer): tags must start roughly facing the anchor frame's +X.
# FG initial yaw prior is 0 +/- this std; the graph corrects the residual heading error once the tag moves.
INITIAL_YAW_STD_DEG = 20.0
# FG sliding window, in seconds: states older than this are marginalized into a prior on the window.
# A run shorter than the lag behaves exactly as the full graph: if a test needs the full graph, set a lag longer than the run.
FG_SMOOTHER_LAG_S = 60 * 60.0

### Anchor definition 
# Anchors are represented by dicts in a tuple 
# Anchor IDs are expected to be >0 and <=10. Spatial coordinates are in m.
ANCHORS = ({'id': 1, 'level': 0, 'x': 4.736, 'y': 2.194, 'z': 1.213},
           {'id': 2, 'level': 0, 'x': 1.373, 'y': 5.520, 'z': 2.190},
           {'id': 3, 'level': 0, 'x': 1.372, 'y': 0.150, 'z': 0.128},
           {'id': 4, 'level': 0, 'x': 4.736, 'y': 2.194, 'z': 0.302},
           {'id': 5, 'level': 0, 'x': 0.793, 'y': 2.971, 'z': 2.190},
           {'id': 6, 'level': 0, 'x': 4.582, 'y': 6.040, 'z': 1.460},
           {'id': 7, 'level': 0, 'x': 0.223, 'y': 0.458, 'z': 2.190},
           {'id': 8, 'level': 0, 'x': 5.045, 'y': 4.194, 'z': 1.070})
ANCHOR_POS_UNCERTAINTY_M = 0.15  # +/- precision on each anchor coordinate, in m

### IMU control - Set IMU_TYPE to None for constant velocity model 
IMU_TYPE = "LSM6DSV320X" 
# The following parameters are specific to each individual hardware unit 
# Scale factors are dimensionless corrections applied to measurements in mg and mdps.
IMU_ACCEL_SCALE_FACTOR_MG = np.array([[1.0017558373609916,      0.0,                  0.0],
                                     [0.006256910346063383,    1.0018358510192535,   0.0],
                                     [-0.0050975506470306515, -0.000828014063373834, 1.0032780653565945]])
IMU_GYRO_SCALE_FACTOR_MDPS  =  np.array([[1.0,0.0,0.0],
                                    [0.0,1.0,0.0],
                                    [0.0,0.0,1.0]])
# Initial accel bias from calibration, in mg; the FG estimates its drift automatically.
IMU_ACCEL_INITIAL_BIAS_MG   = np.array([-1.9653053938720833, -14.595203153973426, -2.6589320093328133])
# The initial gyro bias and it's std dev is estimated at each startup from the stationary IMU samples (see estimator.py).

# Per-axis standard deviations of the initial accel bias in mg 
# NOTE TEMP VALUES AWAITING CALIB TODO
IMU_ACCEL_INITIAL_BIAS_STD_MG = np.array([1.5, 1.5, 1.5])
# Accelerometer and gyro bias random-walk covariance densities. These are
# variances per second and require Allan-variance analysis for calibration.
IMU_ACCEL_WALK_COV_MG2_PER_S =  0.3**2  # (mg^2)/s
IMU_GYRO_WALK_COV_MDPS2_PER_S = 10.0**2  # (mdps^2)/s
# Multipliers on the datasheet noise densities (std, so covariances scale by their square). Datasheet values are
# ideal bench figures: they leave out vibration, sample-and-hold integration error, timestamp jitter and residual
# calibration errors. TODO tune each one with NEES.
IMU_ACCEL_NOISE_INFLATION = 5.0
IMU_GYRO_NOISE_INFLATION = 5.0
# Create factors from the IMU's pedometer (see estimator.py). Requires an IMU with a step counter.
ENABLE_PEDOMETER = True
# Height of the person carrying the tag, in m. Sets the pedometer step length (~0.415 x height).
USER_HEIGHT_M = 1.75

### Output control
## Controllers - these direct the output of the estimator 
# console prints to terminal 
# csv buffers the positions and periodically (or on program exit) saves to a csv 
# Dynamic sends position updates through a socket to use with utils/dynamic_MIST.py
OUTPUTS = ["console"] # Any of "console", "csv", "dynamic"  
## Terminal - Visibility of all prints 
GEN_MSGS    = True     # Turn off/on general terminal output 
DEVICE_MSGS = True     # Turn off/on device management-related terminal output  
TDMA_MSGS   = True     # Turn off/on TDMA-related terminal output  
LOC_MSGS    = True     # Turn off/on localization-related terminal output  

### ----------------------- VALIDATION CHECKS ----------------------- ### 
assert TAG_TYPE in ("Bitcraze", "Pozyx", "Synthetic") 
assert 10<TAG_ID<0xFFFF

# Checking outputs. If adding a new one, ensure outputs/__init__.py follows
assert all(output in ["console", "csv", "dynamic"] for output in OUTPUTS)

from .tdma.timing import SCHEDULING_SLOT_COUNT 
# Each tag's proposal slot is TAG_ID & 0xFF.  SCHEDULING_SLOT_COUNT must be
# greater than the highest deployed low-byte ID; deployed low-byte IDs must be
# unique. A smaller safe count gives tags proposal opportunities more often.

# Honestly the 0xFF mask could be removed by simply enforcing tag IDs max 255, anyways low byte must be unique to avoid conflict. To consider TODO.
assert (TAG_ID & 0xFF) < SCHEDULING_SLOT_COUNT, (
    f"TAG_ID low byte {TAG_ID & 0xFF} must be smaller than SCHEDULING_SLOT_COUNT {SCHEDULING_SLOT_COUNT}"
)

assert all([1<=anc['id']<=10 for anc in ANCHORS]) # 0 is unsupported because reserved in the code for general broadcasts 

if TX_POWER_CONFIG: # If specified, TX POWER CONFIG must be list in LSB order of bytes for 0x1E register
    assert type(TX_POWER_CONFIG) == list 
    assert len(TX_POWER_CONFIG) == 4 
    assert type(TX_POWER_CONFIG[0])== int

# Estimator, only supporting EKF or Factor Graphs 
assert ESTIMATOR_TYPE in ("EKF", "FG") # these match the types accepted and expected by the class StateEstimator
assert not (ESTIMATOR_TYPE == "EKF" and IMU_TYPE is not None) # the legacy EKF is constant-velocity only; set IMU_TYPE = None
assert INITIAL_YAW_STD_DEG > 0

# IMU parameter types and shapes
# all dtypes must be floats to work well with GTSAM 
assert IMU_TYPE is None or (IMU_TYPE in ["LSM6DSV320X"])
assert isinstance(IMU_ACCEL_SCALE_FACTOR_MG, np.ndarray)
assert np.issubdtype(IMU_ACCEL_SCALE_FACTOR_MG.dtype, float)
assert IMU_ACCEL_SCALE_FACTOR_MG.shape == (3, 3)
assert isinstance(IMU_GYRO_SCALE_FACTOR_MDPS, np.ndarray)
assert np.issubdtype(IMU_GYRO_SCALE_FACTOR_MDPS.dtype, float)
assert IMU_GYRO_SCALE_FACTOR_MDPS.shape == (3, 3)
assert isinstance(IMU_ACCEL_INITIAL_BIAS_MG, np.ndarray)
assert np.issubdtype(IMU_ACCEL_INITIAL_BIAS_MG.dtype, float)
assert IMU_ACCEL_INITIAL_BIAS_MG.shape == (3,)
if ESTIMATOR_TYPE == "FG":
    assert IMU_ACCEL_INITIAL_BIAS_STD_MG is not None
    assert isinstance(IMU_ACCEL_INITIAL_BIAS_STD_MG, np.ndarray)
    assert np.issubdtype(IMU_ACCEL_INITIAL_BIAS_STD_MG.dtype, float)
    assert IMU_ACCEL_INITIAL_BIAS_STD_MG.shape == (3,)
    assert np.all(np.isfinite(IMU_ACCEL_INITIAL_BIAS_STD_MG))
    assert np.all(IMU_ACCEL_INITIAL_BIAS_STD_MG > 0)
assert isinstance(IMU_ACCEL_WALK_COV_MG2_PER_S, float)
assert isinstance(IMU_GYRO_WALK_COV_MDPS2_PER_S, float)
assert isinstance(IMU_ACCEL_NOISE_INFLATION, float) and IMU_ACCEL_NOISE_INFLATION >= 1.0
assert isinstance(IMU_GYRO_NOISE_INFLATION, float) and IMU_GYRO_NOISE_INFLATION >= 1.0
assert isinstance(ENABLE_PEDOMETER, bool)
assert not (ENABLE_PEDOMETER and IMU_TYPE is None) # the step counter is read from the IMU
assert isinstance(USER_HEIGHT_M, float) and 1.0 < USER_HEIGHT_M < 2.5

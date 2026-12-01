"""
Entry point of one simulated tag's process: runs the unmodified clamour stack on the simulated interfaces.

Clamour picks its tag and IMU from its config when its modules are imported. This process (spawned, so a fresh
interpreter) overrides them without touching clamour's code:
1. Import clamour.config alone and patch it (TAG_ID, ANCHORS, CLAMOUR_OVERRIDES). Every other clamour module reads its
   config with `from .config import X` when imported, so they all see the patched values.
2. Import clamour.clamour and replace its TAG_FACTORY and create_imu with the simulated interfaces. Clamour.start() looks
   both up when it runs. The SimulatedIMU replaces whatever IMU clamour's IMU_TYPE names; IMU_TYPE None means no IMU.
3. Run Clamour.start(), which never returns: sim.py terminates the tag's process group.

clamour.config validated its own values at import, before the patch, so validate() checks what the sim changes.
Nothing here imports clamour at module level: sim.py imports this module, and so does every spawned child.
"""
import os
import sys
import time
from contextlib import nullcontext

# Clamour modules that may be loaded before the patch: importing clamour.config loads them, and none of them reads it
PRE_PATCH_MODULES = {'clamour', 'clamour.config', 'clamour.logicalClock', 'clamour.tdma',
                     'clamour.tdma.neighborhood', 'clamour.tdma.slot_assignment', 'clamour.tdma.timing'}

def clamour_anchors_config(anchors: dict) -> tuple[dict, ...]:
    """Sim anchors {id: (x, y, z)} (m) in clamour's config.ANCHORS format."""
    return tuple({'id': anchor_id, 'level': 0, 'x': x, 'y': y, 'z': z} for anchor_id, (x, y, z) in anchors.items())

def validate(tag_ids, anchors: dict, overrides: dict) -> None:
    """Check the clamour config values the sim overrides, since clamour validated its own values before the patch."""
    import clamour.config as clamour_config
    from clamour.tdma.timing import SCHEDULING_SLOT_COUNT

    unknown = [name for name in overrides if not hasattr(clamour_config, name)]
    if unknown:
        raise ValueError(f"CLAMOUR_OVERRIDES names that aren't in clamour's config: {unknown}")
    if 'TAG_ID' in overrides or 'ANCHORS' in overrides:
        raise ValueError("TAG_ID and ANCHORS are set by the sim (config.TAGS / config.ANCHORS), not CLAMOUR_OVERRIDES")
    for tag_id in tag_ids:
        if not 10 < tag_id < 0xFFFF or (tag_id & 0xFF) >= SCHEDULING_SLOT_COUNT:
            raise ValueError(f"Tag ID {tag_id}: must be > 10 and < 0xFFFF, with id & 0xFF < {SCHEDULING_SLOT_COUNT}")
    low_bytes = [tag_id & 0xFF for tag_id in tag_ids]
    if len(set(low_bytes)) != len(low_bytes):
        raise ValueError(f"Tag IDs must have unique low bytes (id & 0xFF): {sorted(tag_ids)}")
    if not all(1 <= anchor_id <= 10 for anchor_id in anchors):
        raise ValueError(f"Anchor IDs must be in 1..10: {sorted(anchors)}")
    estimator_type = overrides.get('ESTIMATOR_TYPE', clamour_config.ESTIMATOR_TYPE)
    imu_type = overrides.get('IMU_TYPE', clamour_config.IMU_TYPE)
    if estimator_type == 'EKF' and imu_type is not None:
        raise ValueError("Clamour's EKF is constant-velocity only: set IMU_TYPE to None in CLAMOUR_OVERRIDES")

def run_tag(tag_id: int, world_address, anchors: dict, overrides: dict, pose_queue, log_path: str) -> None:
    """
    Run clamour for one simulated tag. Each estimate is put on pose_queue as
    (tag_id, monotonic time, (x, y, z) m, heading deg, 3x3 covariance list in m^2 or None).
    All output of this process and clamour's children goes to log_path.
    """
    # Own process group: sim.py stops this tag and clamour's forked children together, and Ctrl+C reaches only sim.py
    os.setpgrp()
    # Redirect at the file-descriptor level, so clamour's rich prints, its children and any C-level output all land in the log
    log = open(log_path, 'w')
    os.dup2(log.fileno(), sys.stdout.fileno())
    os.dup2(log.fileno(), sys.stderr.fileno())
    sys.stdout.reconfigure(line_buffering=True)  # Keeps `tail -f` live
    sys.stderr.reconfigure(line_buffering=True)

    early = sorted(name for name in sys.modules if name.startswith('clamour.') and name not in PRE_PATCH_MODULES)
    if early:
        raise RuntimeError(f"Clamour modules imported before the config patch would keep clamour's own config: {early}")

    # 1. Patch the config before any other clamour module reads it
    import clamour.config as clamour_config
    for name, value in {**overrides, 'TAG_ID': tag_id, 'ANCHORS': clamour_anchors_config(anchors), 'SAVE_TO_CSV': False}.items():
        setattr(clamour_config, name, value)

    # 2. Swap in the simulated interfaces
    import clamour.clamour as clamour_main
    from clamour.contextManagedQueue import ContextManagedQueue
    from clamour.interfaces.simulation_tag import SimulationTag
    from clamour.interfaces.simulated_imu import SimulatedIMU

    clamour_main.TAG_FACTORY = lambda: SimulationTag(tag_id, world_address)
    # Like the real create_imu, this runs in the estimator process, so the IMU connects to the World there
    if clamour_config.IMU_TYPE is None:
        clamour_main.create_imu = lambda: nullcontext(None)
    else:
        clamour_main.create_imu = lambda: SimulatedIMU(tag_id, world_address)

    # 3. Run clamour, forwarding every estimate to sim.py
    def on_pose(pose) -> None:
        covar = None if pose.covar is None else pose.covar.tolist()
        pose_queue.put((tag_id, time.monotonic(), tuple(pose.coordinates), pose.heading, covar))

    clamour_main.Clamour([]).start(False, on_pose, ContextManagedQueue())

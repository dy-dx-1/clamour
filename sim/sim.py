"""
Main entry point of the simulation. Run from the repo root, on Linux: python sim/sim.py

1. Builds the World from sim/config.py and serves it to the tag processes (world_server.py).
2. Spawns one process per tag, running the unmodified clamour stack on simulated interfaces (tag_process.py).
   Each tag's clamour output goes to sim_logs/tag_<id>.log (follow one live with `tail -f`).
3. Starts motion once every tag has published its first estimate, plus MOTION_START_DELAY_S.
4. Refreshes a summary table (ground truth vs latest estimate per tag) every SUMMARY_PERIOD_S. The World is a function
   of time: this loop only observes it.
5. Stops every tag's process group on Ctrl+C, after RUN_DURATION_S, or as soon as a tag process dies.

Spawned tag processes re-import this module, so it must not import clamour (other than clamour.config) at module level.
"""
import multiprocessing as mp
import os
import signal
import sys
import time
from pathlib import Path
from queue import Empty

import numpy as np

import config
from tag_process import run_tag, validate
from world import World
from world_server import serve

LOG_DIR = Path('sim_logs')
SHUTDOWN_GRACE_S = 2.0  # Between SIGTERM and SIGKILL
CLEAR_SCREEN = '\033[H\033[J' if sys.stdout.isatty() else ''

class TagStats:
    """Latest estimate of a tag and its error against ground truth."""
    def __init__(self):
        self.estimate = None          # (time, position (3,), heading deg, covariance or None)
        self.xy_error = None          # m, latest estimate vs GT at the estimate's time
        self.z_error = None           # m
        self._squared_xy_errors = []  # Since motion started, for the RMSE

    def update(self, world: World, tag_id: int, t: float, position, heading: float, covar) -> None:
        position = np.asarray(position)
        self.estimate = (t, position, heading, covar)
        error = position - world.gt_state(tag_id, t).position
        self.xy_error = float(np.linalg.norm(error[:2]))
        self.z_error = float(error[2])
        motion_start = world.motion_start()
        if motion_start is not None and t >= motion_start:
            self._squared_xy_errors.append(self.xy_error**2)

    @property
    def rmse(self) -> float | None:
        return float(np.sqrt(np.mean(self._squared_xy_errors))) if self._squared_xy_errors else None

def format_summary(world: World, stats: dict[int, TagStats], now: float, sim_start: float) -> str:
    motion_start = world.motion_start()
    if motion_start is None:
        published = sum(s.estimate is not None for s in stats.values())
        motion = f"waiting for first estimates ({published}/{len(stats)} tags)"
    elif now < motion_start:
        motion = f"starts in {motion_start - now:.1f} s"
    else:
        motion = f"running for {now - motion_start:.1f} s"
    lines = [f"Clamour sim | t = {now - sim_start:.1f} s | motion {motion} | logs in {LOG_DIR}/ | Ctrl+C to stop", "",
             f"{'Tag':>4} {'State':>8} {'GT x, y (m)':>15} {'Est x, y (m)':>15} {'xy err':>7} {'z err':>7} "
             f"{'σxy':>6} {'GT/est hdg (deg)':>17} {'Est age':>8} {'xy RMSE':>8}"]
    for tag_id, s in stats.items():
        trajectory_time = now - motion_start if motion_start is not None else -1.0
        state = 'still' if trajectory_time <= 0 else 'moving' if trajectory_time < world.trajectories[tag_id].duration else 'arrived'
        gt = world.gt_state(tag_id, now)
        gt_xy = f"{gt.position[0]:6.2f},{gt.position[1]:6.2f}"
        if s.estimate is None:
            lines.append(f"{tag_id:>4} {state:>8} {gt_xy:>15} {'no estimate yet':>15}")
            continue
        t, position, heading, covar = s.estimate
        sigma = f"{np.sqrt(covar[0][0] + covar[1][1]):6.3f}" if covar is not None else '-'
        rmse = f"{s.rmse:8.3f}" if s.rmse is not None else '-'
        lines.append(f"{tag_id:>4} {state:>8} {gt_xy:>15} {position[0]:6.2f},{position[1]:6.2f}   {s.xy_error:7.3f} "
                     f"{s.z_error:7.3f} {sigma:>6} {np.rad2deg(gt.heading):8.1f}/{heading:<8.1f} {now - t:7.1f}s {rmse:>8}")
    return CLEAR_SCREEN + '\n'.join(lines)

def stop_tags(processes) -> None:
    """Stop every tag's process group (the tag process and clamour's children): SIGTERM, then SIGKILL."""
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for process in processes:
            try:
                os.killpg(process.pid, sig)  # run_tag made each tag process its group's leader
            except ProcessLookupError:
                if process.is_alive():       # Killed before it could create its group: no children yet
                    process.kill()
        if sig == signal.SIGTERM:
            time.sleep(SHUTDOWN_GRACE_S)
    for process in processes:
        process.join()

def main() -> None:
    world = World.from_config(config)
    validate(config.TAGS, world.anchors, config.CLAMOUR_OVERRIDES)
    address = serve(world)
    LOG_DIR.mkdir(exist_ok=True)

    # Spawn: fresh interpreters, so run_tag patches clamour's config before any other clamour module loads
    context = mp.get_context('spawn')
    pose_queue = context.Queue()
    anchors = {anchor_id: tuple(float(c) for c in position) for anchor_id, position in world.anchors.items()}
    tags = {tag_id: context.Process(target=run_tag, name=f'tag-{tag_id}',
                                    args=(tag_id, address, anchors, config.CLAMOUR_OVERRIDES, pose_queue,
                                          str(LOG_DIR / f'tag_{tag_id}.log')))
            for tag_id in config.TAGS}
    stats = {tag_id: TagStats() for tag_id in config.TAGS}

    sim_start = time.monotonic()
    for process in tags.values():
        process.start()
    try:
        next_summary = sim_start
        while True:
            # Wait briefly for an estimate, then drain whatever else arrived
            try:
                report = pose_queue.get(timeout=0.05)
                while True:
                    stats[report[0]].update(world, *report)
                    report = pose_queue.get_nowait()
            except Empty:
                pass

            if world.motion_start() is None and all(s.estimate is not None for s in stats.values()):
                world.start_motion(config.MOTION_START_DELAY_S)

            dead = {tag_id: process.exitcode for tag_id, process in tags.items() if not process.is_alive()}
            if dead:
                for tag_id, exit_code in dead.items():
                    print(f"Tag {tag_id} process died (exit code {exit_code}), see {LOG_DIR / f'tag_{tag_id}.log'}")
                break

            now = time.monotonic()
            if config.RUN_DURATION_S is not None and now - sim_start >= config.RUN_DURATION_S:
                print(f"RUN_DURATION_S ({config.RUN_DURATION_S} s) reached.")
                break
            if now >= next_summary:
                print(format_summary(world, stats, now, sim_start), flush=True)
                next_summary += config.SUMMARY_PERIOD_S
    except KeyboardInterrupt:
        pass
    finally:
        print("Stopping tags...")
        stop_tags(tags.values())

if __name__ == '__main__':
    main()

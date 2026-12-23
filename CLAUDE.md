# CLAUDE.md

Guidance for working in this repository.

## What it is

TopAY (ICRA 2026, arXiv 2507.02761): trajectory planning for a differential-drive base with a 7-joint
arm (10 states). ROS 1 Noetic, C++14, catkin workspace (the repository root is the workspace).

1. `topo_prm` finds up to 6 topologically different base paths (plus one jump-point-search path).
2. `mcrrts` samples an arm path along each base path (bidirectional RRT, 0.2 s budget).
3. `moma_traj_opt` optimises each candidate in its own thread: quintic MINCO splines in yaw, arc length
   and seven joints; L-BFGS, then an augmented-Lagrangian loop that closes the final x-y error (1.0 s budget).
4. `planner.cpp` waits for the first success plus up to 100 ms, keeps the shortest trajectory in time, and
   falls back to OMPL (BiTRRT, 1 s) if every candidate fails.

## Build and run (authors' way)

`docker build -t topay .`, then `catkin_make` inside, then
`roslaunch planner benchmark_tables.launch rviz:=false` and a message on `/move_base_simple/goal`.
`start.sh` is meant to send it, but it is not executable and has a stray `─╯` after `header:`.

## Docker demo (added)

- `docker/Dockerfile.demo`: on top of the authors' image; `docker/run_demo.sh` is the default command.
- `docker/run_bench.py`: runs one launch file with a chosen number of trials and start-goal distance
  (`docker/bench.launch` includes the authors' file), prints success rate, planning time, duration, stages.
  `--slow N` runs the ROS clock N times slower than real time (`slow_clock.py`), so the time budgets are
  those of an N times faster computer.
- `docker/check_trajectories.py`: independent check (NumPy/SciPy) of limits, goal, continuity, collisions.
- `docker/per_trial_record.patch`: optional per-trial record, applied only to the copy in the image.
- `docker/verdict.py`: compares the default demo with Table II and prints `[demo] RESULT`.

No GPU or display is needed: in benchmark and ablation mode the planner makes its own maps. The
`pcl_render_node` of the launch files stops without a display; nothing depends on it in these modes.

## Notes on the code

- The printed "Avg. Path Length ... ms" is the trajectory duration in seconds, and "Plan time ... ms" is in seconds.
- `printConstraintsSituations()` rejects a trajectory for speed, acceleration, joint range or base
  clearance. It prints the arm's clearance, but the line that would reject is commented out.
- The budgets are wall-clock times, so the success rate depends on the CPU and its load.
- Table I is `ablation_*`, Table II `benchmark_*` with `startgoal_dist_range` [3, 8], [8, 15], [15, 30].
  REMANI, the baseline of Table II, is not in this repository.

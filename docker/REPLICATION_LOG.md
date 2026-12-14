---
venue: ICRA
year: 2026
repo: johnzhang3__mujoco_mpc_deploy
url: https://github.com/johnzhang3/mujoco_mpc_deploy
commit: ba86aa7
paper: Whole-Body Model-Predictive Control of Legged Robots with MuJoCo
languages: Python, C++
ros: none (ROS 1 rospy used upstream for OptiTrack; stubbed)
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/sim_go2_demo.py, docker/sim_stubs/, docker/patches/mujoco_mpc_go2.patch
base_image: ubuntu:22.04
gpu_required: "no"
data: none
demo: "Sim-in-the-loop: MuJoCo Go2 plays robot + OptiTrack for the unmodified Go2Interface (stand-up sequence, then MJPC iLQG whole-body MPC via gRPC agent_server walking to a goal)"
run_command: docker build --progress=plain -t osrr/johnzhang3__mujoco_mpc_deploy:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/johnzhang3__mujoco_mpc_deploy:demo
result: partial
result_detail: "Go2 stands up (z 0.32 m) then iLQG MPC trots to goal 1.5 m ahead (head-goal 0.010 m) and to (1.0, 0.6) (0.008 m), never falls (min upright 0.87/0.95); 1 iLQG iteration takes 56-64 ms on 3 CPUs vs the 10 ms control step (lock-step, not real time); needed 3 fixes to the authors' MJPC go2 branch"
fixes: "go2.xml PD actuators missing biastype=affine (acted as torque=60*ctrl, robot collapses); gRPC Reset seeds iLQG nominal with keyframe ctrl as the MJPC app does; Ground() raycast miss in diverged rollouts warns instead of mju_error killing agent_server; agent loads server-side task XML since the 50 MB mjb exceeds gRPC 20 MB limit; MPC start delayed to after 1 s of standing hold; stubs for unitree_sdk2py, rospy, nav_msgs, geometry_msgs and the untracked go2_constants; shallow pre-fetch of MuJoCo/Menagerie/dm_control/gRPC (full FetchContent clones took 55 min); llvm-14 for llvm-ar with clang LTO; setup.py -j$(nproc) capped to -j3; copy libmujoco.so to /usr/local/lib"
image_size: 4.7 GB
build_minutes: 17
work_minutes: 100
date: "2026-12-14"
---

## Summary

The repository is the hardware bridge between MuJoCo MPC (MJPC) and Unitree Go1/Go2 robots: it
reads joint encoders via the Unitree SDK, base pose/velocity from OptiTrack via ROS 1, feeds the
state to an MJPC agent and sends the MPC output as PD joint targets (Kp 60, Kd 5). The MPC itself
(iLQG on the full MuJoCo model, `Quadruped Flat` task) is in the authors' MJPC fork
(`johnzhang3/mujoco_mpc`, branch `go2`), which the README tells users to clone.

The real deployment needs a Go2, OptiTrack and ROS 1, so I built a headless sim-in-the-loop test:
MJPC's gRPC `agent_server` and Python API are built from the go2 branch (pinned commit e00c47a),
and a MuJoCo simulation of the Go2 replaces the robot and the mocap system. In-process stubs for
`unitree_sdk2py`, `rospy` and the message types let `src/go2interface.py` run unmodified: its
500 Hz `LowCmdWrite` callback, stand-up interpolation, mocap callbacks and state assembly are all
exercised, and the plant applies exactly the PD law encoded in its `LowCmd` messages.

Out of the box the go2 branch cannot make the Go2 stand: the PD actuators in `go2.xml` lack
`biastype="affine"`, so MuJoCo ignores `biasprm` and they act as plain torques `60*ctrl` (the
robot collapses to z = 0.07 m even when holding the home keyframe). With that fixed, plus two
robustness fixes to the gRPC server path (initial nominal controls, no hard abort on a raycast miss
in a diverged rollout), the interface stands the robot up and the iLQG MPC trots it to the goal
and stops there, for two different goals. Planning is not real time on the 3 allowed CPUs
(about 60 ms per iLQG iteration against a 10 ms control step; the demo runs lock-step), and the
hardware results of the paper cannot be checked, hence `partial`.

## Repository

- `src/go2interface.py` (`Go2Interface`: unitree_sdk2py DDS `rt/lowcmd`/`rt/lowstate`,
  `RecurrentThread` at 2 ms, stand-up sequence, rospy subscribers to `/mocap_node/Robot_2/Odom`
  and `/velocity`, `launch_mjpc_gui()` loop with MJPC `ui_agent_server`).
- `src/go1interface.py` (Go1, legacy `unitree_legged_sdk` UDP), `examples/go2.py`, `examples/go1.py`,
  `examples/mjpc_gui.py` (opens the MJPC UI; needs a display).
- `src/mocap_optitrack/`: vendored ROS 1 package (NatNet -> odometry), not built.
- `import go2_constants` in `go2interface.py` refers to a module that is not in the repository.
- No tests, no Dockerfile. MJPC go2 branch: actuator model `go2.xml`, task `task_flat.xml`
  (`agent_planner` 2 = iLQG, horizon 0.35 s, planning timestep 0.01 s).

## Steps

1. Read the README, examples and interfaces. The method lives in MJPC, so the image clones the go2
   branch of the authors' fork (pinned at e00c47a, 2025-09-04) and builds `agent_server` and
   `ui_agent_server` with clang-14/Ninja at `-j3` (all containers run with `--cpus=3`; MAKEFLAGS=-j3,
   CMAKE_BUILD_PARALLEL_LEVEL=3; MJPC's `python/setup.py` hard-codes `-j{os.cpu_count()}`, patched
   to `-j3` in the image copy).
2. First build: CMake FetchContent full-cloned MuJoCo (10 min), Menagerie + dm_control (16 min) and
   gRPC v1.60.1 with submodules (27 min), then the link failed:
   `"CMAKE_CXX_COMPILER_AR-NOTFOUND" cr lib/liblodepng.a` (clang LTO needs `llvm-ar`).
   Fix: install `llvm-14`; pre-fetch those four repositories as shallow clones at MJPC's pinned
   revisions and pass `FETCHCONTENT_SOURCE_DIR_*`. Second build: 17 min in total, OK.
3. Python API installed with `pip install --no-deps` (MJPC's `install_requires` pulls brax and
   mujoco-mjx, not needed) and `mujoco==3.2.2` (the C++ MuJoCo pinned by MJPC is 3.2.3-dev).
   First run: `agent_server: error while loading shared libraries: libmujoco.so.3.2.3` because the
   build directory was deleted; fix: copy `build/lib/*.so*` to `/usr/local/lib`.
4. Wrote `docker/sim_stubs/` (in-process topic bus for ChannelPublisher/ChannelSubscriber and
   rospy, lock-step `RecurrentThread`, LowCmd/LowState classes, `go2_constants` with the SDK's
   PosStopF/VelStopF) and `docker/sim_go2_demo.py` (MuJoCo plant: publishes `rt/lowstate` every
   2 ms and odometry/velocity every 8 ms, applies `tau = kp (q* - q) + kd (dq* - dq) + tau_ff`
   from the LowCmd, clipped to the Go2 limits 23.7/45.43 Nm, with the model actuators disabled).
5. `Agent(model=robot.model)` as in `launch_mjpc_gui` failed: `Received message larger than max
   (50406295 vs. 20971520)` (the mjb includes the Go2 meshes). Fix in the demo: `model=None`, the
   server loads its own copy of the same `task_flat.xml`.
6. The robot never walked; with 1 iLQG iteration per step it sank to z = 0.11 m even in a pure
   MJPC sim. Holding the home keyframe ctrl without MPC also collapsed it to 0.07 m:
   `actuator_force` was a constant `60*ctrl` (54, -108 Nm). The go2 `<general gainprm="60"
   biasprm="0 -60 -5"/>` lacks `biastype="affine"`, so the PD bias is ignored and the knee can only
   push one way. Fix (patch): add `biastype="affine"`; the keyframe pose then holds at 0.25 m.
7. Next, `agent_server` died with `ERROR: no group 0 geom detected by raycast` (a `mju_error` in
   `Ground()` when a rollout diverges). The gRPC `Reset` starts iLQG from ctrl = 0 (straight legs),
   while the MJPC app resets with the keyframe ctrl (`app.cc: agent->Reset(dnew->ctrl)`). Fix
   (patch): `grpc_agent_util::Reset` seeds the nominal with the keyframe ctrl. Pure MJPC sim then
   walked to the goal, but in the closed loop with the interface (planning started from the
   interface's taller stand-up pose 0.67/-1.3 rad) the server still aborted after 7 planner steps.
   Fix (patch): on a raycast miss `Ground()` warns and returns z = 0, so the diverged rollout just
   gets a high cost; 94-119 such rollouts per run are logged and rejected by the line search.
   The demo also starts planning after 1 s of the interface's 2 s standing hold.
8. `--mjpc_workers=3` avoids running 16 planner threads on 3 CPUs. The demo runs as non-root
   `USER demo` and writes `demo_metrics.json` and `agent_server.log` to a tempfile directory (or
   `$DEMO_OUT_DIR`).

## Result

Default run (goal 1.5, 0), 53 s wall time:

```
[demo] model task_flat.xml: nq=19 nu=12 timestep=0.002 substeps/2ms=1
[demo] robot lying: base z=0.071 m
service stop sport_mode success. code: 0
[demo] agent_server up: mode=Quadruped gait switch=Automatic
[demo] t=4.00s robot standing (z=0.321 m): MPC planning started
[demo] stand-up done (standup=False): base z=0.322 m, upright=1.000
[demo] t=  5.01s base=(-0.019,+0.000,0.322) head_to_goal=1.219 m upright=1.000
[demo] t=  6.01s base=(+0.541,+0.143,0.260) head_to_goal=0.675 m upright=0.975
[demo] t=  7.01s base=(+1.206,+0.061,0.297) head_to_goal=0.001 m upright=1.000
[demo] t=  8.01s base=(+1.193,+0.042,0.289) head_to_goal=0.011 m upright=1.000
...
[demo] t= 12.01s base=(+1.193,+0.042,0.274) head_to_goal=0.010 m upright=1.000
[demo] planning: 1 iLQG iteration(s) per 10 ms step, mean 63.6 ms, p95 82.8 ms
[demo] agent_server log: /tmp/go2_mpc_demo_aeffq0d9/agent_server.log (94 diverged planner rollouts reported, rejected by the line search)
[demo] final base=(+1.194,+0.045,0.273) head_to_goal=0.010 m min_height=0.209 m min_upright=0.869; metrics -> /tmp/go2_mpc_demo_aeffq0d9/demo_metrics.json
[demo] RESULT: PASS
```

Goal (1.0, 0.6): head-to-goal 0.008 m, min height 0.214 m, min upright 0.951, planning mean
62.7 ms, PASS. (The task's Position residual drives the `head` site at the front of the trunk to
the goal, so the base stops about 0.3 m short.) Runs differ slightly from one another because the
planner's thread pool is not deterministic. An earlier run of the same image, while the server
log still went to the console, also passed (head-to-goal 0.007 m, min upright 0.81 during the
first steps after the hand-over from the stand-up PD to the MPC).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/johnzhang3__mujoco_mpc_deploy.git
cd johnzhang3__mujoco_mpc_deploy
docker build --progress=plain -t osrr/johnzhang3__mujoco_mpc_deploy:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/johnzhang3__mujoco_mpc_deploy:demo
# other goal / keep outputs:
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_GOAL_X=1.0 -e DEMO_GOAL_Y=0.6 \
    -e DEMO_OUT_DIR=/out -v <out>:/out osrr/johnzhang3__mujoco_mpc_deploy:demo
```

Without `--cpus`, give the planner more threads with `-e DEMO_WORKERS=<n>`.

## Limitations / notes

- Hardware results (Go1/Go2 and OptiTrack experiments, real-time rates) cannot be checked; the
  Unitree SDK, ROS 1 and mocap paths are stubs. Only the Go2 interface is exercised; the Go1
  interface (`unitree_legged_sdk` UDP, torque actuators of the go1 branch) is not.
- The demo uses the synchronous `agent_server` in lock-step (one iLQG iteration per 10 ms of
  simulated time) instead of the asynchronous `ui_agent_server` used by `launch_mjpc_gui()`
  (needs a display). On 3 CPUs one iteration takes ~60 ms, so this is about 6x slower than real
  time; the paper's real-time planning on its hardware is not reproduced here.
- The authors' go2 branch needed three fixes (`docker/patches/mujoco_mpc_go2.patch`): the missing
  `biastype="affine"` is a real model bug (without it the Go2 model cannot stand); the other two
  make the gRPC server path behave like the MJPC app and survive diverged rollouts. Upstream
  `launch_mjpc_gui()` would also hit the 20 MB gRPC limit when it sends the Go2 model as mjb.
- `src/go2interface.py` imports `go2_constants`, which is not in the repository (stubbed with the
  Unitree SDK2 example values).
- The MPC is started after the interface's stand-up pose (0.67/-1.3 rad, 0.32 m) has been held for
  1 s; starting it while the robot is still moving made early rollouts diverge.
- CPU only; no GPU used, no neural networks.

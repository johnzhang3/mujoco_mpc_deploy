# MuJoCo MPC deploy (Go2 hardware interface) -- headless sim-in-the-loop replication image.
#
# Builds the MuJoCo MPC gRPC `agent_server` / `ui_agent_server` and Python package from the
# authors' fork (johnzhang3/mujoco_mpc, branch go2, pinned commit) and installs this repo's
# Go2 hardware interface (src/go2interface.py). The Unitree SDK2 transport, rospy and the missing
# go2_constants module are replaced by small stubs (docker/sim_stubs) so that a MuJoCo simulation
# of the Go2 plays the role of the robot + OptiTrack.
#
# Build (at most 3 parallel compile jobs):
#   docker build --progress=plain -t osrr/johnzhang3__mujoco_mpc_deploy:demo .
#
# Run the headless demo (Go2 stand-up sequence, then whole-body iLQG MPC walking to a goal;
# prints per-phase metrics and `[demo] RESULT: PASS|FAIL`):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/johnzhang3__mujoco_mpc_deploy:demo
#
# Options (environment variables): DEMO_GOAL_X / DEMO_GOAL_Y (goal in m, default 1.5 / 0.0),
#   DEMO_MPC_SECONDS (simulated MPC time, default 8), DEMO_PLANNER_ITERS (iLQG iterations per
#   10 ms control step, default 1), DEMO_WORKERS (planner threads, default 3), DEMO_OUT_DIR (where demo_metrics.json is written; default: a
#   tempfile directory).
#
# The real-robot entry point (python3 examples/go2.py) needs a Unitree Go2, unitree_sdk2py,
# an OptiTrack rig and ROS 1 and is not exercised here.

FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    MAKEFLAGS=-j3 \
    CMAKE_BUILD_PARALLEL_LEVEL=3 \
    CC=clang-14 \
    CXX=clang++-14

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential clang-14 llvm-14 cmake ninja-build git ca-certificates \
        python3 python3-dev python3-pip \
        libgl1-mesa-dev libxinerama-dev libxcursor-dev libxrandr-dev libxi-dev \
    && rm -rf /var/lib/apt/lists/*

# Authors' MuJoCo MPC fork, Go2 branch (README: "git clone https://github.com/johnzhang3/mujoco_mpc -b go2")
ARG MJPC_COMMIT=e00c47a5adb9856af2e0f24231bb3a60d5be23c4
RUN git clone -b go2 https://github.com/johnzhang3/mujoco_mpc /opt/mujoco_mpc \
    && git -C /opt/mujoco_mpc checkout ${MJPC_COMMIT}

WORKDIR /opt/mujoco_mpc
# Pre-fetch the large CMake FetchContent dependencies as shallow clones (full clones of MuJoCo,
# Menagerie, dm_control and gRPC+submodules took ~55 min) at the revisions pinned by MJPC.
RUN set -e; fetch() { mkdir -p "$1" && git -C "$1" init -q && git -C "$1" remote add origin "$2" \
        && git -C "$1" fetch -q --depth 1 origin "$3" && git -C "$1" checkout -q FETCH_HEAD; }; \
    fetch /opt/deps/mujoco https://github.com/google-deepmind/mujoco.git 088079eff0450e32b98ee743141780ed68307506; \
    fetch /opt/deps/menagerie https://github.com/google-deepmind/mujoco_menagerie.git d82891f8b6c576f9f6a9df308f3a1155ebedbc40; \
    fetch /opt/deps/dm_control https://github.com/google-deepmind/dm_control.git 774f46182140106e22725914aad3c6299ed91edd; \
    git clone -q --depth 1 -b v1.60.1 --recurse-submodules --shallow-submodules \
        https://github.com/grpc/grpc /opt/deps/grpc
# C++ build of the gRPC agent servers (remaining small deps are fetched by CMake), -j3.
RUN cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DMJPC_BUILD_GRPC_SERVICE=ON \
        -DFETCHCONTENT_SOURCE_DIR_MUJOCO=/opt/deps/mujoco \
        -DFETCHCONTENT_SOURCE_DIR_MENAGERIE=/opt/deps/menagerie \
        -DFETCHCONTENT_SOURCE_DIR_DM_CONTROL=/opt/deps/dm_control \
        -DFETCHCONTENT_SOURCE_DIR_GRPC=/opt/deps/grpc
RUN cmake --build build --target agent_server ui_agent_server -j3

# Three fixes to the go2 branch (docker/patches/mujoco_mpc_go2.patch), incremental rebuild:
#  - go2.xml: the PD actuators (gainprm 60, biasprm 0 -60 -5 = Kp 60, Kd 5 as on the robot) lack
#    biastype="affine", so MuJoCo ignores the bias and they act as torque = 60*ctrl (cannot stand);
#  - gRPC Reset: initialise the planner's nominal action with the "home" keyframe ctrl, as the
#    MJPC app does (otherwise iLQG starts from ctrl=0 = straight legs and diverges);
#  - utilities.cc Ground(): warn and return z = 0 on a raycast miss in a diverged rollout
#    instead of mju_error, which kills agent_server.
COPY docker/patches/mujoco_mpc_go2.patch /opt/patches/
RUN git apply /opt/patches/mujoco_mpc_go2.patch \
    && cmake --build build --target agent_server ui_agent_server -j3

# Python package: setup.py re-invokes cmake --build with -j$(nproc); cap it at 3 (no-op rebuild).
# MuJoCo Python matching the C++ MuJoCo pinned by MJPC (3.2.x) so mjb models load in the server.
RUN python3 -m pip install "numpy<2" "scipy<1.14" "mujoco==3.2.2" \
        "grpcio==1.60.1" "grpcio-tools==1.60.1" "protobuf>=4.21,<5" setuptools wheel \
    && sed -i 's/f"-j{os.cpu_count()}"/"-j3"/' python/setup.py \
    && cd python && python3 -m pip install --no-build-isolation --no-deps . \
    && cd /opt/mujoco_mpc && cp -a build/lib/*.so* /usr/local/lib/ && ldconfig \
    && rm -rf build python/build /opt/deps

COPY . /opt/mujoco_mpc_deploy
WORKDIR /opt/mujoco_mpc_deploy
ENV PYTHONPATH=/opt/mujoco_mpc_deploy:/opt/mujoco_mpc_deploy/docker/sim_stubs

RUN useradd -m -u 1000 demo
USER demo
CMD ["python3", "docker/sim_go2_demo.py"]

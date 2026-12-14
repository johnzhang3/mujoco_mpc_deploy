"""Headless sim-in-the-loop demo for the Go2 MuJoCo MPC deployment interface.

A MuJoCo simulation of the Unitree Go2 (the MJPC `Quadruped Flat` task model of the authors'
go2 branch) plays the robot and the OptiTrack: it publishes `rt/lowstate` and the mocap
odometry/velocity topics, and applies the PD joint commands that the unmodified
`src.go2interface.Go2Interface` writes to `rt/lowcmd` (tau = kp (q* - q) + kd (dq* - dq),
clipped to the Go2 motor torque limits). The interface first runs its stand-up sequence, then
forwards the actions of the whole-body MPC (MJPC gRPC `agent_server`, iLQG planner) that is fed
with the interface's assembled state, as `launch_mjpc_gui` does on hardware (here lock-step,
headless, with `agent_server` instead of `ui_agent_server`).

Prints per-phase metrics and `[demo] RESULT: PASS|FAIL`; writes demo_metrics.json to
$DEMO_OUT_DIR (default: a new tempfile directory).
"""
import json
import os
import pathlib
import sys
import tempfile
import time

import mujoco
import numpy as np
from geometry_msgs.msg import TwistStamped
from mujoco_mpc import agent as agent_lib
from nav_msgs.msg import Odometry

import rospy
from src.go2interface import Go2Interface
from unitree_sdk2py.core.channel import (ChannelFactoryInitialize, ChannelPublisher,
                                         ChannelSubscriber)
from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_, LowState_

# Unitree motor order (FR, FL, RR, RL) x (hip, thigh, calf)
MOTOR_JOINTS = [f"{leg}_{j}_joint" for leg in ("FR", "FL", "RR", "RL")
                for j in ("hip", "thigh", "calf")]
TAU_LIMIT = np.array([23.7, 23.7, 45.43] * 4)  # Go2 motor torque limits (Nm)
CTRL_DT = 0.002          # RecurrentThread interval in go2interface (500 Hz)
MOCAP_EVERY = 4          # OptiTrack odometry every 8 ms (125 Hz)
MPC_DT = 0.01            # agent_timestep of task_flat.xml


class SimGo2:
    """MuJoCo plant standing in for the Go2 + OptiTrack."""

    def __init__(self, model_path, pos_offset):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        # joint torques come only from the LowCmd PD law, not from the model's actuators
        self.model.actuator_gainprm[:] = 0.0
        self.model.actuator_biasprm[:] = 0.0
        self.data = mujoco.MjData(self.model)
        self.substeps = max(1, int(round(CTRL_DT / self.model.opt.timestep)))
        jids = [mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in MOTOR_JOINTS]
        self.qadr = np.array([self.model.jnt_qposadr[j] for j in jids])
        self.dadr = np.array([self.model.jnt_dofadr[j] for j in jids])
        self.pos_offset = pos_offset
        self.cmd = None
        self.lowstate_pub = ChannelPublisher("rt/lowstate", LowState_)
        self.lowstate_pub.Init()
        self.lowcmd_sub = ChannelSubscriber("rt/lowcmd", LowCmd_)
        self.lowcmd_sub.Init(self._on_lowcmd, 10)
        self.odom_pub = rospy.Publisher("/mocap_node/Robot_2/Odom", Odometry)
        self.vel_pub = rospy.Publisher("/mocap_node/Robot_2/velocity", TwistStamped)
        self.trunk = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "trunk")
        # the task's Position residual drives the "head" site (front of the trunk) to the goal
        self.head = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "head")
        self.tick = 0

    def _on_lowcmd(self, msg):
        self.cmd = msg

    def lie_down(self, joints, height):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[2] = height
        self.data.qpos[3:7] = [1, 0, 0, 0]
        self.data.qpos[self.qadr] = joints
        # settle on the ground holding the crouched pose
        for _ in range(int(1.0 / self.model.opt.timestep)):
            self._apply_pd(joints, np.zeros(12), np.full(12, 20.0), np.full(12, 1.0),
                           np.zeros(12))
            mujoco.mj_step(self.model, self.data)

    def _apply_pd(self, q_des, dq_des, kp, kd, tau_ff):
        q = self.data.qpos[self.qadr]
        dq = self.data.qvel[self.dadr]
        tau = tau_ff + kp * (q_des - q) + kd * (dq_des - dq)
        self.data.qfrc_applied[:] = 0.0
        self.data.qfrc_applied[self.dadr] = np.clip(tau, -TAU_LIMIT, TAU_LIMIT)

    def publish_sensors(self):
        state = unitree_go_msg_dds__LowState_()
        for i in range(12):
            state.motor_state[i].q = float(self.data.qpos[self.qadr[i]])
            state.motor_state[i].dq = float(self.data.qvel[self.dadr[i]])
        state.tick = self.tick
        self.lowstate_pub.Write(state)
        if self.tick % MOCAP_EVERY == 0:
            odom = Odometry()
            p = self.data.qpos[0:3] + self.pos_offset  # interface subtracts pos_offset
            q = self.data.qpos[3:7]
            odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = p
            o = odom.pose.pose.orientation
            o.w, o.x, o.y, o.z = q
            self.odom_pub.publish(odom)
            vel = TwistStamped()
            vel.twist.linear.x, vel.twist.linear.y, vel.twist.linear.z = self.data.qvel[0:3]
            vel.twist.angular.x, vel.twist.angular.y, vel.twist.angular.z = self.data.qvel[3:6]
            self.vel_pub.publish(vel)

    def step(self):
        """Apply the last LowCmd for one 2 ms control period."""
        c = self.cmd.motor_cmd
        self._apply_pd(np.array([c[i].q for i in range(12)]),
                       np.array([c[i].dq for i in range(12)]),
                       np.array([c[i].kp for i in range(12)]),
                       np.array([c[i].kd for i in range(12)]),
                       np.array([c[i].tau for i in range(12)]))
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, self.data)
        self.tick += 1

    def base(self):
        z_axis = self.data.xmat[self.trunk].reshape(3, 3)[:, 2]
        return self.data.qpos[0:3].copy(), float(z_axis[2])

    def head_pos(self):
        return self.data.site_xpos[self.head].copy()


def main():
    goal = np.array([float(os.environ.get("DEMO_GOAL_X", "1.5")),
                     float(os.environ.get("DEMO_GOAL_Y", "0.0")), 0.28])
    mpc_seconds = float(os.environ.get("DEMO_MPC_SECONDS", "8"))
    planner_iters = int(os.environ.get("DEMO_PLANNER_ITERS", "1"))
    out_dir = os.environ.get("DEMO_OUT_DIR") or tempfile.mkdtemp(prefix="go2_mpc_demo_")
    pathlib.Path(out_dir).mkdir(parents=True, exist_ok=True)

    ChannelFactoryInitialize(0)
    robot = Go2Interface(standup=True)       # unmodified repo class
    model_path = pathlib.Path(agent_lib.__file__).resolve().parent / "mjpc/tasks/quadruped/task_flat.xml"
    sim = SimGo2(model_path, robot.pos_offset)
    print(f"[demo] model {model_path.name}: nq={robot.model.nq} nu={robot.model.nu} "
          f"timestep={sim.model.opt.timestep} substeps/2ms={sim.substeps}")
    sim.lie_down(np.array(robot._targetPos_1), 0.12)
    print(f"[demo] robot lying: base z={sim.data.qpos[2]:.3f} m")

    robot.Init()
    sim.publish_sensors()
    robot.Start()

    stand_ticks = robot.duration_1 + robot.duration_2 + robot.duration_3 + 5
    mpc_ticks = int(round(mpc_seconds / CTRL_DT))
    mpc_every = int(round(MPC_DT / CTRL_DT))
    plan_times = []
    stand_height = None
    min_h, min_up = np.inf, np.inf
    traj = []

    # model=None: the server loads its own copy of the same task_flat.xml. Sending robot.model
    # (as launch_mjpc_gui does) serialises a ~50 MB mjb (Go2 meshes), above gRPC's 20 MB limit.
    workers = int(os.environ.get("DEMO_WORKERS", "3"))
    server_log_path = pathlib.Path(out_dir) / "agent_server.log"
    server_log = server_log_path.open("w")
    with agent_lib.Agent(task_id="Quadruped Flat", model=None,
                         extra_flags=[f"--mjpc_workers={workers}"],
                         subprocess_kwargs={"stdout": server_log, "stderr": server_log}) as agent:
        mpc_started = False
        print(f"[demo] agent_server up: mode={agent.get_mode()} "
              f"gait switch={agent.get_task_parameters().get('Gait switch', '?')}")
        robot.action = np.array(robot._targetPos_2)   # placeholder until the first MPC action
        mocap_pos = np.tile(goal, (robot.model.nmocap, 1))
        for k in range(stand_ticks + mpc_ticks):
            sim.publish_sensors()
            if not mpc_started and robot.percent_3 >= 0.5:
                # start planning once the robot has been holding the standing pose for 1 s
                # (1 s of PD hold remains before the interface switches to the MPC action)
                agent.reset()  # nominal plan = "home" keyframe ctrl (patched gRPC Reset)
                mpc_started = True
                print(f"[demo] t={sim.data.time:.2f}s robot standing (z={sim.data.qpos[2]:.3f} m): "
                      "MPC planning started")
            if mpc_started and k % mpc_every == 0:
                robot.update_state()
                agent.set_state(time=sim.data.time, qpos=robot.qpos, qvel=robot.qvel,
                                mocap_pos=mocap_pos)
                t0 = time.perf_counter()
                for _ in range(planner_iters):
                    agent.planner_step()
                plan_times.append(time.perf_counter() - t0)
                robot.action = agent.get_action()
            robot.lowCmdWriteThreadPtr.Tick()           # Go2Interface.LowCmdWrite
            sim.step()
            pos, up = sim.base()
            if k == stand_ticks - 1:
                stand_height = float(pos[2])
                print(f"[demo] stand-up done (standup={robot.standup}): base z={pos[2]:.3f} m, "
                      f"upright={up:.3f}")
            if k >= stand_ticks:
                min_h, min_up = min(min_h, pos[2]), min(min_up, up)
                if (k - stand_ticks) % 500 == 0:
                    d = np.linalg.norm(goal[:2] - sim.head_pos()[:2])
                    traj.append([round(float(sim.data.time), 3), *map(float, pos)])
                    print(f"[demo] t={sim.data.time:6.2f}s base=({pos[0]:+.3f},{pos[1]:+.3f},"
                          f"{pos[2]:.3f}) head_to_goal={d:.3f} m upright={up:.3f}")
        cost = agent.get_total_cost()

    server_log.close()
    diverged = server_log_path.read_text().count("Rollout divergence")
    pos, up = sim.base()
    dist = float(np.linalg.norm(goal[:2] - sim.head_pos()[:2]))
    pt = np.array(plan_times[len(plan_times) // 10:]) * 1000.0
    metrics = {
        "goal": goal.tolist(), "stand_height": stand_height, "final_pos": pos.tolist(),
        "final_head_dist_to_goal": dist, "min_height_mpc": float(min_h), "min_upright_mpc": float(min_up),
        "planner_iters_per_step": planner_iters, "plan_ms_mean": float(pt.mean()),
        "plan_ms_p95": float(np.percentile(pt, 95)), "final_total_cost": float(cost),
        "diverged_rollout_warnings": diverged,
        "trajectory": traj,
    }
    out = pathlib.Path(out_dir) / "demo_metrics.json"
    out.write_text(json.dumps(metrics, indent=2))
    print(f"[demo] planning: {planner_iters} iLQG iteration(s) per 10 ms step, "
          f"mean {pt.mean():.1f} ms, p95 {np.percentile(pt, 95):.1f} ms")
    print(f"[demo] agent_server log: {server_log_path} ({diverged} diverged planner rollouts "
          "reported, rejected by the line search)")
    print(f"[demo] final base=({pos[0]:+.3f},{pos[1]:+.3f},{pos[2]:.3f}) head_to_goal={dist:.3f} m "
          f"min_height={min_h:.3f} m min_upright={min_up:.3f}; metrics -> {out}")
    ok = (stand_height is not None and stand_height > 0.2 and dist < 0.25
          and min_h > 0.15 and min_up > 0.7)
    print(f"[demo] RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

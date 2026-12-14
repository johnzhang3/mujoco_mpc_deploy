# sim_stubs

Minimal in-process stand-ins used by `docker/sim_go2_demo.py` so that the unmodified
`src/go2interface.py` can run against a MuJoCo simulation instead of a Unitree Go2:

- `unitree_sdk2py`: only the names imported by `go2interface.py`. Channels are an in-process
  topic bus (`ChannelPublisher.Write` calls the handlers of `ChannelSubscriber`s on the same
  topic), `RecurrentThread` does not spawn a thread (the simulator calls `Tick()` every control
  period, lock-step), `RobotStateClient.ServiceSwitch` returns 0, `CRC.Crc` returns a CRC-32 of
  the motor commands. Message classes carry the fields used by the interface.
- `rospy`, `nav_msgs.msg.Odometry`, `geometry_msgs.msg.TwistStamped`: subscribers register on
  the same bus; `rospy.Publisher.publish` delivers to them (the simulated OptiTrack).
- `go2_constants`: `PosStopF` / `VelStopF` as in the Unitree SDK2 Python examples (the module
  is imported by `go2interface.py` but not tracked in the repository).

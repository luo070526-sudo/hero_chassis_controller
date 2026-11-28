# Single-joint M3508 mode

This mode is deliberately separate from the four-wheel chassis controller. The
default launch is inert, and the supplied hardware and controller parameters are
deliberately invalid lockout values. Do not start real hardware from the files in
their current state.

## Values that must be confirmed on the real setup

1. The M3508 feedback CAN ID on `can1`; enter it in
   `config/single_joint_rm_hw.yaml`.
2. The signed mechanical reduction between the motor and joint; pass it to the
   xacro/launch only after checking the encoder-to-joint direction.
3. Joint lower/upper position limits, effort limit, velocity limit, acceleration
   limit, and a position safety margin.
4. The encoder zero/offset, joint axis, physical clearance, independent emergency
   stop, and a safe method to remove power.

The actuator name `single_joint_motor` must remain identical in the rm_hw YAML
and the URDF transmission. The joint name `single_joint` must remain identical in
the URDF and controller YAML unless all references are changed together.

## Local rm_hw findings

- `rm_hw` opens an existing SocketCAN interface; it does not configure the CAN
  bitrate. Bring up `can1` at the already-confirmed 1,000,000 bit/s outside this
  launch, after the computer and CAN adapter are available.
- The local RoboMaster writer maps actuator feedback IDs `0x201` through `0x208`
  into the two grouped command frames. Confirm the actual feedback ID from the
  ESC setting and observed frames before replacing `REQUIRED_CONFIRMED_CAN_ID`.
- `type: rm_3508` selects the local coefficient table for an M3508 without its
  reducer. The real signed reduction belongs in the URDF transmission and must
  be confirmed from the mechanism; it is not copied from the four-wheel chassis.
- `loop_frequency` and `cycle_time_error_threshold` mirror the local rm_hw
  template. `thread_priority: 0` deliberately avoids claiming real-time
  scheduling until the host policy is reviewed.

## Safety interlocks

- `start_hardware` defaults to `false`, so the launch does not open `can1`.
- `configuration_confirmed` is a second independent launch interlock and also
  defaults to `false`.
- The CAN ID is a non-numeric placeholder, so rm_hw cannot parse it accidentally.
- The transmission reduction and URDF limits default to zero lockout values.
- The controller rejects zero or missing timeout, velocity, effort, acceleration,
  and invalid position limits.
- `allow_nonzero_effort` defaults to `false`.
- Stale commands, invalid feedback, invalid PID output, and outward commands at a
  position safety margin produce zero effort.

PID gains start at zero for later controlled tuning. Zero PID gains do not replace
the independent limits or emergency stop.

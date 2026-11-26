# hero_chassis_controller

ROS Noetic `ros_control` plugin for the four-wheel mecanum chassis in
[`rm_description_for_task`](https://github.com/Bluefairy-ljy/rm_description_for_task).

The controller subscribes to `/cmd_vel`, controls four wheel velocities with
independent `control_toolbox::Pid` loops, publishes `/odom`, and publishes the
`odom -> base_link` transform.

## Build

```bash
source /opt/ros/noetic/setup.bash
cd ~/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
catkin build hero_chassis_controller
source devel/setup.bash
```

## Run

```bash
roslaunch hero_chassis_controller run_simulation_and_controller.launch
```

Body-frame command:

```bash
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist \
  "{linear: {x: 0.5, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

Global-frame command:

```bash
roslaunch hero_chassis_controller run_simulation_and_controller.launch \
  command_frame:=odom
```

## PID

PID parameters are in `config/controllers.yaml`. The committed gains are
initial values and require tuning in Gazebo.

```bash
rosrun rqt_reconfigure rqt_reconfigure
rqt_plot /controller/hero_chassis_controller/pids/front_left/state/error
```

## One real motor on the existing rm_hw bench

The four-wheel controller cannot load against a one-joint `rm_hw` interface:
it normally requests four joint handles. The optional `single_joint_test`
mode uses the same velocity-error/PID/effort-clamp path for one real joint.
The original four-wheel configuration stays the default. Single-joint mode
does not publish chassis odometry and subscribes to
`/single_joint_velocity_target` (`std_msgs/Float64`, joint rad/s).
In this mode `pids/front_left` is the reused first PID slot for the single
joint; it does not refer to a front-left wheel on the bench.

1. Keep the physical power disconnect within reach. Confirm that only the
   intended motor is connected, the host `can0` is up at the motor's verified
   bitrate, and the motor feedback ID is correct. Stop any `cansend` loops or
   competing CAN command sources before starting `rm_hw`.
2. In the real bench's `rm_hw` configuration, verify the bus is `can0`, its
   motor ID matches feedback, and the exported effort joint is `single_joint`.
   Confirm whether `rm_hw` effort commands and joint velocity use N.m and
   rad/s at the joint, including mechanical reduction and sign. These are
   **not** CAN current counts and rotor rpm. The four-wheel YAML gains and
   effort limits are not valid bench settings.
3. Build the changed package in the container: `cd /workspace && source
   /opt/ros/noetic/setup.bash && catkin build hero_chassis_controller`, then
   `source /workspace/devel/setup.bash` in every new container terminal.
4. Start the *verified existing* `rm_hw` real-hardware launch with its old
   controller spawner disabled (never have two effort controllers claiming one
   joint). With real feedback available, run
   `roslaunch hero_chassis_controller load_real_single_joint_controller.launch`.
   The new controller starts with nonzero effort locked.
5. Check `rosservice call /controller_manager/list_controllers '{}'`,
   `rostopic echo -n 1 /joint_states`, and the `rm_hw` output/timeout behavior.
   Confirm the returned single-joint velocity changes with manual rotation,
   while the sent effort remains zero. Stop if this cannot be verified.
6. Only after matching the real unit/sign/limit and confirming physical stop
   and hardware watchdog, replace `maximum_wheel_speed` and
   `maximum_wheel_effort` and `single_joint_acceleration_limit` with measured
   mechanism limits, set a deliberately
   small proportional gain under `pids/front_left`, and change
   `allow_nonzero_effort` to `true`. Reload this controller by stopping and
   starting the spawner launch; YAML edits alone do not change running PID.
   Send a short, low target with `rostopic pub -r 20
   /single_joint_velocity_target std_msgs/Float64 'data: 0.2'` and publish
   `data: 0.0` while keeping its 20 Hz command stream alive to request braking
   before stopping it. The
   controller also outputs zero effort after a 0.2 s command timeout; zero
   effort is not a guaranteed active brake or emergency stop.

The extra single-joint mode does not provide position control or a dual-loop
PID. A CAN feedback freshness watchdog and a physical emergency cutoff must
be implemented or verified at the `rm_hw`/bench layer, independently of this
ROS controller. No arbitrary hardware PID gains or current limits are shipped.

## Test

```bash
catkin build hero_chassis_controller
catkin run_tests hero_chassis_controller
catkin_test_results build/hero_chassis_controller
```

Use CLion from a terminal that has sourced ROS and the workspace. Attach the
debugger to `gzserver` to debug the loaded controller plugin.

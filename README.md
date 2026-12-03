# hero_chassis_controller

ROS Noetic 控制组项目：四轮麦克纳姆底盘控制器、单关节实物电机实验与双环 PID 研究。

## 第三次考核：电机驱动与实物调试

本部分对应[电机驱动考核要求](https://github.com/Bluefairy-ljy/simple_chassis_controller/blob/master/doc/requirement2.md)：使用同一个控制器驱动实际电机，提交代码并答辩。现场操作由控制组队员在场监督。下列笔记将已验证的现象与尚待完成的闭环调参分别标明。

- [第三次考核开发过程与证据总览](notes/final_assessment_progress.md)：各阶段做了什么、成功到哪一步。
- [CAN0 正反转与键盘控制笔记](notes/can_motor_keyboard.md)：电调 ID、原始数据、终端分工、停机问题和代码解析。
- [根据终端日志整理的键盘参考代码](examples/motor_keys_reference.py)：默认不发送实物 CAN 帧；不是现场已运行文件的逐字存档。
- [单电机实验原始数据与分析](experiments/2026-11-26/README.md)：正反转 CSV 与原始终端日志。
- [双环 PID 代码与实物调试笔记](notes/dual_loop_pid.md)：速度内环、位置外环、参数版本差异与待验证项。
- [单关节实物控制器代码](src/single_joint_controller.cpp)｜[控制器 YAML](config/single_joint_controller.yaml)｜[rm_hw YAML](config/single_joint_rm_hw.yaml)｜[启动文件](launch/run_single_joint_real.launch)。

**已由实物记录支持：** CAN0 上的 +800/-800 原始电流命令对应明确正反转，以及现场完成的键盘正反转交互。CSV 不能证明 PID 跟踪精度。双环控制器已有代码，完整实物闭环效果仍需目标/反馈曲线和停机测试。原始记录与实验实现的旧提交通过合并保留，没有伪造现场提交日期。

## 原四轮底盘说明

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

## Test

```bash
catkin build hero_chassis_controller
catkin run_tests hero_chassis_controller
catkin_test_results build/hero_chassis_controller
```

Use CLion from a terminal that has sourced ROS and the workspace. Attach the
debugger to `gzserver` to debug the loaded controller plugin.

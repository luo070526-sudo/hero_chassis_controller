# 第三次考核：电机驱动开发与实物验证记录

考核依据：[电机驱动考核说明](https://github.com/Bluefairy-ljy/simple_chassis_controller/blob/master/doc/requirement2.md)。要求使用同一个 `hero_chassis_controller` 驱动实际电机，提交代码并答辩。实物操作须有控制组队员在场。

这份笔记按真实开发顺序记录。代码、原始数据和现场现象分别列出；“成功转动”只对应当时实际观察到的项目，不等于双环 PID 已调好。

## 对照考核要求

| 考核项 | 本仓库对应内容 | 当前可展示证据 |
| --- | --- | --- |
| 电机常识（5 分） | [CAN 与电机笔记](can_motor_keyboard.md) | 电流/力矩、减速比、编码器、齿隙与死区需结合具体电机说明 |
| CAN 报文控制（15 分） | [原始实验](../experiments/2026-11-26/README.md)、[笔记](can_motor_keyboard.md) | CAN0、ID 4、0x200 指令与 0x204 反馈；正反转 CSV。转速已提取，电流与温度解码仍需对照说明书复核 |
| interface 注册与使用（10 分） | [控制器代码](../src/single_joint_controller.cpp)、[URDF](../urdf/single_joint.urdf.xacro) | `EffortJointInterface`、transmission、getHandle 与 setCommand 的代码路径 |
| rm_hw 设计（15 分） | [硬件配置](../config/single_joint_rm_hw.yaml)、[启动](../launch/run_single_joint_real.launch) | can0/ID 4 配置、控制器 running 截图；应在答辩中说明读反馈、写指令的循环 |
| 工作空间与功能包（10 分） | [CMakeLists.txt](../CMakeLists.txt)、[package.xml](../package.xml)、README | 原四轮控制器与单关节实物实验复用同包，配置和启动路径分开 |
| PID 控速（25 分） | [单关节控制器](../src/single_joint_controller.cpp)、[双环笔记](dual_loop_pid.md) | 控制器结构与运行状态有证据；目标/反馈曲线、PlotJuggler/RViz 调参结果尚未构成完整实物闭环验证 |
| actuator 与 joint 映射（20 分） | [transmission URDF](../urdf/single_joint.urdf.xacro)、[硬件配置](../config/single_joint_rm_hw.yaml) | 可讲解减速比对位置、速度和力矩的换算；实际减速比和关节限值应按实物确认 |

## 项目入口

| 内容 | 文件 | 当前证据 |
| --- | --- | --- |
| 四轮麦克纳姆底盘控制器 | [源代码](../src/hero_chassis_controller.cpp)、[参数](../config/controllers.yaml) | 已实现速度解算、四路速度 PID、里程计和 TF；参数里的四轮 PID 初值为 0，不能据此证明实车闭环已完成 |
| 单关节实物控制器 | [源代码](../src/single_joint_controller.cpp)、[头文件](../include/hero_chassis_controller/single_joint_controller.h) | 提供速度内环、位置外环模式；实现与现场最终参数不能混为一谈 |
| 实物配置 | [控制器 YAML](../config/single_joint_controller.yaml)、[rm_hw YAML](../config/single_joint_rm_hw.yaml)、[启动文件](../launch/run_single_joint_real.launch) | 仓库配置保留启动锁定；现场截图曾显示 can0、ID 4，提交版本还需逐项核对 |
| 原始 CAN 实验 | [实验说明](../experiments/2026-11-26/README.md)、[采样 CSV](../experiments/2026-11-26/raw/motor_20261126_230854.csv) | +800 与 -800 原始电流指令分别得到约 +447 与 -450 rpm 稳态转子转速 |
| 键盘操作 | [键盘控制代码笔记](can_motor_keyboard.md) | 现场已能用按键控制正反转；代码按终端日志整理，原运行脚本没有以独立源文件归档 |

## 过程与结论

1. 基础工程：ROS Noetic、catkin、`ros_control` 和四轮底盘控制器，代码提交历史保留在仓库。四轮 `HeroChassisController` 订阅 `/cmd_vel`，经过加速度约束和麦克纳姆运动学转换，四路 PID 输出到 `EffortJointInterface`。四轮代码与单电机实物台架是不同运行路径。
2. CAN0 单电机台架：使用主机的 SocketCAN 接口，现场看到 `0x204` 反馈帧；`0x200` 分组指令对应 ID 4 的最后两字节。曾出现接口 DOWN、`No buffer space available`、命令执行在错误终端/容器内等问题。
3. 原始电流正反转：+200/-200 时样本中位转速均为 0；+800/-800 时观察到明确的正反转，稳态转子转速中位数约 +447/-450 rpm。记录的是原始电流量，不是目标速度；不能据此计算速度 PID 误差或超调。
4. 键盘交互：W/S 分别请求短时正转/反转，Q 退出，程序尝试发送零指令。现场曾发生“停不下来”，所以终端退出、`Ctrl+C` 或软件发零均不能替代物理断电与可靠停车验证。
5. 单关节 `ros_control`：现场截图里 `/controller/single_joint_controller` 和 `single_joint_state_controller` 为 running，关节状态话题存在；另一些截图 `position/velocity/effort` 全 0，或者 `Unable to communicate with master`。应按每次实验所在的终端和启动状态分别解释，不能将这些截图合并为同一次“成功双环实验”。
6. 双环实现：代码路径是位置外环生成目标速度、速度内环生成 effort。速度 PI、位置 P 参数以及负载/阶跃误差曲线尚无可核对的完整实物实验结论；见 [双环研究笔记](dual_loop_pid.md)。

## 提交与证据原则

- 历史分支的原始提交通过合并保留，随后按“实物数据 → 操作代码笔记 → 双环分析”补中文提交；不倒填日期，也不把整理提交伪装成当天现场提交。
- [原始日志](../experiments/2026-11-26/raw/dx_motor_2026-11-26_2217.log) 含终端控制字符和键入错误，查证操作可用，展示时优先用 CSV 和清洁笔记。
- 答辩可展示 CAN 反馈、正反转转速表、按键交互及控制器状态；“控制器启动”与“完成双环调参”是两项不同结论。

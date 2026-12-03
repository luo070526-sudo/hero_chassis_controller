# 单关节实物双环 PID：代码、配置与待验证项

## 两条控制路径

四轮底盘的 `HeroChassisController`（`/cmd_vel` → 麦克纳姆运动学 → 四个轮速 PID）与单电机 `SingleJointController` 是两个插件。现场用 `rm_hw` 控一台 ID 4 电调时，进入的是 [单关节控制器](../src/single_joint_controller.cpp)，不能只修改四轮 `config/controllers.yaml` 的 PID 来给这台单电机调参。

单关节的两种模式：

| 模式 | 输入 | 实际运算 | 输出 |
| --- | --- | --- | --- |
| `velocity` | 控制器命名空间下的 `command` 速度指令 | 加速度与最大速度约束 → 速度 PID | `EffortJointInterface` 的关节 effort |
| `position` | 控制器命名空间下的 `position_command` 位置指令 | 位置误差经外环 P 变为目标速度 → 速度限幅和加速度约束 → 内环 PID | 关节 effort |

上述是当前代码结构的描述，不是实物调参通过的结论。内环先验证，后接外环；外环的目标是有限行程关节的角位置，不适合将没有机械限位的连续旋转电机直接当作受限关节实验。

## 文件作用与现场对应

| 文件 | 改动项 | 要核对的事 |
| --- | --- | --- |
| [单关节控制器参数](../config/single_joint_controller.yaml) | `control_mode`、`pid`、`position_pid`、超时与速度/effort 限制 | 仓库当前版本是实验配置，`allow_nonzero_effort: false`、`position_limits` 上下界同为 0，不能直接作实物运行参数 |
| [硬件配置](../config/single_joint_rm_hw.yaml) | `bus`、`id`、`type` | 现场截图 `rosparam get /rm_hw/actuators/single_joint_motor` 为 `bus: can0, id: 4, type: rm_3508`；旧分支曾把 `id` 写成 `0x204`，这是**反馈 CAN 帧 ID 与配置电调 ID 混写**；主线已据现场截图更正为电调编号 4。实物启动前仍须复核 |
| [实物启动文件](../launch/run_single_joint_real.launch) | 启动硬件、确认参数、传动比、关节限位 | 默认锁定；需现场核对实际减速比、零位、限位、电流/力矩范围，而不是套用四轮参数 |
| [URDF 传动](../urdf/single_joint.urdf.xacro) | `mechanicalReduction`、关节上下界 | 单位、符号、轴向以及电机转子到关节的转换须用实物确认 |
| [旧单关节说明](../docs/single_joint_mode.md) | 历史阶段的核对表 | 写有 `can1`，本次现场实际使用 `can0`；以现场实际接口和当前核对为准 |

截图里 YAML 一度为 `control_mode: velocity`、`maximum_velocity: 1.0`、`maximum_effort: 0.15`、`maximum_acceleration: 0.5`、`pid: 0/0/0`、`allow_nonzero_effort: false`。仓库分支上的 YAML 后来改成 `maximum_effort: 0.30`、`pid.p: 0.40`、`position_pid.p: 1.50`，仍保持禁止非零输出及不完整位置限位。**这些是文件版本差异，不能把后者写成已经验证的最佳实物参数。**

## 现场调参顺序

1. 在 **主机终端** 检查 `can0` 是否 UP、波特率是否为已确认的 1 Mbit/s、反馈是否稳定；检查电调 ID 4 对应反馈 `0x204`。停止一切直接 `cansend`/键盘脚本，确认同一电调只有 `rm_hw` 一个输出者。
2. 在 **容器 VS Code 终端** 进入 `/workspace`，执行 `source /opt/ros/noetic/setup.bash` 和 `source /workspace/devel/setup.bash`。修改 YAML 后保存并重新启动加载这些参数的节点；改 C++ 后先 `catkin build hero_chassis_controller`，重新 source 并重启进程。仅编辑文件不会改变已运行的参数。
3. 核对 `single_joint_rm_hw.yaml` 的 **电调 ID 是 4**，而 `0x204` 是其反馈帧 ID。确认传动比和角速度单位：`/joint_states.velocity` 是关节 rad/s；原始 CAN CSV 的 `rotor_rpm` 是转子 rpm。若反馈为 0、时间戳不更新、方向反了，不进入非零闭环。
4. 先让 `allow_nonzero_effort` 保持 false，加载硬件和状态控制器，观察 `/joint_states` 随手动/安全方式转动是否确实变化。对静止时的 0 值需要与“转动中变化”的证据区分。
5. 确认物理断电、上限、限加速度、指令超时和失联行为后，再以**现场已确认的限额**放行非零输出。速度环先 P=0、I=0、D=0 检查零输出；随后只改变 P 做低目标速度短时测试，记录目标值、实测关节速度、effort、停止时间和温度；确认符号正确且不会持续饱和，再讨论增加 I 并限制积分。没有电机/减速器额定数据与输出映射时，不能给出通用安全 P/I 数字。
6. 在有限行程、有明确真实上下限与安全余量时，验证位置零位后启动 `position` 模式；外环从 P 单独调起，`position_pid.i/d` 先保持 0。外环目标速度上限要低于经验证的内环可跟踪速度，监控接近限位时的停止行为。
7. 每轮将配置版本、目标、实测、误差、限幅情况和停止原因一起保存。比较基线、速度 P、速度 PI，再比较位置 P + 速度 PI；只有同一工况的曲线可用于评价改善。

## 已见错误与处理

| 现场现象 | 检查点 |
| --- | --- |
| `ip: command not found`、`candump: No such file` | 当前在容器还是主机？CAN 网卡配置和 `candump` 先在主机做；容器若确需访问，确认工具和网络命名空间 |
| `source /workspace/devel/setup.bash: 没有那个文件`、`roslaunch: 未找到命令` | 当前在主机终端，需进入 Noetic 容器；容器内按实际工作区目录 source |
| `Unable to communicate with master` | 先检查 `roscore` 或负责启动 ROS master 的 `roslaunch` 是否存活，以及 `ROS_MASTER_URI` |
| `/joint_states` 全零 | 区分静止零值、反馈链路没有刷新、控制器输出被锁定；在可控条件下看反馈是否随实际转动改变 |
| 控制器 running 但电机不动 | 查 `allow_nonzero_effort`、控制模式/话题、PID 是否零、指令超时、effort 限幅、反馈有效性和 CAN 实际输出 |
| 停不下来或 CAN 写入失败 | 立即用现场断电，查唯一发送者、线缆/终端电阻、供电、波特率、总线错误计数；不要用反复发帧代替停机 |

当前仓库能支持“实现了双环代码并建立调试方案”的陈述。答辩要宣称“实物双环控制效果已验证”，还需补目标与反馈同时间轴、内环/外环参数、停止与失联测试，以及负载条件记录。

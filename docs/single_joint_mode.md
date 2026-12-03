# 单关节 M3508 实物配置说明

本次台架实物使用主机 `can0`，现场反馈帧 ID 为 `0x204`，对应电调编号 **4**。旧分支文档曾写 `can1`，旧配置曾将反馈帧 ID `0x204` 当作电调编号；主线硬件配置已更正。再次到现场仍要核对实际接口、波特率、电调铭牌与反馈。

## 代码文件与状态

- [控制器源代码](../src/single_joint_controller.cpp) 实现速度模式与位置外环加速度约束再接速度内环模式。
- [硬件 YAML](../config/single_joint_rm_hw.yaml) 现为 `can0`、`id: 4`、`rm_3508`。
- [控制器 YAML](../config/single_joint_controller.yaml) 仍以 `allow_nonzero_effort: false` 和尚未确认的真实位置限位作为锁定；不能只因文件里有 P 参数就认定电机可安全运行。
- [启动文件](../launch/run_single_joint_real.launch) 默认 `start_hardware=false`、`configuration_confirmed=false`。传动比与物理位置限位缺省为零锁定值；没有实测值时不要强行填入猜测值。

`rm_hw` 连接已有的 SocketCAN 接口，不负责把 `can0` 设置为 1 Mbit/s。主机先检查接口状态；容器中启动 ROS 节点。单电机电调只有一个控制发送者，不能和原始 `cansend` 键盘脚本同时运行。

## 放行前的逐项核对

1. 机械固定、人员远离旋转部件、驱动电源有独立断电手段，并验证“发零失败”时仍能停机。
2. CAN 上反馈帧 ID、供电、电调编号 4、唯一发送者、反馈超时与丢失时的行为。
3. `single_joint_motor` 必须与 URDF transmission 的 actuator 同名；`single_joint` 必须与 URDF 和控制器 YAML 的关节名一致。
4. 实物的机械减速比、方向、零位、关节上下限、最大关节速度/effort/加速度、安全边距和单位。
5. 先保持 `allow_nonzero_effort=false` 观察状态，再按 [双环调试笔记](../notes/dual_loop_pid.md) 先速度环、后有限行程位置环；每轮记录目标/实测曲线和停止原因。

PID 初值为零或文件中的试验值都不能替代上述限位与实物检查。
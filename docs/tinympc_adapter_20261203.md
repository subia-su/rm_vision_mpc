# 自瞄 MPC 切换为 TinyMPC（2026-12-03）

## 结论

当前“带 MPC”路径中的自编梯度优化器已替换为仓库内
`vendor/TinyMPC` 的原始求解器。A6 的 38 字节轨迹协议、ROS 话题、
`MpcPlanner` 对外接口、现有权重默认值和 40 ms 指令保持机制均未改动。

截图中的“无 MPC 路径”和“当前带 MPC 路径”实际指向同一份源码：

```text
/home/rm/rm_vision/rm_vision
  -> /home/rm/rm_vision_mpc/rm_vision
```

因此本次修改的是两个入口共同使用的实际源码，并非复制出第二套工程。

## 控制模型

Yaw 和 Pitch 分别建立一个 TinyMPC 求解器，状态与控制量定义为：

```text
x = [angle, speed, acceleration]
u = delta_acceleration
```

离散模型：

```text
A = [1  dt  0.5*dt^2]
    [0   1       dt  ]
    [0   0        1  ]

B = [0.5*dt^2]
    [   dt   ]
    [    1   ]
```

状态和控制约束：

- Yaw 速度：`[-5, 5] rad/s`
- Yaw 加速度：`[-20, 20] rad/s^2`
- Pitch 速度：`[-0.6, 0.6] rad/s`
- Pitch 加速度：`[-8, 8] rad/s^2`
- TinyMPC 输入为加速度增量，其初始盒约束为对应加速度上限的两倍

## 权重映射

原有参数名保持不变，以当前生效值映射到 TinyMPC：

```text
Q = diag(angle_weight, speed_weight, acceleration_weight)
R = jerk_weight
```

当前默认值：

```text
Q = diag(30.0, 0.8, 0.04)
R = 0.2
```

没有使用同济 TinyMPC 的参数覆盖当前参数。后续动力学辨识和调参应单独进行。

## 接口兼容

生产路径保持原 `MpcPlanner::solve(reference, initial)` 调用方式：

- 使用下位机 5A 反馈形成的实际角度和估计速度作为初始状态。
- 返回当前反馈角/速度，以及 TinyMPC 计算出的下一段绝对加速度。
- 仍由 `ReferenceState` 在 40 ms 内执行二阶外推和指令保持。
- 求解失败时抛出异常，现有驱动会发送 `valid=0` 撤销轨迹，不使用失败解。
- A6 字段、CRC、序号、TTL、ROS 接口和串口参数均未修改。

兼容 `solve(reference)` 接口保留 100 步预测、取第 50 个索引附近规划结果的
离线用法。生产路径不直接采用第 50 步作为实时控制。

## 构建与验证

隔离构建目录：

```text
build/tinympc_adapter_stage_20261203
install/tinympc_adapter_stage_20261203
```

`rm_serial_driver` 已成功编译，链接命令包含：

```text
vendor TinyMPC/libtinympcstatic.a
```

动态库中已确认存在：

```text
tiny_setup
tiny_set_bound_constraints
tiny_set_x0
tiny_set_x_ref
tiny_solve
```

功能测试 7/7 通过：

```text
los_hold_reference_test
mpc_reference_state_test
mpc_feedback_origin_test
mpc_diagnostics_test
aim_reference_test
serial_packet_stream_test
world_trajectory_contract_test
```

完整 `ctest` 为 12/14。未通过的是仓库原有的 `cpplint` 和
`clang_format` 全包扫描；本次修改的 `mpc_planner.hpp`、
`mpc_planner.cpp` 和新增 benchmark 均通过单独 clang-format 检查。
`cpplint` 仍会报告仓库普遍缺少版权头以及大量既有格式问题。

## 离线性能基准

基准使用 100 步、10 ms 模型、默认权重，每场景 200 帧，帧间隔 20 ms。
单帧耗时包含 Yaw、Pitch 两个 TinyMPC 求解：

| 场景 | 平均耗时 | P95 | 最大 |
| --- | ---: | ---: | ---: |
| 固定目标 | 17.6 us | 26.5 us | 64.3 us |
| 匀速旋转 | 26.7 us | 63.7 us | 76.8 us |
| 正弦目标 | 38.9 us | 58.1 us | 82.4 us |
| 角度突变 | 36.1 us | 65.5 us | 108.0 us |

结果保存在 `validation/tinympc_benchmark_results.csv`，包含每一帧的角度、
速度和加速度指令以及求解耗时。该数据只证明离线求解性能，
不证明电机实际跟踪效果。

## 尚未执行

- 未启动正式 `rm_vision.service`。
- 未运行完整相机、识别和 ROS 实车 launch。
- 未通过 USB CDC 向 STM32 发送新轨迹。
- 未修改或下载 STM32 固件。
- 未使能电机，未执行实车运动或发射。
- 尚未替换正式 install 层，当前验证使用隔离 stage 目录。

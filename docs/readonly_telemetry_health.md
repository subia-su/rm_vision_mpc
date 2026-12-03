# 只读通信健康监控

本工具订阅已有诊断话题，记录观察端的接收时间。所有结果均为通信观测，不构成实车运动验收。原有控制源码和固件未在本次修改。

## 运行

在视觉微机的工程根目录执行以下命令。工具订阅已有 ROS 诊断话题，记录消息的接收情况。

```bash
cd /home/rm/rm_vision_mpc/rm_vision
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 tools/aim_status_terminal.py --output logs/readonly-health/session.jsonl
```

日志文件使用独占创建方式。重开记录时使用新文件名，已有文件不会被覆盖。终端 Ctrl+C 只结束观察程序。

窗口上半部分显示 `/detector/yolo_boxes`、`/detector/armors`、`/tracker/target`、`/serial_driver/trajectory` 和 `/tf` 中 odom 到 gimbal_link 变换的接收计数、最近接收年龄与最后报告的数量。tracking 直接显示消息中的声明。数量和 tracking 都带有最后接收年龄，历史值是否仍有时效需结合该年龄查看。

窗口下半部分独立显示专用 `/serial_driver/mpc_frame` 的发布者数量和接收状态。识别话题有消息而专用诊断没有发布者时，两种状态会同时显示。专用诊断消息数为零，不能据此推断识别节点或整个程序停止。

JSONL 输出保存专用逐帧诊断。其他话题的接收概况显示在终端输出和退出摘要中。它们采用各自的接收计数，互不刷新对方的新鲜度。

显示的接收状态包括尚未收到、收到主机有效声明、收到主机无效声明、观察端计时过期、诊断格式异常和订阅超时。`--timeout-ms` 默认 200，只决定监控显示，不会改变固件 TTL、控制或协议。

订阅消息附带的 `wire.valid` 是上位机发送声明。`write_complete` 说明主机写调用完成。现有反馈没有下位机接纳或执行 ACK，因此这些字段不能证明下位机实际接收或电机执行。遥控在线、实际档位和停止原因均显示“未观测”。

CRC 栏核对诊断中保存的主机 A6 原始 HEX。缺少 HEX 时显示“未观测”。通过该项只说明这份主机帧副本符合校验，无法证明实际 USB/CAN 链路无错误。

数值表标为“最后一帧缓存数值”，实时性由上方状态说明。无效声明、格式错误和超时采用不同显示，错误 JSON 不会继续冒充上一条有效声明。

## 记录与离线报告

新 JSONL 逐条保存 `received_steady_ns`、`received_wall_ns`、解析结果及原诊断。前者用于本地时间间隔统计，后者用于人工关联时间。不会把上位机 `host_ms` 当作下位机时钟，也不会跨设备直接比较单调时钟。

```bash
python3 tools/telemetry_health.py \
  --input logs/readonly-health/session.jsonl \
  --report logs/readonly-health/session-report.json
```

旧的生产端 JSONL 也可读取，其时间来源明确标为 `producer_log_only`。这只反映生产端日志连续性。观察端日志标为 `observer_receipt`。工具拒绝在一个文件里混合两种时间基准。

探针 CSV 可按其本地记录时间统计采样覆盖。

```bash
python3 tools/telemetry_health.py \
  --input /path/to/live-chassis.csv --timestamp-field host_ns \
  --resolution-ms 40 --report /path/to/chassis-coverage.json
```

报告包含最大、最小、平均采样间隔，超过指定分辨率的间隔数量和时间倒退计数。`resolution-ms` 是审查标准，不是控制参数。采样过疏时报告明确标为覆盖不足。采样间隔满足标准时，也不会据此宣布串口或 CAN 零丢包。

序号缺口叫“未观测序号值”，可能来自订阅丢失、记录缺失或生产端行为。它不能直接充当传输丢包计数。序号按 uint16 回绕统计，`run_id` 改变时重置连续性基准。

## 当前工程与验收状态

| 部分 | 源码中已有内容 | 目前证据 |
| --- | --- | --- |
| 双 F407 固件 | 一个 Keil 工程，Gimbal/Chassis 两个 Target | 2026-12-03 构建记录为两 Target 零错误、零警告，存在双板 ROM 校验记录 |
| 下位机基础库 | STM32F4 HAL、CMSIS、FreeRTOS、ST USB Device CDC、CMSIS DSP | Keil 工程中的编译配置及库文件 |
| 下位机设备模块 | 遥控、IMU、CAN 板间通信、电机驱动、裁判与超电接口 | 手动动作由操作者确认恢复，裁判测速与超电功率的完整实车链路仍缺验收 |
| 上位机模块 | 相机、检测器、跟踪器、串口节点及项目内 MpcPlanner | 有软件构建、单元测试和软件接口测试记录，最新 C 档运动验收失败 |
| 上位机依赖 | ROS 2、OpenCV、OpenVINO、Eigen、TF2、ASIO/transport_drivers、海康 SDK | package.xml、CMakeLists.txt 与实际源码 |
| TinyMPC | `/home/rm/rm_vision_mpc/vendor/TinyMPC` 有源码 | 当前串口节点 CMake 编译项目内 `mpc_planner.cpp`，没有直接链接该 vendor 库 |
| 监控工具 | VOFA、PlotJuggler、只读终端、JSONL/CSV 记录与离线统计 | 记录和回放可用，日志完整性与实车控制验收分别记录 |

截图中的审计项应附证据和时间，不能用“5/8”表示整车完成度。固件一致性已有上轮刷写与读回证据。故障前后日志已有，但探针时间分辨率无法判定 40 ms 级短时断流。“首次识别导致故障”仍是待证假设。

## 验证范围

```bash
python3 tools/test_telemetry_health.py
python3 -m py_compile tools/telemetry_health.py tools/aim_status_terminal.py
```

测试覆盖观察端 TTL 显示边界、有效/无效/超时区分、错误 JSON、主机 HEX 校验、uint16 序号回绕、运行重启、时间倒退、稀疏采样提示、日志往返和缺少执行证据的处理。它们只验证监控工具。

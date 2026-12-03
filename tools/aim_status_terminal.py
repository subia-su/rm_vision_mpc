#!/usr/bin/env python3
"""Read-only terminal dashboard for the running aim process; never writes USB."""
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_msgs.msg import Float64MultiArray
from auto_aim_interfaces.msg import Armors, Target, YoloBoxes
from tf2_msgs.msg import TFMessage
from telemetry_health import ReceiptHealth, crc_status


STATE_LABELS = {
    'not_received': '尚未收到诊断数据',
    'received_valid_report': '收到主机有效声明',
    'received_invalid': '收到主机无效声明',
    'expired_at_observer': '收到过有效声明，观察端计时已过期',
    'received_invalid_host_frame': '收到诊断数据，主机原始帧格式或 CRC 异常',
    'received_malformed': '收到无法解析的诊断数据',
    'receive_timeout': '诊断订阅超时',
    'invalid_observer_clock': '观察端时间异常',
}


def number(value):
    return f'{value:.4f}' if type(value) in (int, float) and math.isfinite(value) else '未观测'


def vector(value, length):
    return value if isinstance(value, list) and len(value) >= length else [None] * length


def display_flag(value):
    return str(int(value)) if type(value) is bool else '未观测'

class Status(Node):
    def __init__(self, output=None, timeout_ms=200.0, plain=False):
        super().__init__('aim_readonly_terminal')
        self.last = None
        self.health = ReceiptHealth(timeout_ms=timeout_ms)
        self.topic_receipts = {}
        self.plain = plain
        self.output = None
        if output is not None:
            output.parent.mkdir(parents=True, exist_ok=True)
            self.output = output.open('x', encoding='utf-8', buffering=1)
        self.create_subscription(String, '/serial_driver/mpc_frame', self.frame,
                                 qos_profile_sensor_data)
        self.create_subscription(YoloBoxes, '/detector/yolo_boxes', self.boxes,
                                 qos_profile_sensor_data)
        self.create_subscription(Armors, '/detector/armors', self.armors,
                                 qos_profile_sensor_data)
        self.create_subscription(Target, '/tracker/target', self.target,
                                 qos_profile_sensor_data)
        self.create_subscription(Float64MultiArray, '/serial_driver/trajectory', self.trajectory,
                                 qos_profile_sensor_data)
        self.create_subscription(TFMessage, '/tf', self.transforms,
                                 qos_profile_sensor_data)
        self.create_timer(0.5, self.draw)

    def receipt(self, topic, detail):
        previous = self.topic_receipts.get(topic, {})
        self.topic_receipts[topic] = {
            'count': previous.get('count', 0) + 1,
            'received_steady_ns': time.monotonic_ns(),
            'detail': detail,
        }

    def boxes(self, msg):
        self.receipt('/detector/yolo_boxes', f'识别框数量 {len(msg.boxes)}')

    def armors(self, msg):
        self.receipt('/detector/armors', f'装甲板结果数量 {len(msg.armors)}')

    def target(self, msg):
        self.receipt('/tracker/target', f'tracking 声明 {int(msg.tracking)}')

    def trajectory(self, msg):
        self.receipt('/serial_driver/trajectory', f'诊断字段数 {len(msg.data)}')

    def transforms(self, msg):
        matching = sum(t.header.frame_id == 'odom' and t.child_frame_id == 'gimbal_link'
                       for t in msg.transforms)
        if matching:
            self.receipt('/tf:odom->gimbal_link', f'匹配的姿态变换 {matching}')

    def frame(self, msg):
        event = self.health.observe(msg.data)
        self.last = event.get('diagnostic')
        if self.output is not None:
            self.output.write(json.dumps(event, ensure_ascii=False) + '\n')

    def draw(self):
        f = self.last
        state = self.health.snapshot()
        report = self.health.report()
        age = state['receipt_age_ms']
        age_text = f'{age:.0f} ms' if age is not None else '未观测'
        text = ['通信实时监控（只读）',
                '本窗口 Ctrl+C 只退出监控。', '', '已有话题接收情况']
        now = time.monotonic_ns()
        for topic in ('/detector/yolo_boxes', '/detector/armors', '/tracker/target',
                      '/serial_driver/trajectory', '/tf:odom->gimbal_link'):
            receipt = self.topic_receipts.get(topic)
            if receipt is None:
                text.append(topic + '  尚未收到')
            else:
                elapsed_ms = (now - receipt['received_steady_ns']) / 1e6
                text.append(f"{topic}  消息 {receipt['count']}  最近 {elapsed_ms:.0f} ms  最后报告 {receipt['detail']}")
        text += ['', '专用逐帧诊断话题 /serial_driver/mpc_frame',
                f"当前发布者数量: {self.count_publishers('/serial_driver/mpc_frame')}",
                '专用诊断订阅状态: ' + STATE_LABELS[state['state']],
                f"专用诊断消息数: {state['received']}    可解析: {state['parsed']}    格式错误: {state['malformed']}",
                '最近消息的本地接收年龄: ' + age_text,
                f"序号重复: {report['sequence_duplicates']}    倒退观测: {report['sequence_backward_observations']}    未观测序号值: {report['sequence_values_unobserved']}",
                '未观测序号值不能直接作为 USB/CAN 丢包数。',
                '下位机接纳/电机执行: 未观测',
                '遥控在线/档位/S 停止原因: 未观测（现有诊断缺少这些反馈）']
        if f:
            w = f['wire']
            fb = f.get('feedback') or {}
            if not isinstance(fb, dict):
                fb = {}
            config = f.get('config')
            config = config if isinstance(config, dict) else {}
            target = f.get('target')
            target = target if isinstance(target, dict) else {}
            text += ['', f"最后一帧序号: {w['sequence']}    主机记录编号: {f.get('frame_id', '未观测')}",
                     '原帧模式: ' + str(config.get('mode', '未观测')),
                     '原帧 tracking: ' + display_flag(target.get('tracking')),
                     '原帧有效声明: ' + display_flag(w['valid']),
                     '主机写入完成: ' + display_flag(w.get('write_complete')),
                     '主机原始帧 CRC: ' + crc_status_text(w.get('hex')),
                     '原帧无效原因: ' + str(f.get('reason', '未观测')),
                     f"原帧 age/TTL: {w['age_ms']} / {w['ttl_ms']} ms",
                     f"5A 计数: {fb.get('counter', '未观测')}    报告时接收年龄: {number(fb.get('transport_age_ms'))} ms"]
            refs = f.get('reference')
            ref = vector(refs[0], 2) if isinstance(refs, list) and refs else [None, None]
            plan = vector(f.get('plan'), 6)
            actual = vector(fb.get('rpy'), 3)
            text += ['', '最后一帧缓存数值（rad，实时性见上方状态）',
                     '                 参考记录       下发记录       5A记录',
                     f'Yaw          {number(ref[0]):>12} {number(plan[0]):>12} {number(actual[2]):>12}',
                     f'Pitch        {number(ref[1]):>12} {number(plan[1]):>12} {number(actual[1]):>12}',
                     f'速度记录     Yaw {number(plan[2])}   Pitch {number(plan[3])} rad/s',
                     f'加速度记录   Yaw {number(plan[4])}   Pitch {number(plan[5])} rad/s²']
        coverage = report['spacing']
        text += ['', f"诊断消息最大接收间隔: {number(coverage['maximum_ms'])} ms",
                 '采样覆盖: ' + coverage['coverage'],
                 'CRC 结果针对保存的主机帧。下位机接收结果仍需独立证据。']
        print(('' if self.plain else '\033[2J\033[H') + '\n'.join(text), flush=True)


def crc_status_text(value):
    return {'passed': '通过', 'failed': '错误', 'not_observed': '未观测',
            'malformed_hex': 'HEX 格式错误', 'wrong_format': '报文格式错误'}[crc_status(value)]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=0)
    parser.add_argument('--output', type=Path, help='Write observer timestamps and diagnostics to a new JSONL file')
    parser.add_argument('--timeout-ms', type=float, default=200.0, help='Read-only subscription timeout display')
    parser.add_argument('--plain', action='store_true', help='Disable terminal clear sequences')
    args = parser.parse_args()
    rclpy.init()
    node = Status(args.output, args.timeout_ms, args.plain)
    start = time.monotonic()
    try:
        while rclpy.ok() and (args.duration <= 0 or time.monotonic()-start < args.duration):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if node.output is not None:
            node.output.close()
        print(json.dumps(dict(node.health.report(), final_observer_state=node.health.snapshot(),
                              topic_receipts=node.topic_receipts),
                         ensure_ascii=False), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
if __name__ == '__main__':
    main()

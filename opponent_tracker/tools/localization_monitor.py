#!/usr/bin/env python3
"""独立终端查看最新的 Point-LIO、融合位姿和八路 DT35。只读，不参与定位。"""
import argparse
from importlib import import_module
import math
import sys
from time import monotonic

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray


def odometry(msg):
    """从里程计的 IMU 四元数提取绕 Z 的 yaw，单位为度。"""
    pose = msg.pose.pose
    p, q = pose.position, pose.orientation
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), q.w*q.w + q.x*q.x - q.y*q.y - q.z*q.z)
    return f'{msg.header.frame_id}  X {p.x:7.3f}  Y {p.y:7.3f}  Z {p.z:6.3f}  yaw {math.degrees(yaw):7.2f}°'


def chassis(msg):
    """底盘 X 轴朝右，车头沿 Y 轴，单独显示场地航向。"""
    heading = (msg.yaw_deg + 270) % 360 - 180
    return (f'{msg.header.frame_id}  X {msg.x:7.3f}  Y {msg.y:7.3f}  Z {msg.z:6.3f}  '
            f'yaw {msg.yaw_deg:7.2f}°  车头 {heading:7.2f}°')


def ranges(msg):
    """按接收器原始通道下标显示毫米值，空路、过期或无效读数用横线。"""
    def channel(i):
        if i < len(msg.data) and math.isfinite(msg.data[i]) and msg.data[i] > 0:
            return f'[{i}] {1000 * msg.data[i]:6.1f}'
        return f'[{i}]     --'
    return '\n'.join('    '.join(channel(i) for i in range(start, start + 4)) for start in (0, 4))


class Monitor(Node):
    """缓存各话题最后一条消息，按本机接收时间检查断流，限频刷新终端。"""
    def __init__(self, model):
        super().__init__('localization_monitor')
        types = import_module(f'{model}_dt35_pointlio.msg')
        self.latest = {}
        self.rows = [('/aft_mapped_to_init', Odometry, odometry),
                     ('/global/chassis_odom', types.ChassisPose, chassis),
                     ('/dt35/ranges', Float32MultiArray, ranges),
                     ('/dt35/pose', types.Dt35Pose, lambda m:
                      f'{m.region}  valid={m.valid}  yaw_fixed={m.yaw_fixed}  {m.reason}')]
        for topic, kind, _ in self.rows:
            self.create_subscription(kind, topic, self.receiver(topic), qos_profile_sensor_data)
        self.create_timer(0.2 if sys.stdout.isatty() else 1.0, self.render)

    def receiver(self, topic):
        def receive(msg):
            self.latest[topic] = (monotonic(), msg)
        return receive

    def render(self):
        lines = ['定位监视   XYZ (m)   yaw (°)   DT35 [0–7] (mm)   各话题独立更新',
                 'Point-LIO 为局部 IMU 位姿，融合输出为 map 系底盘位姿。']
        for topic, _, formatter in self.rows:
            sample = self.latest.get(topic)
            if sample is None:
                lines.append(f'\n{topic}  等待数据')
                continue
            age = monotonic() - sample[0]
            text = formatter(sample[1]) if age < 1.0 else '断流'
            lines.append(f'\n{topic}  ({age:.2f} s 前收到)\n{text}')
        print(('\033[H\033[J' if sys.stdout.isatty() else '') + '\n'.join(lines), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', choices=['br', 'tr'], nargs='?', default='br')
    model = parser.parse_args().model
    rclpy.init(args=[])
    node = Monitor(model)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

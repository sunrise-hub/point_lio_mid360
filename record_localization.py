#!/usr/bin/env python3
"""只读定位采集。先 source 实车工作空间，再运行此脚本，最后启动定位。"""
import csv
from datetime import datetime
from functools import partial
import json
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import parameter_value_to_python
from std_msgs.msg import Float32MultiArray
from tr_dt35_pointlio.msg import CalibStatus, ChassisPose, Dt35Pose

TOPICS = {
    '/aft_mapped_to_init': Odometry,
    '/radar/chassis_odom_raw': Odometry,
    '/global/chassis_odom': ChassisPose,
    '/dt35/ranges': Float32MultiArray,
    '/dt35/pose': Dt35Pose,
    '/tr/calib_status': CalibStatus,
    '/tr/reanchor': PoseWithCovarianceStamped,
}
PARAMS = {
    'chassis_odom_global': 'mount_yaw_deg lidar_x lidar_y trim_x trim_y initial_x initial_y initial_yaw_deg',
    'dt35_solver': 'team_color dt35_specs dt35_index_map prior_sigma_yaw_deg range_sigma',
    'laser_ctrl': 'fuse_alpha fuse_gate_xy fuse_gate_yaw_deg start_confirm_frames',
}
FIELDS = ('recv_ns stamp_ns topic x y z qx qy qz qw yaw_deg valid reason yaw_fixed rms inliers '
          'region trigger calibrated event_active dt35_valid r0 r1 r2 r3 r4 r5 r6 r7 params').split()


def extract(msg):
    # 每条消息独立记录。ranges 无 header，保留接收时刻，避免伪造同步时间。
    row = {}
    if hasattr(msg, 'header'):
        stamp = msg.header.stamp
        row['stamp_ns'] = stamp.sec * 10**9 + stamp.nanosec
    if isinstance(msg, (Odometry, PoseWithCovarianceStamped)):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        row.update(x=p.x, y=p.y, z=p.z, qx=q.x, qy=q.y, qz=q.z, qw=q.w)
    elif isinstance(msg, Float32MultiArray):
        row.update({f'r{i}': v for i, v in enumerate(msg.data[:8])})
    else:
        # yaw_deg 保留原消息含义，ChassisPose 为底盘 X 轴，Dt35Pose 为车头。
        row.update({key: getattr(msg, key) for key in FIELDS if hasattr(msg, key)})
    return row


class Recorder(Node):
    def __init__(self, writer):
        super().__init__('localization_recorder')
        self.writer = writer
        self.last = {}
        for topic, kind in TOPICS.items():
            self.create_subscription(kind, topic, partial(self.receive, topic), 100)
        self.sources = {name: self.create_client(GetParameters, f'/{name}/get_parameters')
                        for name in PARAMS}
        self.pending = {}
        self.create_timer(2.0, self.report)

    def receive(self, topic, msg):
        now = time.monotonic_ns()
        self.last[topic] = now
        self.writer.writerow(dict(recv_ns=now, topic=topic, **extract(msg)))
        if topic == '/tr/reanchor':
            print('收到重锚指令')

    def report(self):
        now = time.monotonic_ns()
        missing = [t for t in TOPICS if t != '/tr/reanchor' and now-self.last.get(t, -10**10) > 2*10**9]
        print('等待数据 ' + ' '.join(missing) if missing else '六路连续话题均有数据')
        for name, client in self.sources.items():
            if not client.service_is_ready():
                continue
            if name in self.pending:
                future, start = self.pending[name]
                if not future.done() and now-start < 5*10**9:
                    continue
                if not future.done():
                    future.cancel()
            keys = PARAMS[name].split()
            future = client.call_async(GetParameters.Request(names=keys))
            self.pending[name] = (future, now)
            future.add_done_callback(partial(self.snapshot, name, keys))

    def snapshot(self, name, keys, future):
        if future.cancelled() or future.exception():
            return
        values = dict(zip(keys, map(parameter_value_to_python, future.result().values)))
        self.writer.writerow(dict(recv_ns=time.monotonic_ns(), topic='/'+name+'/get_parameters',
                                  params=json.dumps(values, ensure_ascii=False)))
        if 'mount_yaw_deg' in values:
            print('当前 mount_yaw_deg =', values['mount_yaw_deg'])


def main():
    rclpy.init()
    path = Path.cwd()/datetime.now().strftime('localization_%Y%m%d_%H%M%S.csv')
    with path.open('x', newline='', buffering=1) as output:
        writer = csv.DictWriter(output, FIELDS)
        writer.writeheader()
        node = Recorder(writer)
        print(f'正在记录 {path}，Ctrl+C 停止')
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            print(f'已保存 {path}')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""独立录制实车 rosbag，结束后再按帧尾时间整理点数和俯视图。"""
import argparse
import csv
from datetime import datetime
from pathlib import Path
import shutil
import signal
from statistics import median
import subprocess
import sys
import time

import yaml


GIB = 1024 ** 3
SPLIT_BYTES = GIB
RESERVE_BYTES = 5 * GIB
BODY = '/cloud_registered_body'
PREFIX = '/opponent_tracker/'
CLOUDS = {BODY: 'body', **{PREFIX + name: name for name in (
    'current', 'dilation_removed', 'bg_diff', 'geometry_removed', 'roi', 'transfer_roi')}}
# 默认保存可重跑整个跟踪管线的输入、现场结果和预览。其它中间层可离线重算。
TOPICS = [
    BODY, '/aft_mapped_to_init', '/tf', '/tf_static',
    PREFIX + 'current', PREFIX + 'roi', PREFIX + 'clusters',
    '/tracked_vehicles', '/transfer_zone',
]
FULL_TOPICS = TOPICS + [
    '/livox/lidar', '/livox/imu', PREFIX + 'dilation_removed', PREFIX + 'bg_diff',
    PREFIX + 'geometry_removed', PREFIX + 'transfer_roi', PREFIX + 'tracks', PREFIX + 'transfer',
]


def snapshot(run, node, filename):
    """记录实际节点参数（包含 launch 覆盖）；读取失败时不阻止保存点云。"""
    try:
        text = subprocess.check_output(
            ['ros2', 'param', 'dump', '--no-daemon', node], text=True, timeout=7)
        params = yaml.safe_load(text)[node]['ros__parameters']
    except (subprocess.SubprocessError, yaml.YAMLError, KeyError, TypeError) as exc:
        print(f'警告：无法读取 {node} 的参数：{exc}', file=sys.stderr)
        return {}
    (run / filename).write_text(text)
    return params


def record(run, seconds, topics):
    """连续分卷；录制时只看文件大小，子进程完全退出后才能读库或重建索引。"""
    bag = run / 'input'
    # 只改录包端的大消息订阅。现场处理优先，慢盘时允许漏帧，不要求发布者重传。
    # TF（尤其是 /tf_static 的 transient_local）保持 rosbag2 自动适配。
    qos_path = run / 'record_qos.yaml'
    qos_path.write_text(yaml.safe_dump({
        topic: dict(history='keep_last', depth=5, reliability='best_effort', durability='volatile')
        for topic in topics if topic in CLOUDS or topic == '/livox/lidar'
    }))
    mode = f'录制 {seconds} 秒' if seconds else '连续录制'
    print(f'开始{mode}（{len(topics)} 个话题），按 Ctrl+C 停止：{run}', flush=True)
    print('录制中不要打开 .db3；等写盘结束后再检查帧数。', flush=True)
    start = time.monotonic()
    next_report, previous_size = 5, 0
    # Humble 的 resilient 使用 WAL + synchronous=NORMAL，避免普通读事务阻塞提交。
    # 每个写缓存最多 16 MiB（双缓冲），不使用默认的 100 MiB × 2。
    proc = subprocess.Popen([
        'ros2', 'bag', 'record', '-s', 'sqlite3', '--storage-preset-profile', 'resilient',
        '--max-cache-size', str(16 * 1024**2), '--qos-profile-overrides-path', str(qos_path),
        '-o', str(bag), '-b', str(SPLIT_BYTES), *topics,
    ], stdin=subprocess.DEVNULL, start_new_session=True)
    try:
        while proc.poll() is None:
            elapsed = time.monotonic() - start
            if seconds and elapsed >= seconds:
                break
            free = shutil.disk_usage(run).free
            if free <= RESERVE_BYTES:
                print(f'剩余空间 {free / GIB:.2f} GiB，停止录制以保护磁盘。', flush=True)
                break
            if elapsed >= next_report:
                size = sum(p.stat().st_size for p in bag.glob('*.db3'))
                warning = '，主文件未增长，请检查输入和写盘' if size == previous_size else ''
                print(f'已录 {elapsed:.0f} 秒，分卷约 {size / 1024**2:.1f} MiB，'
                      f'剩余 {free / GIB:.2f} GiB{warning}', flush=True)
                previous_size = size
                next_report += 10
            try:
                proc.wait(timeout=min(2, seconds - elapsed) if seconds else 2)
            except subprocess.TimeoutExpired:
                continue
    except KeyboardInterrupt:
        print('正在结束录制，请等待写盘。', flush=True)
    finally:
        # 二次 Ctrl+C 不要打断子进程的 WAL 合并、元数据落盘。
        previous = {sig: signal.signal(sig, signal.SIG_IGN)
                    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        try:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            proc.wait()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
    metadata = bag / 'metadata.yaml'
    incomplete = proc.returncode != 0 or not metadata.is_file()
    if incomplete:
        msg = f'录制异常结束（退出码 {proc.returncode}），只保留已写入的部分，末尾可能缺帧。'
        (run / 'INCOMPLETE.txt').write_text(msg + '\n')
        print(msg, file=sys.stderr, flush=True)
        if not metadata.exists() and any(bag.glob('*.db3')):
            print('录包进程已退出，尝试重建元数据。', flush=True)
            subprocess.run(['ros2', 'bag', 'reindex', '-s', 'sqlite3', str(bag)], check=True)
        if not metadata.is_file():
            raise SystemExit(f'没有可汇总的录包，请检查 {bag}')
    return not incomplete


def summarize(run, sample_ms, topics):
    """只读已保存的点云，按 stamp 配对；缺消息留空，区别于收到空云。"""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2

    metadata = yaml.safe_load((run / 'input/metadata.yaml').read_text())['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']: t['message_count'] for t in metadata['topics_with_message_count']}
    print('各话题消息数：', counts, flush=True)
    for topic in topics:
        if topic != '/tf_static' and not counts.get(topic):
            print(f'警告：未录到 {topic}', file=sys.stderr)
    if not counts.get(BODY):
        raise SystemExit('缺少跟踪器输入，已保留录包，请检查话题后重录。')

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run / 'input'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(CLOUDS)))
    rows, samples = {}, []
    # 均匀抽取最多九帧预览，原始 bag 不抽帧、不降采样。
    n = counts.get(PREFIX + 'current', 0)
    selected = {i * (n - 1) // 8 for i in range(9)}
    index = 0
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, PointCloud2)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        name = CLOUDS[topic]
        rows.setdefault(stamp, {})[name] = msg.width * msg.height
        if name == 'current':
            if index in selected:
                samples.append((index, msg))
            index += 1
    # 仅稀疏化分析清单。不要抽掉原包的相邻帧，否则无法复测轨迹初始化和短时漏检。
    fields = ['end_ns', *CLOUDS.values()]
    last_sample = None
    sample_count = 0
    with (run / 'frames.csv').open('w', newline='') as f, (run / 'samples.csv').open('w', newline='') as s:
        writer = csv.DictWriter(f, fieldnames=fields)
        subset = csv.DictWriter(s, fieldnames=fields)
        writer.writeheader()
        subset.writeheader()
        for stamp, row in sorted(rows.items()):
            frame = {'end_ns': stamp, **row}
            writer.writerow(frame)
            if 'body' in row and (last_sample is None or stamp - last_sample >= sample_ms * 10**6):
                subset.writerow(frame)
                last_sample = stamp
                sample_count += 1
    print(f'samples.csv：保留 {sample_count} 个输入帧索引，最小间隔 {sample_ms} ms')
    stamps = sorted(stamp for stamp, row in rows.items() if 'body' in row)
    if len(stamps) > 1:
        gap_ms = max(b - a for a, b in zip(stamps, stamps[1:])) / 1e6
        print(f'body 帧尾最大间隔 {gap_ms:.1f} ms（含上游间隔和可能的漏帧）')
    for name in CLOUDS.values():
        sizes = [row[name] for row in rows.values() if name in row]
        if sizes:
            print(f'{name}: {len(sizes)} 帧，每帧点数中位数 {median(sizes):g}')
    if samples:
        preview(run, samples)


def preview(run, samples):
    """将 map 当前帧按高度着色，用统一场地范围输出 XY 俯视图。"""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from sensor_msgs_py.point_cloud2 import read_points_numpy

    fig, axes = plt.subplots(3, 3, figsize=(12, 12), layout='constrained')
    for ax in axes.flat:
        ax.set_visible(False)
    for ax, (index, msg) in zip(axes.flat, samples):
        xyz = read_points_numpy(msg, field_names=['x', 'y', 'z'])
        ax.set_visible(True)
        image = ax.scatter(xyz[:, 0], xyz[:, 1], c=xyz[:, 2], s=1.5, vmin=0, vmax=2, cmap='viridis')
        ax.set(aspect='equal', xlim=(-5.5, 5.5), ylim=(-5.5, 5.5),
               title=f'current #{index + 1}  |  {len(xyz)} pts', xlabel='map X (m)', ylabel='map Y (m)')
        ax.grid(alpha=0.15)
    fig.colorbar(image, ax=axes, label='map Z (m)', shrink=0.7)
    fig.savefig(run / 'overview.png', dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=int, default=60, help='默认 60 秒，0 表示持续录制到 Ctrl+C 或磁盘余量不足')
    parser.add_argument('--sample-ms', type=int, default=500, help='分析清单最小帧间隔，默认 500 ms，不影响原包')
    parser.add_argument('--full', action='store_true', help='额外保存原始 Livox、IMU 和完整调试层，写盘负担较大')
    parser.add_argument('--note', default='', help='场景、动作和预期目标，写入 note.txt')
    parser.add_argument('--output', type=Path, default=Path.home() / 'point_lio/tracker_logs')
    args = parser.parse_args()
    if args.seconds < 0 or args.sample_ms < 0:
        parser.error('--seconds 和 --sample-ms 不能为负数')
    try:
        if args.full:
            import livox_ros_driver2.msg  # noqa: F401
        import vehicle_tracking_interfaces.msg  # noqa: F401
    except ImportError:
        parser.error('请先 source ROS 2、livox_ws 和 point_lio 的 setup.bash')
    run = args.output.expanduser() / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    run.mkdir(parents=True)
    if shutil.disk_usage(run).free <= RESERVE_BYTES:
        parser.error('录制目录所在磁盘剩余空间不足 5 GiB，请更换 --output 目录')
    (run / 'note.txt').write_text(args.note + '\n')
    shutil.copy2(Path(__file__).resolve().parents[1] / 'config/tracker.yaml', run / 'tracker.yaml')
    params = snapshot(run, '/vehicle_tracker_node', 'actual_params.yaml')
    lio = snapshot(run, '/laserMapping', 'point_lio_params.yaml')
    print('Point-LIO point_filter_num =', lio.get('point_filter_num', '未读到'))
    prior = Path(params.get('prior_map_path', ''))
    if prior.is_absolute() and prior.is_file():
        shutil.copy2(prior, run / 'prior.pcd')
    else:
        print('警告：未复制先验地图，请另行保存本次使用的 PCD。', file=sys.stderr)
    # 录包器单独运行在新会话中，终止脚本时也要通知它正常收尾。
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGHUP, signal.default_int_handler)
    topics = FULL_TOPICS if args.full else TOPICS
    complete = record(run, args.seconds, topics)
    print('录包已写盘，正在汇总各分卷，长录包需要一些时间。', flush=True)
    summarize(run, args.sample_ms, topics)
    if not complete:
        raise SystemExit(f'仅恢复部分数据：{run}')
    print(f'已保存：{run}')


if __name__ == '__main__':
    main()

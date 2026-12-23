"""通过一条 Docker 标准输出流传送地图动态目标，不传规划详情。"""
import json
import select
import sys
import time

import rclpy
from autoware_perception_msgs.msg import PredictedObjects, TrackedObjects
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, '/tmp')
from planner_web_collector import summarize


def main():
    """保留各话题最新一帧；网页服务断开时随标准输入关闭而退出。"""
    rclpy.init()
    node = rclpy.create_node('viewer_map_stream', start_parameter_services=False)
    frames = {}

    def receive(msg, key):
        """用接收时间排除长时间没有更新的数据。"""
        frames[key] = (time.monotonic(), msg)

    for key, kind, topic in [
        ('ego', Odometry, '/localization/kinematic_state'),
        ('objects', PredictedObjects, '/perception/object_recognition/objects'),
        ('truth', TrackedObjects, '/simulation/dummy_perception_publisher/output/debug/ground_truth_objects'),
    ]:
        node.create_subscription(kind, topic, lambda msg, k=key: receive(msg, k), qos_profile_sensor_data)

    def publish():
        """仅发送坐标、速度和轮廓，排除消息原文及预测路径。"""
        packet = {}
        for key, (stamp, msg) in frames.items():
            if time.monotonic() - stamp < 0.7:
                packet[key] = summarize(msg)['ego' if key == 'ego' else 'objects']
        print(json.dumps(packet, separators=(',', ':'), allow_nan=False), flush=True)

    node.create_timer(0.08, publish)
    try:
        while not select.select([sys.stdin], [], [], 0)[0]:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

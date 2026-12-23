"""向本机规划仿真的 RViz 兼容接口发布单次交互消息。"""
import json
import math
import sys
import time
import uuid

import rclpy
from autoware_simulation_msgs.msg import SimulatedObject
from autoware_perception_msgs.msg import ObjectClassification, Shape
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.duration import Duration

TOPICS = {
    "initial": "/initialpose",
    "goal": "/planning/mission_planning/goal",
    "rough": "/rviz/routing/rough_goal",
    "checkpoint": "/planning/mission_planning/checkpoint",
}
OBJECTS = {
    "pedestrian": (ObjectClassification.PEDESTRIAN, 0.6, 0.6, 1.7),
    "car": (ObjectClassification.CAR, 4.0, 1.8, 1.6),
    "bus": (ObjectClassification.BUS, 10.0, 2.5, 3.2),
}
DUMMY = "/simulation/dummy_perception_publisher/object_info"


def number(req, key, low, high):
    """拒绝超范围和非有限数值。"""
    value = req.get(key)
    if type(value) not in (float, int) or not low <= value <= high:
        raise ValueError("无效的坐标、方向或速度 " + key)
    return float(value)


def build(req):
    """按地图坐标和拖动方向构造与 RViz 同类型的消息。"""
    action = req["action"]
    if action == "clear":
        if req.get("confirm") is not True:
            raise ValueError("需要确认清空所有模拟目标")
        return DUMMY, SimulatedObject(action=SimulatedObject.DELETE_ALL)
    topic = TOPICS.get(action, DUMMY)
    z = number(req, "z", -1000, 10000)
    if action == "initial":
        msg = PoseWithCovarianceStamped()
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = (math.pi / 12) ** 2
        pose = msg.pose.pose
    elif action in TOPICS:
        msg = PoseStamped()
        pose = msg.pose
    elif action in OBJECTS:
        label, length, width, height = OBJECTS[action]
        msg = SimulatedObject(action=SimulatedObject.ADD)
        msg.id.uuid = list(uuid.uuid4().bytes)
        msg.classification.label = label
        msg.classification.probability = 1.0
        msg.shape.type = Shape.CYLINDER if action == "pedestrian" else Shape.BOUNDING_BOX
        msg.shape.dimensions.x, msg.shape.dimensions.y, msg.shape.dimensions.z = length, width, height
        speed = number(req, "speed", 0, 30)
        msg.min_velocity = msg.max_velocity = speed
        msg.initial_state.twist_covariance.twist.linear.x = speed
        pose = msg.initial_state.pose_covariance.pose
        # 当前模拟发布器启用 use_base_link_z，使用相对高度。
        z = height / 2
    else:
        raise ValueError("不支持的工具")
    pose.position.x = number(req, "x", -1e6, 1e6)
    pose.position.y = number(req, "y", -1e6, 1e6)
    pose.position.z = z
    half = number(req, "yaw", -math.pi, math.pi) / 2
    pose.orientation.z, pose.orientation.w = math.sin(half), math.cos(half)
    return topic, msg


def send(node, req):
    """等待仿真订阅者就绪，单次发送，不自动重试添加或删除。"""
    topic, msg = build(req)
    pub = node.create_publisher(type(msg), topic, 5)
    deadline = time.monotonic() + 4
    expected = "dummy_perception_publisher" if topic == DUMMY else (
        "autoware_initial_pose_adaptor" if topic == "/initialpose" else "autoware_routing_adaptor")
    while time.monotonic() < deadline:
        if pub.get_subscription_count() and any(
            item.node_name == expected for item in node.get_subscriptions_info_by_topic(topic)
        ):
            break
        rclpy.spin_once(node, timeout_sec=0.05)
    else:
        raise RuntimeError("未连接仿真订阅者 " + expected)
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    pub.publish(msg)
    if not pub.wait_for_all_acked(Duration(seconds=2)):
        raise RuntimeError("消息已发出，等待确认超时，请核对地图")
    return {"topic": topic}


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("web_map_tools", start_parameter_services=False)
    try:
        print(json.dumps(send(node, json.load(sys.stdin))))
    except Exception as exc:
        print(json.dumps({"error": str(exc) or "发送失败"}))
    finally:
        node.destroy_node()
        rclpy.shutdown()

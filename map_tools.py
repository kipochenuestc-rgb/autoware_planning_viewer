"""向本机规划仿真的 RViz 兼容接口发布单次交互消息。"""
import json
import math
import sys
import time
import uuid
from pathlib import Path
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute, SetRoutePoints
from autoware_adapi_v1_msgs.msg import RouteState
from nav_msgs.msg import Odometry
from autoware_adapi_v1_msgs.msg import OperationModeState as Mode
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from autoware_perception_msgs.msg import TrackedObjects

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
        z = 0.0
    else:
        raise ValueError("不支持的工具")
    pose.position.x = number(req, "x", -1e6, 1e6)
    pose.position.y = number(req, "y", -1e6, 1e6)
    pose.position.z = z
    half = number(req, "yaw", -math.pi, math.pi) / 2
    pose.orientation.z, pose.orientation.w = math.sin(half), math.cos(half)
    return topic, msg


def is_sim_launch(process):
    """匹配 ROS 2 规划仿真启动命令，排除 docker-init 和普通文本参数。"""
    try:
        args = (process / "cmdline").read_bytes().split(b"\0")
    except OSError:
        return False
    if args[0].rsplit(b"/", 1)[-1].startswith(b"python"):
        args = args[1:]
    if len(args) < 3 or args[0].rsplit(b"/", 1)[-1] != b"ros2" or args[1] != b"launch":
        return False
    return (args[2] == b"/sim/config/planning_simulator.launch.xml" or
            args[2:4] == [b"autoware_launch", b"planning_simulator.launch.xml"])


def check_sim():
    """优先核对启动脚本记录的 PID，直接启动的 Docker 容器按进程识别。"""
    proc = Path("/proc")
    try:
        pid = int(Path("/tmp/autoware-planning-sim.pid").read_text())
    except (OSError, ValueError):
        pid = None
    if pid and is_sim_launch(proc / str(pid)):
        return
    if not any(is_sim_launch(p) for p in proc.iterdir() if p.name.isdecimal()):
        raise RuntimeError("未找到运行中的 Autoware 规划仿真，请检查仿真容器")


def wait(node, condition, message):
    """等待 ROS 回调更新，超时后提示用户。"""
    deadline = time.monotonic() + 3
    while not condition():
        if time.monotonic() > deadline:
            raise RuntimeError(message)
        rclpy.spin_once(node, timeout_sec=0.1)


def routes(node):
    """订阅持久路线状态，避免使用旧路线消息判断能否起步。"""
    states = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(RouteState, "/api/routing/state", states.append, qos)
    wait(node, lambda: states, "未收到路线状态")
    return states


def routing(node, name, request):
    """检查路线服务的实际规划结果。"""
    kind = ClearRoute if name == "clear_route" else SetRoutePoints
    client = node.create_client(kind, "/api/routing/" + name)
    if not client.wait_for_service(timeout_sec=1.5):
        raise RuntimeError("路线服务未就绪")
    future = client.call_async(request)
    wait(node, future.done, "路线服务超时，请核对地图")
    status = future.result().status
    if not status.success:
        raise RuntimeError("规划失败，请检查终点位置、朝向和车身余量。 " + status.message)


def set_goal(node, req):
    """停车后替换终点；只有到达后的旧路线需要先清除。"""
    check_sim()
    _, msg = build(req)
    modes, odom = [], []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Mode, "/api/operation_mode/state", modes.append, qos)
    node.create_subscription(Odometry, "/localization/kinematic_state", odom.append, 1)
    states = routes(node)
    wait(node, lambda: modes and odom, "请先设置初始位姿")
    if modes[-1].mode != Mode.STOP or modes[-1].is_in_transition or abs(odom[-1].twist.twist.linear.x) > 0.05:
        raise RuntimeError("请点击停车，等车辆停稳后再设置终点")
    if states[-1].state == RouteState.ARRIVED:
        routing(node, "clear_route", ClearRoute.Request())
        wait(node, lambda: states[-1].state == RouteState.UNSET, "旧路线尚未清除")
    if states[-1].state not in (RouteState.SET, RouteState.UNSET):
        raise RuntimeError("路线正在更新，请稍后再试")
    service = "change_route_points" if states[-1].state == RouteState.SET else "set_route_points"
    request = SetRoutePoints.Request()
    request.header.frame_id = "map"
    request.header.stamp = node.get_clock().now().to_msg()
    request.goal = msg.pose
    request.option.allow_goal_modification = req["action"] == "rough"
    routing(node, service, request)
    wait(node, lambda: states[-1].state == RouteState.SET, "新路线尚未就绪")
    return {"message": "新路线已设置，显示“可运行”后点击运行"}


def change_mode(node, run):
    """自动驾驶要求路线有效，停车不受路线状态限制。"""
    check_sim()
    if run and routes(node)[-1].state != RouteState.SET:
        raise RuntimeError("请重新设置终点")
    target = Mode.AUTONOMOUS if run else Mode.STOP
    service = "/api/operation_mode/change_to_" + ("autonomous" if run else "stop")
    client = node.create_client(ChangeOperationMode, service)
    modes = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Mode, "/api/operation_mode/state", modes.append, qos)
    if not client.wait_for_service(timeout_sec=3):
        raise RuntimeError("仿真模式服务不可用")
    if run:
        deadline = time.monotonic() + 3
        while not modes and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not modes or modes[-1].mode != Mode.STOP or modes[-1].is_in_transition or not modes[-1].is_autonomous_mode_available:
            raise RuntimeError("请先停车，设置初始位姿和终点，等待自动驾驶就绪")
    future = client.call_async(ChangeOperationMode.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=4)
    if not future.done():
        raise RuntimeError("请求超时，请在 RViz 核对驾驶模式")
    result = future.result().status
    if not result.success:
        raise RuntimeError(result.message or "Autoware 拒绝切换模式")
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        if modes and modes[-1].mode == target and not modes[-1].is_in_transition:
            return {"message": "已进入自动驾驶" if run else "已切换到停车模式"}
        rclpy.spin_once(node, timeout_sec=0.1)
    raise RuntimeError("尚未确认模式切换，请查看 RViz")


def edit_object(node, req, frames):
    """按仿真 UUID 修改或删除单个目标，先确认目标仍存在。"""
    check_sim()
    ident = uuid.UUID(req["uuid"]).bytes
    topic = "/simulation/dummy_perception_publisher/output/debug/ground_truth_objects"
    node.create_subscription(TrackedObjects, topic, frames.append, qos_profile_sensor_data)
    wait(node, lambda: frames, "未收到仿真目标")
    obj = next((o for o in frames[-1].objects if bytes(o.object_id.uuid) == ident), None)
    if not obj:
        raise RuntimeError("目标已离开或被清除，请重新选择")
    if req["action"] == "delete":
        if req.get("confirm") is not True:
            raise ValueError("请确认删除此障碍物")
        return DUMMY, SimulatedObject(action=SimulatedObject.DELETE, id=obj.object_id)
    kind = req["kind"]
    if kind not in OBJECTS:
        raise ValueError("不支持的目标类型")
    _, msg = build(dict(req, action=kind, z=0))
    msg.action = SimulatedObject.MODIFY
    msg.id.uuid = list(ident)
    dims = msg.shape.dimensions
    dims.x = number(req, "length", 0.1, 30)
    dims.y = number(req, "width", 0.1, 10)
    dims.z = number(req, "height", 0.1, 10)
    if not req.get("move"):
        p = obj.kinematics.pose_with_covariance.pose.position
        pos = msg.initial_state.pose_covariance.pose.position
        pos.x, pos.y = p.x, p.y
    return DUMMY, msg


def send(node, req):
    """等待仿真订阅者就绪，单次发送，不自动重试添加或删除。"""
    if req.get("action") in ("run", "stop"):
        return change_mode(node, req["action"] == "run")
    if req.get("action") in ("goal", "rough"):
        return set_goal(node, req)
    editing = req["action"] in ("edit", "delete")
    frames = []
    topic, msg = edit_object(node, req, frames) if editing else build(req)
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
    if req["action"] == "delete":
        frames.clear()
        wait(node, lambda: frames and all(o.object_id != msg.id for o in frames[-1].objects),
             "尚未确认删除，请核对地图")
        return {"message": "已删除障碍物 · " + req["uuid"][:8]}
    return {"message": "已发送障碍物属性更新"} if editing else {"topic": topic}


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

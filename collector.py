"""Read-only ROS graph and message sampler. Runs inside the simulation container."""
import array
import collections
import json
import math
import os
import time
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from composition_interfaces.srv import ListNodes

OUTPUT = Path('/tmp/planner-web-state.json')


def compact(value, depth=0):
    if isinstance(value, (str, bool, int)) or value is None:
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if hasattr(value, 'get_fields_and_field_types'):
        return {key: compact(getattr(value, key), depth + 1)
                for key in value.get_fields_and_field_types()}
    if hasattr(value, 'tolist'):
        return compact(value.tolist(), depth)
    if isinstance(value, (list, tuple, array.array, bytes)):
        count = len(value)
        if count > 20:
            return {'array_length': count, 'first_items': [compact(x, depth + 1) for x in value[:8]]}
        return [compact(x, depth + 1) for x in value]
    return str(value)


def summarize(msg):
    if hasattr(msg, 'markers'):
        # Avoid serializing large marker polygons. The text markers carry BPP decisions.
        markers = [{'ns': m.ns, 'id': m.id, 'text': m.text}
                   for m in msg.markers if m.action == 0 and m.text and
                   m.ns.startswith(('others_', 'target_objects_', 'avoidable_target_objects_', 'unavoidable_target_objects_')) and
                   m.ns.endswith(('_info', '_info_reason'))]
        return {'raw': {'markers': markers}}
    if hasattr(msg, 'avoidance_info'):
        return {'raw': {'avoidance_info': [compact(o) for o in msg.avoidance_info]}}
    result = {'raw': compact(msg)}
    if hasattr(msg, 'header'):
        result['frame_id'] = msg.header.frame_id
    if hasattr(msg, 'points'):
        points = []
        for item in msg.points:
            p = getattr(item, 'point', item)
            points.append([p.pose.position.x, p.pose.position.y,
                           p.longitudinal_velocity_mps,
                           getattr(p, 'acceleration_mps2', None)])
        step = max(1, math.ceil(len(points) / 3000))
        result['points'] = points[::step]
        if points and result['points'][-1] != points[-1]:
            result['points'].append(points[-1])
        result['summary'] = {
            'point_count': len(points),
            'length_m': round(sum(math.hypot(b[0] - a[0], b[1] - a[1])
                                  for a, b in zip(points, points[1:])), 2),
            'max_velocity_mps': round(max((p[2] for p in points), default=0), 3),
            'zero_velocity_points': sum(abs(p[2]) < 0.01 for p in points),
            'frame_id': msg.header.frame_id,
        }
        result['bounds'] = {
            key: [[p.x, p.y, p.z] for p in getattr(msg, key, [])]
            for key in ('left_bound', 'right_bound')
        }
    if hasattr(msg, 'segments'):
        result['lane_ids'] = [str(item.id) for segment in msg.segments for item in segment.primitives]
        result['goal'] = [msg.goal_pose.position.x, msg.goal_pose.position.y]
    if hasattr(msg, 'factors'):
        result['stops'] = [{'behavior': f.behavior, 'module': f.module, 'detail': f.detail,
                            'points': [[p.pose.position.x, p.pose.position.y] for p in f.control_points]}
                           for f in msg.factors]
    if hasattr(msg, 'objects'):
        result['objects'] = []
        for obj in msg.objects:
            k = obj.kinematics
            pose = getattr(k, 'initial_pose_with_covariance', None) or getattr(k, 'pose_with_covariance', None)
            if pose:
                p = pose.pose.position
                label = max(obj.classification, key=lambda x: x.probability).label if obj.classification else 0
                q = pose.pose.orientation
                velocity = (getattr(k, 'initial_twist_with_covariance', None) or k.twist_with_covariance).twist.linear
                result['objects'].append({'uuid': bytes(obj.object_id.uuid).hex(),
                                          'speed': compact(math.hypot(velocity.x, velocity.y)),
                                          'x': p.x, 'y': p.y, 'z': p.z, 'label': label,
                                          'yaw': math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
                                          'length': obj.shape.dimensions.x, 'width': obj.shape.dimensions.y,
                                          'height': obj.shape.dimensions.z})
    if hasattr(msg, 'pose') and hasattr(msg.pose, 'pose'):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        result['ego'] = {'x': p.x, 'y': p.y, 'z': p.z, 'speed': msg.twist.twist.linear.x,
                         'yaw': math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))}
    return result


def main():
    rclpy.init()
    node = rclpy.create_node('planner_web_observer')
    subscriptions, samples, times = {}, {}, {}
    graph = {'nodes': [], 'topics': {}}
    errors = []
    component_clients = {}
    component_members = {}

    def update_components(container):
        if container not in component_clients:
            component_clients[container] = node.create_client(ListNodes, container + '/_container/list_nodes')
        client = component_clients[container]
        if not client.service_is_ready():
            return
        future = client.call_async(ListNodes.Request())

        def received(done):
            try:
                component_members[container] = list(done.result().full_node_names)
            except Exception:
                pass

        future.add_done_callback(received)
    avoidance_topics = ('/behavior_path_planner/debug/static_obstacle_avoidance',
                        '/behavior_path_planner/info/static_obstacle_avoidance',
                        '/behavior_path_planner/debug/avoidance_debug_message_array')
    supported = {
        'Path', 'PathWithLaneId', 'Trajectory', 'LaneletRoute', 'RouteState',
        'Scenario', 'VelocityLimit', 'VelocityLimitClearCommand', 'PlanningFactorArray',
        'PlanningValidatorStatus', 'MissionRemainingDistanceTime', 'MetricArray',
        'PoseStamped', 'PoseWithUuidStamped', 'Bool', 'CooperateStatusArray',
        'HazardLightsCommand', 'TurnIndicatorsCommand', 'OccupancyGrid',
        'Float32Stamped', 'Float64Stamped', 'Control', 'OperationModeState',
        'Odometry', 'PredictedObjects', 'TrafficLightGroupArray', 'AutoModeStatus', 'StringStamped',
    }

    def receive(topic, msg):
        now = time.time()
        times[topic].append(now)
        # 驾驶模式仅在变化时发布，不能丢掉紧随过渡态的最终状态。
        if topic not in ('/api/operation_mode/state', '/planning/mission_planning/state',
                         '/planning/mission_planning/route', '/planning/route') and now - samples.get(topic, {}).get('received_at', 0) < 0.45:
            return
        try:
            sample = dict(summarize(msg), received_at=now)
            # 同一路线的靠停修正会覆盖 goal_pose，保留首次收到的目标作为对照。
            if topic in ('/planning/mission_planning/route', '/planning/route') and 'goal' in sample:
                previous = samples.get(topic, {})
                uid = sample['raw'].get('uuid')
                if uid and previous.get('raw', {}).get('uuid') == uid:
                    sample['original_goal'] = previous.get('original_goal', previous['goal'])
                else:
                    sample['original_goal'] = sample['goal']
            samples[topic] = sample
        except Exception as exc:
            errors.append(topic + ': ' + str(exc))
            del errors[:-8]

    def discover():
        nodes, topics = [], {}
        for name, namespace in sorted(node.get_node_names_and_namespaces()):
            if not namespace.startswith('/planning'):
                continue
            full_name = namespace.rstrip('/') + '/' + name
            try:
                inputs = node.get_subscriber_names_and_types_by_node(name, namespace)
                outputs = node.get_publisher_names_and_types_by_node(name, namespace)
                services = node.get_service_names_and_types_by_node(name, namespace)
            except Exception:
                continue
            kind = 'container' if 'container' in name else 'transform' if 'transform_listener' in name else 'module'
            if kind == 'container':
                update_components(full_name)
            # 调参菜单只显示提供完整读取接口的节点。
            service_names = {t for t, _ in services}
            readable = all(full_name + '/' + suffix in service_names
                           for suffix in ('list_parameters', 'get_parameters', 'describe_parameters'))
            nodes.append({'parameter_service': readable, 'id': full_name, 'name': name, 'kind': kind,
                          'inputs': [t for t, _ in inputs], 'outputs': [t for t, _ in outputs],
                          'services': [{'name': t, 'types': types} for t, types in services
                                       if not t.endswith(('get_parameters', 'set_parameters', 'describe_parameters',
                                                          'list_parameters', 'get_parameter_types', 'set_parameters_atomically'))]})
            for direction, items in [('subscribers', inputs), ('publishers', outputs)]:
                for topic, types in items:
                    info = topics.setdefault(topic, {'type': types[0], 'publishers': [], 'subscribers': []})
                    info[direction].append(full_name)
        for topic, types in node.get_topic_names_and_types():
            if topic in topics or topic in ('/simulation/dummy_perception_publisher/output/debug/ground_truth_objects',
                                            '/localization/kinematic_state', '/api/operation_mode/state',
                                            '/control/command/control_cmd', '/perception/object_recognition/objects'):
                topics.setdefault(topic, {'type': types[0], 'publishers': [], 'subscribers': []})
        for topic, info in topics.items():
            info['external_publishers'] = []
            info['external_subscribers'] = []
            # Resolve the Planning boundary using actual DDS endpoints.
            if topic not in ('/rosout', '/parameter_events', '/diagnostics', '/tf', '/tf_static') and not any(
                part in topic for part in ('/debug/', '/marker', '/virtual_wall', '/processing_time',
                                          '/planning_factors/', '/cooperate_status/', '/auto_mode_status/')
            ):
                for direction, endpoints in (
                    ('external_publishers', node.get_publishers_info_by_topic(topic)),
                    ('external_subscribers', node.get_subscriptions_info_by_topic(topic)),
                ):
                    info[direction] = sorted({
                        endpoint.node_namespace.rstrip('/') + '/' + endpoint.node_name
                        for endpoint in endpoints
                        if not endpoint.node_namespace.startswith('/planning')
                        and endpoint.node_name != 'planner_web_observer'
                    })
            msg_type = info['type'].split('/')[-1]
            avoidance = topic.endswith(avoidance_topics) and msg_type in ('MarkerArray', 'AvoidanceDebugMsgArray')
            truth = topic == '/simulation/dummy_perception_publisher/output/debug/ground_truth_objects'
            if topic in subscriptions or (msg_type not in supported and not avoidance and not truth) or topic in ('/rosout', '/parameter_events'):
                continue
            if not truth and not avoidance and '/debug/' in topic and msg_type not in ('Path', 'PathWithLaneId', 'Trajectory') and not topic.endswith('/debug/internal_state'):
                continue
            try:
                endpoints = node.get_publishers_info_by_topic(topic)
                if not endpoints:
                    continue
                durability = DurabilityPolicy.TRANSIENT_LOCAL if all(
                    x.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for x in endpoints
                ) else DurabilityPolicy.VOLATILE
                reliability = ReliabilityPolicy.RELIABLE if all(
                    x.qos_profile.reliability == ReliabilityPolicy.RELIABLE for x in endpoints
                ) else ReliabilityPolicy.BEST_EFFORT
                qos = QoSProfile(depth=1, reliability=reliability, durability=durability)
                times[topic] = collections.deque(maxlen=150)
                subscriptions[topic] = node.create_subscription(
                    get_message(info['type']), topic, lambda msg, key=topic: receive(key, msg), qos)
            except Exception as exc:
                errors.append(topic + ': ' + str(exc))
                del errors[:-8]
        graph.update(nodes=nodes, topics=topics)

    def write():
        now = time.time()
        for topic, sample in samples.items():
            recent = [t for t in times[topic] if now - t < 5]
            sample['hz'] = round((len(recent) - 1) / (recent[-1] - recent[0]), 1) if len(recent) > 1 else 0
        state = dict(graph, updated_at=now, samples=samples, errors=errors, components=component_members,
                     subscription_count=len(subscriptions))
        temporary = OUTPUT.with_suffix('.tmp')
        temporary.write_text(json.dumps(state, ensure_ascii=False, allow_nan=False))
        os.replace(temporary, OUTPUT)

    node.create_timer(8, discover)
    node.create_timer(0.75, write)
    discover()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

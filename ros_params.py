"""在仿真容器中处理一次 Planning 参数请求，标准输入输出使用 JSON。"""
import json
import math
import re
import sys
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterValue
from rcl_interfaces.srv import DescribeParameters, GetParameters, ListParameters, SetParameters

FIELDS = ["", "bool_value", "integer_value", "double_value", "string_value",
          "byte_array_value", "bool_array_value", "integer_array_value",
          "double_array_value", "string_array_value"]


def encode(value):
    """以文本传输数值，防止浏览器把 64 位整数截断。"""
    kind = value.type
    if not kind:
        return ""
    raw = getattr(value, FIELDS[kind])
    if kind == 4:
        return raw
    if kind == 5:
        raw = [x[0] if isinstance(x, bytes) else x for x in raw]
    elif kind > 5:
        raw = list(raw)
    return json.dumps(raw, ensure_ascii=False)


def decode(kind, text):
    """按 ROS 原类型解析输入，拒绝非有限数值和隐式类型转换。"""
    if not 1 <= kind < len(FIELDS) or not isinstance(text, str):
        raise ValueError("参数未初始化或输入无效")
    raw = text if kind == 4 else json.loads(text)
    if kind >= 5 and type(raw) is not list:
        raise ValueError("请输入 JSON 数组")
    values = raw if kind >= 5 else [raw]
    scalar = kind if kind < 5 else kind - 5
    for item in values:
        if kind == 5:
            valid = type(item) is int and 0 <= item <= 255
        elif scalar == 3:
            valid = type(item) in (float, int) and math.isfinite(item)
        elif scalar == 2:
            valid = type(item) is int and -(2**63) <= item < 2**63
        else:
            valid = type(item) is (bool if scalar == 1 else str)
        if not valid:
            raise ValueError("输入值与参数类型或范围不符")
    if kind == 5:
        raw = [bytes([x]) for x in raw]
    elif scalar == 3:
        raw = list(map(float, values)) if kind >= 5 else float(raw)
    return ParameterValue(type=kind, **{FIELDS[kind]: raw})


def module_inventory(node, targets):
    """只读查询各规划节点的启动模块，空数组、未声明和查询失败分别返回。"""
    if not isinstance(targets, list) or not 1 <= len(targets) <= 64:
        raise ValueError("节点数量无效")
    pending = {}
    result = {}
    for target in set(targets):
        if not re.fullmatch(r"/planning/(?:[A-Za-z0-9_]+/)*[A-Za-z0-9_]+", target):
            raise ValueError("仅支持 Planning 节点")
        client = node.create_client(ListParameters, target + "/list_parameters")
        pending[target] = (client, None, False)
    deadline = time.monotonic() + 4
    while pending and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.025)
        for target, (client, future, reading) in list(pending.items()):
            if future is None:
                if client.service_is_ready():
                    request = (GetParameters.Request(names=["launch_modules"]) if reading else
                               ListParameters.Request(prefixes=["launch_modules"], depth=1))
                    pending[target] = (client, client.call_async(request), reading)
                continue
            if not future.done():
                continue
            del pending[target]
            if future.exception():
                continue
            response = future.result()
            if reading:
                if response.values and response.values[0].type == 9:
                    result[target] = [v.strip() for v in response.values[0].string_array_value if v.strip()]
            elif "launch_modules" in response.result.names:
                pending[target] = (node.create_client(GetParameters, target + "/get_parameters"), None, True)
            else:
                result[target] = None
    return {"modules": result}


def process(node, req):
    """读取所有已声明参数，或核对旧值后写入单个参数并回读。"""
    target = req["node"]
    if not re.fullmatch(r"/planning/(?:[A-Za-z0-9_]+/)*[A-Za-z0-9_]+", target):
        raise ValueError("仅支持 Planning 节点")
    if req["action"] == "modules":
        return module_inventory(node, req["targets"])
    clients = {}

    def call(service, suffix, **kwargs):
        """复用同一请求中的客户端，限制发现和响应等待时间。"""
        if suffix not in clients:
            clients[suffix] = node.create_client(service, target + "/" + suffix)
        client = clients[suffix]
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError("节点未提供参数服务或发现超时")
        future = client.call_async(service.Request(**kwargs))
        rclpy.spin_until_future_complete(node, future, timeout_sec=4)
        if not future.done():
            raise RuntimeError("ROS 响应超时，请重新读取参数确认")
        return future.result()

    def read(names):
        """读取参数及类型、只读标志和描述。"""
        desc = call(DescribeParameters, "describe_parameters", names=names).descriptors
        vals = call(GetParameters, "get_parameters", names=names).values
        if len(desc) != len(names) or len(vals) != len(names):
            raise RuntimeError("参数列表已变化，请刷新")
        rows = []
        for name, meta, value in zip(names, desc, vals):
            ranges = list(meta.integer_range) + list(meta.floating_point_range)
            hints = [meta.description, meta.additional_constraints]
            hints.extend(f"{r.from_value} ～ {r.to_value}  步长 {r.step}" for r in ranges)
            rows.append(dict(name=name, type=value.type, value=encode(value),
                             readonly=meta.read_only or not value.type,
                             hint=" · ".join(filter(None, hints))))
        return rows

    if req["action"] == "list":
        names = sorted(call(ListParameters, "list_parameters", prefixes=[], depth=0).result.names)
        rows = []
        for i in range(0, len(names), 128):
            rows.extend(read(names[i:i+128]))
        return {"rows": rows}
    if req["action"] != "set":
        raise ValueError("不支持的操作")
    name = req["name"]
    before = read([name])[0]
    if before["readonly"] or before["type"] != req["type"] or before["value"] != req["old"]:
        raise ValueError("只读或参数已变化，请刷新后重试")
    value = decode(before["type"], req["value"])
    result = call(SetParameters, "set_parameters", parameters=[Parameter(name=name, value=value)]).results[0]
    if not result.successful:
        raise ValueError(result.reason or "节点拒绝修改")
    after = read([name])[0]
    if after["value"] != encode(value) or after["type"] != before["type"]:
        raise RuntimeError("回读不一致，请刷新确认当前值")
    return {"row": after}


if __name__ == "__main__":
    rclpy.init()
    node = rclpy.create_node("planning_parameter_viewer", start_parameter_services=False)
    try:
        print(json.dumps(process(node, json.load(sys.stdin))))
    except Exception as exc:
        print(json.dumps({"error": str(exc) or "参数请求失败"}))
    finally:
        node.destroy_node()
        rclpy.shutdown()

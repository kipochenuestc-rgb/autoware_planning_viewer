"""Local web server. Reads simulation snapshots and forwards parameter requests."""
import json
import os
import subprocess
import threading
import time
import math
import xml.etree.ElementTree as ET
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONTAINER = os.environ.get('PLANNER_CONTAINER', 'autoware-devel')
latest = {'updated_at': 0, 'nodes': [], 'topics': {}, 'samples': {}}
error = '正在连接仿真容器'
map_cache = None
map_mtime = None
param_lock = threading.Lock()
drive_lock = threading.Lock()


def sample_bound(points, count):
    """按累计弧长等比例采样，避免左右边界点数不同造成错位。"""
    distances = [0.0]
    for a, b in zip(points, points[1:]):
        distances.append(distances[-1] + math.dist(a[:2], b[:2]))
    index = 1
    for i in range(count + 1):
        target = distances[-1] * i / count
        while index < len(points) - 1 and distances[index] < target:
            index += 1
        a, b = points[index - 1], points[index]
        span = distances[index] - distances[index - 1]
        ratio = (target - distances[index - 1]) / span if span else 0
        yield [a[j] + ratio * (b[j] - a[j]) for j in (0, 1)]


def road_center(left, right):
    """由左右界中点构造显示中线，沿行驶方向观察时左界应在左侧。"""
    length = max(sum(math.dist(a[:2], b[:2]) for a, b in zip(line, line[1:]))
                 for line in (left, right))
    count = max(1, math.ceil(length / 1.5))
    pairs = list(zip(sample_bound(left, count), sample_bound(right, count)))
    center = [[round((l[i] + r[i]) / 2, 3) for i in (0, 1)] for l, r in pairs]
    cross = sum((b[0] - a[0]) * (l[1] - r[1]) - (b[1] - a[1]) * (l[0] - r[0])
                for a, b, (l, r) in zip(center, center[1:], pairs))
    return center if cross >= 0 else center[::-1]


def load_map():
    global map_cache, map_mtime
    path = Path.home() / 'autoware_data/bpp_pass_run/map/lanelet2_map.osm'
    if CONTAINER == 'autoware-planning-sim-d' or not path.is_file():
        path = ROOT.parent / 'map/lanelet2_map.osm'
    modified = path.stat().st_mtime
    if modified == map_mtime:
        return map_cache
    root = ET.parse(path).getroot()
    # 当前仿真使用 MGRS 54SVE，取 UTM 54N 在该十万米网格中的局部坐标。
    from pyproj import Transformer
    project = Transformer.from_crs(4326, 32654, always_xy=True)
    nodes = {}
    for item in root.findall('node'):
        tags = {t.get('k'): t.get('v') for t in item.findall('tag')}
        if 'local_x' not in tags or 'local_y' not in tags:
            x, y = project.transform(float(item.get('lon')), float(item.get('lat')))
            tags['local_x'], tags['local_y'] = x - 400000, y - 3900000
        nodes[item.get('id')] = [float(tags['local_x']), float(tags['local_y']), float(tags.get('ele', 0))]
    ways = {}
    for item in root.findall('way'):
        tags = {t.get('k'): t.get('v') for t in item.findall('tag')}
        points = [nodes[n.get('ref')] for n in item.findall('nd') if n.get('ref') in nodes]
        if len(points) > 1:
            ways[item.get('id')] = {'id': item.get('id'), 'points': points,
                                   'type': tags.get('type', ''), 'subtype': tags.get('subtype', '')}
    lanes = []
    for item in root.findall('relation'):
        tags = {t.get('k'): t.get('v') for t in item.findall('tag')}
        if tags.get('type') != 'lanelet':
            continue
        refs = {m.get('role'): m.get('ref') for m in item.findall('member') if m.get('type') == 'way'}
        left = ways.get(refs.get('left'), {}).get('points', [])
        right = ways.get(refs.get('right'), {}).get('points', [])
        if not left or not right:
            continue
        if (math.dist(left[0][:2], right[0][:2]) + math.dist(left[-1][:2], right[-1][:2]) >
                math.dist(left[0][:2], right[-1][:2]) + math.dist(left[-1][:2], right[0][:2])):
            right = right[::-1]
        lanes.append({'id': item.get('id'), 'subtype': tags.get('subtype', ''),
                      'center': road_center(left, right) if tags.get('subtype') == 'road' else [],
                      'one_way': tags.get('one_way', 'yes'), 'polygon': left + right[::-1]})
    if not nodes:
        raise ValueError('Map has no local_x/local_y coordinates')
    xs = [p[0] for p in nodes.values()]
    ys = [p[1] for p in nodes.values()]
    map_cache = json.dumps({'frame_id': 'map', 'source': str(path), 'lanes': lanes,
                            'ways': list(ways.values()),
                            'bounds': [min(xs), min(ys), max(xs), max(ys)]}).encode()
    map_mtime = modified
    return map_cache


motion_ready = threading.Condition()
motion_packet = None


def stream_motion():
    """所有浏览器共享一条实时流；容器重启后自动重连。"""
    global motion_packet
    while True:
        script = (ROOT / 'live_map.py').read_text(encoding='utf-8')
        command = ['docker', 'exec', '-i', '-u', 'aw', CONTAINER, 'bash', '-c',
                   'source /opt/autoware/setup.bash; exec python3 -u -c "$1"', 'live', script]
        with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proc:
            for line in proc.stdout:
                if line.startswith(b'{'):
                    with motion_ready:
                        motion_packet = line
                        motion_ready.notify_all()
        time.sleep(3)


def poll():
    global latest, error
    while True:
        try:
            result = subprocess.run(['docker', 'exec', CONTAINER, 'cat',
                                     '/tmp/planner-web-state.json'], capture_output=True, timeout=4)
            if result.returncode:
                raise RuntimeError(result.stderr.decode(errors='replace').strip())
            latest = json.loads(result.stdout)
            error = ''
        except Exception as exc:
            error = str(exc)
        time.sleep(0.75)


class Handler(SimpleHTTPRequestHandler):
    def end_headers(self):
        self.send_header('Cache-Control', 'no-store')
        super().end_headers()

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT), **kwargs)

    def do_POST(self):
        """仅允许本机同源页面操作仿真参数与地图工具。"""
        host = self.headers.get("Host", "")
        if (self.path not in ("/api/parameters", "/api/map-tool") or host not in ("localhost:8765", "127.0.0.1:8765")
                or self.headers.get("Origin") != "http://" + host
                or self.headers.get_content_type() != "application/json"):
            self.send_error(403)
            return
        try:
            size = int(self.headers["Content-Length"])
            if not 0 < size <= 1048576:
                raise ValueError("请求长度无效")
            req = json.loads(self.rfile.read(size))
            is_map = self.path == "/api/map-tool"
            drive = is_map and req.get("action") in ("run", "stop")
            if is_map:
                if req.get("action") != "stop" and (error or time.time() - latest.get("updated_at", 0) > 6):
                    raise ValueError("仿真数据已断开，请等待恢复后操作")
                if not drive and req.get("action") not in ("clear", "delete"):
                    x0, y0, x1, y1 = json.loads(load_map())["bounds"]
                    if not (x0 <= req["x"] <= x1 and y0 <= req["y"] <= y1):
                        raise ValueError("位置超出地图范围")
            elif req["node"] not in {item["id"] for item in latest["nodes"]} or error:
                raise ValueError("规划节点不可用，请刷新")
            with drive_lock if drive else param_lock:
                script = (ROOT / ("map_tools.py" if is_map else "ros_params.py")).read_text(encoding="utf-8")
                proc = subprocess.run(
                    ["docker", "exec", "-i", "-u", "aw", CONTAINER,
                     "bash", "-c", 'source /opt/autoware/setup.bash; exec python3 -c "$1"',
                     "params", script], input=json.dumps(req), capture_output=True,
                    text=True, timeout=18)
                if proc.returncode:
                    raise RuntimeError("ROS 接口不可用，请刷新确认")
                data = json.loads(proc.stdout)
        except subprocess.TimeoutExpired:
            data = {"error": "操作超时，请先核对仿真状态"}
        except Exception as exc:
            data = {"error": str(exc)}
        body = json.dumps(data).encode()
        self.send_response(400 if "error" in data else 200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_motion(self):
        """慢客户端只取最新位置，不排队重放过时的帧。"""
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.end_headers()
        previous = None
        try:
            while True:
                with motion_ready:
                    changed = motion_ready.wait_for(lambda: motion_packet is not previous, timeout=2)
                    previous = motion_packet
                self.wfile.write(b'data: ' + previous + b'\n' if changed else b': waiting\n\n')
        except (BrokenPipeError, ConnectionResetError):
            return

    def do_GET(self):
        if self.path == '/api/motion':
            return self.send_motion()
        if self.path.split('?')[0] == '/api/map':
            try:
                body = load_map()
            except Exception as exc:
                self.send_error(500, str(exc))
                return
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path.split('?')[0] == '/api/state':
            body = json.dumps(dict(latest, connection_error=error), ensure_ascii=False).encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            super().do_GET()

    def log_message(self, *args):
        pass


if __name__ == '__main__':
    threading.Thread(target=stream_motion, daemon=True).start()
    threading.Thread(target=poll, daemon=True).start()
    ThreadingHTTPServer(('127.0.0.1', 8765), Handler).serve_forever()

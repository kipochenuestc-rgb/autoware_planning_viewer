"""Local web server. Copies the read-only container snapshot without ROS dependencies."""
import json
import subprocess
import threading
import time
import math
import xml.etree.ElementTree as ET
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parent
latest = {'updated_at': 0, 'nodes': [], 'topics': {}, 'samples': {}}
error = '正在连接仿真容器'
map_cache = None
map_mtime = None


def load_map():
    global map_cache, map_mtime
    path = ROOT.parent / 'map' / 'lanelet2_map.osm'
    modified = path.stat().st_mtime
    if modified == map_mtime:
        return map_cache
    root = ET.parse(path).getroot()
    nodes = {}
    for item in root.findall('node'):
        tags = {t.get('k'): t.get('v') for t in item.findall('tag')}
        if 'local_x' not in tags or 'local_y' not in tags:
            continue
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
        if math.dist(left[0][:2], right[0][:2]) > math.dist(left[0][:2], right[-1][:2]):
            right = right[::-1]
        lanes.append({'id': item.get('id'), 'subtype': tags.get('subtype', ''),
                      'polygon': left + right[::-1]})
    if not nodes:
        raise ValueError('Map has no local_x/local_y coordinates')
    xs = [p[0] for p in nodes.values()]
    ys = [p[1] for p in nodes.values()]
    map_cache = json.dumps({'frame_id': 'map', 'source': str(path), 'lanes': lanes,
                            'ways': list(ways.values()),
                            'bounds': [min(xs), min(ys), max(xs), max(ys)]}).encode()
    map_mtime = modified
    return map_cache


def poll():
    global latest, error
    while True:
        try:
            result = subprocess.run(['docker', 'exec', 'autoware-planning-sim-d', 'cat',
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

    def do_GET(self):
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
    threading.Thread(target=poll, daemon=True).start()
    ThreadingHTTPServer(('0.0.0.0', 8765), Handler).serve_forever()

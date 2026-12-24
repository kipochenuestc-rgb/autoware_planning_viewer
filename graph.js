/* Layout is computed from the live ROS graph. No illustrative connections are added. */
let graphSignature = '', graphNodes = [], graphEdges = [];
let graphWidth = 1, graphHeight = 1, graphView = {x: 0, y: 0, scale: 1};
let graphDrag = null, graphMoved = false;
let boundaryListSignature = '';
let componentSignature = '';
const containerPalette = ['#2678b8', '#a65ab5', '#dc8431', '#269584', '#cf547c', '#6b70c9', '#8b9638'];
function containerColor(id) {
  const containers = Object.keys(state.components || {}).sort();
  const index = containers.findIndex(key => key === id || state.components[key].includes(id));
  return index < 0 ? '' : containerPalette[index % containerPalette.length];
}
const graphSvg = $('node-graph'), graphLayer = $('graph-transform');
const coreNodes = new Set(['mission_planner', 'behavior_path_planner',
  'behavior_velocity_planner', 'elastic_band_smoother', 'path_optimizer',
  'motion_velocity_planner', 'scenario_selector', 'velocity_smoother', 'planning_validator']);
const egoInputs = new Map([
  ['/localization/kinematic_state', '自车位姿与速度 · 里程计'],
  ['/localization/acceleration', '自车加速度 · 含角加速度'],
  ['/system/operation_mode/state', '自车驾驶模式'],
  ['/vehicle/status/steering_status', '自车转向角'],
  ['/vehicle/status/turn_indicators_status', '自车转向灯状态'],
]);
const sensorInputs = new Map([
  ...egoInputs,
  ['/perception/obstacle_segmentation/pointcloud', '障碍物点云 · PointCloud2'],
  ['/perception/occupancy_grid_map/map', '占据栅格 · OccupancyGrid'],
]);
const coreBoundary = new Set([...sensorInputs.keys(), '/map/vector_map',
  '/perception/object_recognition/objects', '/perception/traffic_light_recognition/traffic_signals',
  '/perception/traffic_light_recognition/traffic_light_groups', '/planning/trajectory']);
const corePairs = new Set([
  'mission_planner>behavior_path_planner', 'mission_planner>route_selector',
  'mission_planner>freespace_planner', 'costmap_generator>freespace_planner', 'costmap_generator>behavior_path_planner',
  'freespace_planner>scenario_selector',
  'behavior_path_planner>behavior_velocity_planner', 'behavior_velocity_planner>elastic_band_smoother',
  'elastic_band_smoother>path_optimizer', 'path_optimizer>motion_velocity_planner',
  'motion_velocity_planner>scenario_selector', 'scenario_selector>velocity_smoother',
  'velocity_smoother>planning_validator',
]);
function coreBoundaryConsumer(topic, name) {
  // 调用方已按实时订阅关系过滤，保留自车状态和感知输入的所有订阅者。
  if (sensorInputs.has(topic)) return true;
  if (topic === '/map/vector_map') return name === 'mission_planner';
  if (topic === '/perception/object_recognition/objects') return ['behavior_path_planner', 'motion_velocity_planner'].includes(name);
  return name === 'behavior_velocity_planner';
}

function applyGraphView() {
  $('graph-actual').textContent = Math.round(graphView.scale * 100) + '%';
  graphLayer.setAttribute('transform', `translate(${graphView.x} ${graphView.y}) scale(${graphView.scale})`);
}
function fitGraph() {
  const width = graphSvg.clientWidth, height = graphSvg.clientHeight;
  graphView.scale = Math.min((width - 60) / graphWidth, (height - 60) / graphHeight, 1.3);
  graphView.x = (width - graphWidth * graphView.scale) / 2;
  graphView.y = (height - graphHeight * graphView.scale) / 2;
  applyGraphView();
}
// 在主链视图按输入类别汇总，保留每个订阅者实际接收的话题。
function bundleInputs(nodes, edges) {
    const sources = new Map();
    const result = new Map();
    for (const edge of edges) {
        if (edge.boundary === 'input') {
            const topic = edge.topics[0];
            const name = egoInputs.has(topic) ? '自车状态' :
                topic.startsWith('/perception/') ? '环境感知' : '';
            if (name) {
                const id = 'bundle:' + name;
                if (!sources.has(id)) sources.set(id, {
                    id, name, kind:'boundary', role:'input', channels:new Set(), peers:[]
                });
                const source = sources.get(id);
                source.channels.add(topic);
                source.peers = [...new Set([...source.peers, ...state.topics[topic].external_publishers])];
                edge.source = id;
            }
        }
        const key = edge.source + '\n' + edge.target;
        if (result.has(key)) result.get(key).topics.push(...edge.topics);
        else result.set(key, edge);
    }
    const keep = new Set([...result.values()].flatMap(e => [e.source, e.target]));
    return [nodes.filter(n => n.kind !== 'boundary' || keep.has(n.id)).concat([...sources.values()]),
        [...result.values()]];
}

// 话题末段重名时逐级加上命名空间，完整名称仍可在连线上查看。
function topicLines(topics) {
    const names = topics.map(name => name.split('/').filter(Boolean));
    const labels = names.map(parts => {
        let depth = parts.at(-1) === 'map' || parts.at(-1) === 'state' || parts.at(-1) === 'trajectory' ? 2 : 1;
        while (depth < parts.length && names.some(other => other !== parts &&
            other.slice(-depth).join('/') === parts.slice(-depth).join('/'))) depth++;
        return parts.slice(-depth).join('/');
    });
    if (labels.length > 5) return [...labels.slice(0, 4), '+ ' + (labels.length - 4) + ' 个话题'];
    return labels;
}

// 保留 Dagre 的避障控制点，用二次贝塞尔曲线平滑转角。
function graphCurve(points) {
    const first = points[0], end = points.at(-1);
    if (points.length === 2) {
        const x = (first.x + end.x) / 2;
        return `M${first.x},${first.y} C${x},${first.y} ${x},${end.y} ${end.x},${end.y}`;
    }
    let path = `M${first.x},${first.y}`;
    for (let i = 1; i < points.length - 1; i++) {
        const a = points[i], b = points[i+1];
        const x = i === points.length - 2 ? b.x : (a.x+b.x)/2;
        const y = i === points.length - 2 ? b.y : (a.y+b.y)/2;
        path += ` Q${a.x},${a.y} ${x},${y}`;
    }
    return path;
}
function isGraphNoise(topic) {
  return isNoise(topic) || topic.includes('/processing_time') || topic.includes('/cooperate_status/') ||
    topic.includes('/auto_mode_status/') || topic.includes('/planning_factors/') ||
    topic.includes('/path_candidate/') || topic.includes('/path_reference/');
}
function refreshGraph() {
  if (!window.dagre || !state.nodes.length) return;
  refreshBoundaryLists();
  refreshComponents();
  const showInfrastructure = $('graph-infra').checked, showDebug = $('graph-debug').checked;
  const full = $('graph-full').checked;
  // 主链只精简连线，保留组件管理器实际返回的所有成员。
  const loaded = new Set(Object.values(state.components || {}).flat());
  const visibleMembers = new Set(loaded);
  // 即使在主链视图，也要显示订阅自车状态的独立规划节点。
  if ($('graph-boundary').checked) {
    for (const topic of egoInputs.keys()) {
      for (const id of state.topics[topic]?.subscribers || []) visibleMembers.add(id);
    }
  }
  let nodes = state.nodes.filter(n => full ? showInfrastructure || n.kind === 'module' : coreNodes.has(n.name) || visibleMembers.has(n.id) || (showInfrastructure && n.kind !== 'module'));
  const names = new Map(nodes.map(n => [n.id, n.name]));
  const ids = new Set(nodes.map(n => n.id)), pairs = new Map();
  for (const [topic, info] of Object.entries(state.topics)) {
    if (!showDebug && isGraphNoise(topic)) continue;
    for (const source of info.publishers) for (const target of info.subscribers) {
      if (!ids.has(source) || !ids.has(target) || source === target) continue;
      if (!full && !corePairs.has(names.get(source) + '>' + names.get(target))) continue;
      const key = source + '\n' + target;
      if (!pairs.has(key)) pairs.set(key, {source, target, topics: []});
      pairs.get(key).topics.push(topic);
    }
  }
  let edges = [...pairs.values()];
  const planningIds = new Set(nodes.map(n => n.id));
  if ($('graph-boundary').checked) {
    for (const [topic, info] of Object.entries(state.topics)) {
      if (isGraphNoise(topic)) continue;
      if (!full && !coreBoundary.has(topic)) continue;
      const incoming = info.external_publishers?.length && info.subscribers.some(id => planningIds.has(id));
      const outgoing = info.external_subscribers?.length && info.publishers.some(id => planningIds.has(id));
      for (const role of ['input', 'output']) {
        if (role === 'input' ? !incoming : !outgoing) continue;
        const id = `boundary-${role}:${topic}`;
        nodes.push({id, name: topic, kind: 'boundary', role,
          peers: role === 'input' ? info.external_publishers : info.external_subscribers});
        const peers = role === 'input' ? info.subscribers : info.publishers;
        for (const peer of peers.filter(p => planningIds.has(p))) {
          if (!full && role === 'input' && !coreBoundaryConsumer(topic, names.get(peer))) continue;
          edges.push({source: role === 'input' ? id : peer,
            target: role === 'input' ? peer : id, topics: [topic], boundary: role});
        }
      }
    }
  }
  if ($('graph-focus').checked) {
    edges = edges.filter(e => e.source === selectedNode || e.target === selectedNode);
    const neighbors = new Set([selectedNode, ...edges.flatMap(e => [e.source, e.target])]);
    nodes = nodes.filter(n => neighbors.has(n.id));
  }
  if (!full) [nodes, edges] = bundleInputs(nodes, edges);
  const nextSignature = JSON.stringify([nodes.map(n => n.id), edges, showInfrastructure, showDebug, state.components]);
  if (nextSignature === graphSignature) { highlightGraph(); return; }
  graphSignature = nextSignature;
  graphNodes = nodes; graphEdges = edges;
  const layout = new dagre.graphlib.Graph({compound: true});
  layout.setGraph({rankdir: 'LR', nodesep: 60, ranksep: full ? 150 : 48, marginx: 24, marginy: 24});
  layout.setDefaultEdgeLabel(() => ({}));
  for (const n of nodes) layout.setNode(n.id, {width: 236, height: n.kind === 'module' ? 98 : 74});
  const visibleIds = new Set(nodes.map(n => n.id));
  const groups = Object.entries(state.components || {}).map(([container, members]) => ({
    container, members: members.filter(id => visibleIds.has(id)), id: 'container-group:' + container,
  })).filter(group => group.members.length);
  for (const group of groups) {
    layout.setNode(group.id, {label: group.container.split('/').pop(), clusterLabelPos: 'top'});
    for (const member of group.members) layout.setParent(member, group.id);
  }
  const junctions = new Map();
  for (const n of nodes.filter(n => n.channels)) {
    if (edges.filter(e => e.source === n.id).length < 2) continue;
    const id = 'fork:' + n.id;
    junctions.set(n.id, id);
    layout.setNode(id, {width: 3, height: 3});
    layout.setEdge(n.id, id, {});
  }
  for (const edge of edges) {
    edge.lines = topicLines(edge.topics);
    const width = Math.min(290, Math.max(74, ...edge.lines.map(line => line.length * 7.4 + 12)));
    layout.setEdge(junctions.get(edge.source) || edge.source, edge.target,
        {width, height: edge.lines.length * 15 + 6, labelpos:'c'});
  }
  dagre.layout(layout);
  graphWidth = layout.graph().width; graphHeight = layout.graph().height;
  const groupBoxes = groups.map(group => {
    const p = layout.node(group.id), color = containerColor(group.container);
    return `<g class="graph-container" data-container="${esc(group.container)}" transform="translate(${p.x - p.width / 2} ${p.y - p.height / 2})"><rect width="${p.width}" height="${p.height}" rx="14" fill="${color}" fill-opacity=".06" stroke="${color}" stroke-width="2" stroke-dasharray="8 4"/><text x="9" y="21" fill="${color}">${esc(group.container.split('/').pop())} · ${group.members.length} 节点</text><title>${esc([group.container, ...group.members].join('\n'))}</title></g>`;
  }).join('');
  // 每组输入只画一条主干，在分支点之后按接收节点分别连线。
  const trunks = [...junctions].map(([source, id]) => {
    const geometry = layout.edge(source, id);
    const p = layout.node(id);
    const d = graphCurve([...geometry.points, p]);
    return `<g data-trunk="${esc(source)}"><path d="${d}" stroke="#3478c5" fill="none" stroke-width="5"/><circle cx="${p.x}" cy="${p.y}" r="5" fill="#3478c5"/></g>`;
  }).join('');
  const paths = edges.map((edge, index) => {
    const geometry = layout.edge(junctions.get(edge.source) || edge.source, edge.target);
    const d = graphCurve(geometry.points);
    const {x,y,width,height} = geometry;
    const lines = edge.lines.map((line,i) =>
      `<text x="${x}" y="${y + (i-(edge.lines.length-1)/2)*15+4}" text-anchor="middle">${esc(line)}</text>`).join('');
    return `<g class="graph-edge" data-edge="${index}"><title>${esc(edge.topics.join('\n'))}</title><path class="edge-visible" d="${d}" marker-end="url(#arrow)"/><path class="edge-hit" d="${d}"/><rect x="${x-width/2}" y="${y-height/2}" width="${width}" height="${height}" rx="4"/>${lines}</g>`;
  }).join('');
  const boxes = nodes.map(n => {
    const p = layout.node(n.id), title = n.kind === 'boundary' ? (n.role === 'input' ? (n.channels ? n.name : sensorInputs.get(n.name) || 'Planning 外部输入') : 'Planning 对外输出') : catalog[n.name]?.[0] || (n.kind === 'container' ? '组件容器' : n.kind === 'transform' ? '坐标变换监听' : n.name);
    const label = n.channels ? n.channels.size + ' 个话题 · ' + edges.filter(e => e.source === n.id).length + ' 个订阅节点' : n.kind === 'boundary' ? short(n.name) : n.name;
    const name = label.length > 32 ? label.slice(0, 29) + '…' : label;
    return `<g class="graph-node ${n.kind} ${n.role || ''}" data-graph-node="${esc(n.id)}" transform="translate(${p.x - 118} ${p.y - p.height / 2})" tabindex="0" role="button" aria-label="${esc(title)}"><rect width="236" height="${p.height}" rx="9"/><text x="16" y="30" class="graph-title">${esc(title)}</text><text x="16" y="52" class="graph-name">${esc(name)}</text>${n.kind === 'module' ? '<text class="module-count" x="16" y="81"></text>' : ''}<title>${esc(n.name)}</title></g>`;
  }).join('');
  graphLayer.innerHTML = groupBoxes + trunks + paths + boxes;
  // 悬停任一自车输入时淡化其他连线，方便追踪分支。
  for (const el of graphLayer.querySelectorAll('[data-graph-node]')) {
    const key = el.dataset.graphNode;
    if (!key.startsWith('bundle:') && !key.startsWith('boundary-input:')) continue;
    const mark = active => graphLayer.querySelectorAll('[data-edge]').forEach(edge => {
      const source = edges[Number(edge.dataset.edge)].source;
      edge.style.opacity = active ? (source === key ? '1' : '0.09') : '';
    });
    el.onpointerenter = () => mark(true);
    el.onpointerleave = () => mark(false);
  }
  $('graph-count').textContent = `${full ? '完整视图' : '主链视图'} · ${groups.length} 个容器 · ${groups.reduce((sum, g) => sum + g.members.length, 0)} 个容器内节点 · ${nodes.filter(n => n.kind === "module" && !loaded.has(n.id)).length} 个独立功能节点 · ${edges.length} 组连接`;
  graphLayer.querySelectorAll('[data-graph-node]').forEach(el => {
    const select = () => {
      if (graphMoved) return;
      const n = nodes.find(n => n.id === el.dataset.graphNode);
      hideGraphPlugins();
      if (modal.open) jump.value = n.id;
      if (n.channels) {
        $('graph-detail').innerHTML = '<strong>' + esc(n.name) + '</strong>' +
          [...n.channels].map(t => '<div>' + esc(t) + ' → ' +
            esc(edges.filter(e => e.source === n.id && e.topics.includes(t))
              .map(e => names.get(e.target)).join('、')) + '</div>').join('');
        return;
      }
      if (n.kind === 'boundary') {
        $('graph-detail').innerHTML = `<strong>${n.role === 'input' ? (n.channels ? n.name : sensorInputs.get(n.name) || 'Planning 外部输入') : 'Planning 对外输出'}</strong> · ${esc(n.name)}<br>${n.role === 'input' ? '外部发布节点' : '外部订阅节点'} · ${esc(n.peers.join(' · '))}`;
        return;
      }
      chooseNode(n.id); highlightGraph();
      inspectGraphPlugins(n);
      $('graph-detail').innerHTML = `<strong>${esc(catalog[n.name]?.[0] || n.name)}</strong> · ${n.inputs.length} 个输入话题 · ${n.outputs.length} 个输出话题 <button id="graph-go-module">查看下方模块详情 ↓</button>`;
      $('graph-go-module').onclick = showModuleFromGraph;
    };
    el.onclick = select;
    el.onkeydown = event => { if (event.key === 'Enter') select(); };
  });
  graphLayer.querySelectorAll('[data-edge]').forEach(el => el.onclick = () => {
    if (graphMoved) return;
    hideGraphPlugins();
    const edge = edges[Number(el.dataset.edge)];
    const source = nodes.find(n => n.id === edge.source), target = nodes.find(n => n.id === edge.target);
    $('graph-detail').innerHTML = `<strong>${esc(source.name)} → ${esc(target.name)}</strong><div class="graph-topic-buttons">${edge.topics.map((topic, i) => `<button data-edge-topic="${i}">${esc(topic)}</button>`).join('')}</div>`;
    $('graph-detail').querySelectorAll('[data-edge-topic]').forEach(button => button.onclick = () => {
      const input = edge.boundary === 'input';
      chooseNode(input ? edge.target : edge.source); selectedTopic = edge.topics[Number(button.dataset.edgeTopic)]; direction = input ? 'inputs' : 'outputs'; render(); highlightGraph();
      showModuleFromGraph();
    });
  });
  if ($('graph-modal').open) populateGraphJump();
  else fitGraph();
  highlightGraph();
}
function refreshComponents() {
  const components = state.components || {};
  const signature = JSON.stringify(components);
  if (signature === componentSignature) return;
  componentSignature = signature;
  $('component-count').textContent = `(${Object.keys(components).length} 个)`;
  $('component-list').innerHTML = Object.entries(components).map(([container, members]) =>
    `<section class="component-card" style="--container-color:${containerColor(container)}"><strong>${esc(container.split('/').pop())}</strong><div>${members.map(id => {
      const node = state.nodes.find(n => n.id === id);
      return `<button data-component-node="${esc(id)}" title="${esc(id)}">${esc(catalog[node?.name]?.[0] || '组件节点')}<code>${esc(id.split('/').pop())}</code></button>`;
    }).join('')}</div></section>`).join('') || '<div class="muted">正在查询组件装载关系…</div>';
  document.querySelectorAll('[data-component-node]').forEach(button => button.onclick = () => {
    if (state.nodes.some(n => n.id === button.dataset.componentNode)) chooseNode(button.dataset.componentNode);
  });
}
function refreshBoundaryLists() {
  const lists = {input: [], output: []};
  for (const [topic, info] of Object.entries(state.topics)) {
    if (isGraphNoise(topic)) continue;
    if (!$('graph-full').checked && !coreBoundary.has(topic)) continue;
    if (info.external_publishers?.length && info.subscribers.length) lists.input.push(topic);
    if (info.external_subscribers?.length && info.publishers.length) lists.output.push(topic);
  }
  const signature = JSON.stringify(lists);
  if (signature === boundaryListSignature) return;
  boundaryListSignature = signature;
  for (const role of ['input', 'output']) {
    $(`boundary-${role}-count`).textContent = `(${lists[role].length} 个话题)`;
    $(`boundary-${role}-list`).innerHTML = lists[role].map((topic, i) =>
      `<button data-boundary-role="${role}" data-boundary-index="${i}">${sensorInputs.has(topic) ? esc(sensorInputs.get(topic)) + ' · ' : ''}${esc(topic)}</button>`
    ).join('') || '<span class="muted">正在发现外部接口…</span>';
  }
  document.querySelectorAll('[data-boundary-role]').forEach(button => button.onclick = () => {
    const role = button.dataset.boundaryRole;
    const topic = lists[role][Number(button.dataset.boundaryIndex)], info = state.topics[topic];
    const internal = (role === 'input' ? info.subscribers : info.publishers).find(id => state.nodes.some(n => n.id === id));
    if (internal) {
      chooseNode(internal); selectedTopic = topic; direction = role === 'input' ? 'inputs' : 'outputs'; render();
    }
    $('graph-boundary').checked = true;
    $('graph-focus').checked = !sensorInputs.has(topic);
    refreshGraph();
    $('graph-detail').innerHTML = `<strong>${role === 'input' ? '外部输入 → Planning' : 'Planning → 外部输出'}</strong> · ${esc(topic)}<br>${esc((role === 'input' ? info.external_publishers : info.external_subscribers).join(' · '))}`;
  });
}
function highlightGraph() {
  refreshModuleInventory();
  updateModuleCounts();
  renderGraphPlugins();
  graphLayer.querySelectorAll('[data-graph-node]').forEach(el => {
    el.classList.toggle('selected', el.dataset.graphNode === selectedNode);
    const color = containerColor(el.dataset.graphNode);
    el.querySelector('rect').style.stroke = color;
    if (color) el.querySelector('rect').style.strokeWidth = '3';
  });
  graphLayer.querySelectorAll('[data-edge]').forEach(el => {
    const e = graphEdges[Number(el.dataset.edge)];
    const incoming = e.target === selectedNode, outgoing = e.source === selectedNode;
    el.classList.toggle('incoming', incoming);
    el.classList.toggle('outgoing', outgoing);
    el.classList.toggle('boundary-input', e.boundary === 'input');
    el.classList.toggle('boundary-output', e.boundary === 'output');
    const marker = e.boundary === 'input' ? 'arrow-external-input' : e.boundary === 'output' ? 'arrow-output' : incoming ? 'arrow-input' : outgoing ? 'arrow-output' : 'arrow';
    el.querySelector('.edge-visible').setAttribute('marker-end', `url(#${marker})`);
  });
}
graphSvg.addEventListener('wheel', event => {
  event.preventDefault(); const rect = graphSvg.getBoundingClientRect();
  const x = event.clientX - rect.left, y = event.clientY - rect.top;
  const scale = Math.min(3, Math.max(.08, graphView.scale * Math.exp(-event.deltaY * .0015)));
  graphView.x = x - (x - graphView.x) * scale / graphView.scale;
  graphView.y = y - (y - graphView.y) * scale / graphView.scale;
  graphView.scale = scale; applyGraphView();
}, {passive: false});
graphSvg.addEventListener('pointerdown', event => {
  if(event.button !== 0)return;
  graphDrag = {x: event.clientX, y: event.clientY, originX: graphView.x, originY: graphView.y}; graphMoved = false;
});
window.addEventListener('pointermove', event => {
  if (!graphDrag) return;
  const dx = event.clientX - graphDrag.x, dy = event.clientY - graphDrag.y;
  if (Math.hypot(dx, dy) > 4) graphMoved = true;
  if (graphMoved) { graphView.x = graphDrag.originX + dx; graphView.y = graphDrag.originY + dy; applyGraphView(); }
});
window.addEventListener('pointerup', () => {graphDrag = null;});
$('graph-fit').onclick = fitGraph;
$('graph-infra').onchange = refreshGraph;
$('graph-debug').onchange = refreshGraph;
$('graph-boundary').onchange = refreshGraph;
$('graph-full').onchange = refreshGraph;
$('graph-focus').onchange = refreshGraph;
const modal = $('graph-modal');
const jump = $('graph-jump');
const stage = $('graph-stage');
const graphDetail = $('graph-detail');

// 弹窗复用原图，保留选中状态和节点、话题的点击逻辑。
function openGraph() {
    if (modal.open) return;
    modal.append(stage, graphDetail);
    modal.showModal();
    populateGraphJump();
}

// 使用布局坐标定位，避免把整条规划链压缩到窗口宽度。
function centerGraphNode(id) {
    const item = [...graphLayer.querySelectorAll('[data-graph-node]')]
        .find(el => el.dataset.graphNode === id);
    if (!item) return fitGraph();
    const rect = item.querySelector('rect').getBoundingClientRect();
    const viewport = graphSvg.getBoundingClientRect();
    const x = (rect.left + rect.width / 2 - viewport.left - graphView.x) / graphView.scale;
    const y = (rect.top + rect.height / 2 - viewport.top - graphView.y) / graphView.scale;
    const scale = Math.max(.2, Math.min(1.2, (viewport.width - 28) / 236));
    graphView = {scale, x: viewport.width / 2 - x * scale, y: viewport.height / 2 - y * scale};
    applyGraphView();
}

// 选择器同时包含内部节点和外部输入输出。
function populateGraphJump() {
    jump.replaceChildren();
    for (const n of graphNodes) {
        const label = n.kind === 'boundary' ? sensorInputs.get(n.name) || short(n.name)
            : [catalog[n.name]?.[0], n.name].filter(Boolean).join(' · ');
        jump.add(new Option(label, n.id));
    }
    if (graphNodes.some(n => n.id === selectedNode)) jump.value = selectedNode;
    centerGraphNode(jump.value);
}

// 以视口中心为锚点缩放。
function zoomGraph(scale) {
    const ratio = Math.min(3, Math.max(.05, scale)) / graphView.scale;
    graphView.x = graphSvg.clientWidth / 2 * (1 - ratio) + graphView.x * ratio;
    graphView.y = graphSvg.clientHeight / 2 * (1 - ratio) + graphView.y * ratio;
    graphView.scale *= ratio;
    applyGraphView();
}

// 先退出模态窗口再滚动到页面下方的节点详情。
function showModuleFromGraph() {
    if (modal.open) modal.close();
    requestAnimationFrame(() => $('module-workspace').scrollIntoView({behavior: 'smooth'}));
}

jump.onchange = () => { hideGraphPlugins(); centerGraphNode(jump.value); };
$('graph-expand').onclick = openGraph;
$('graph-open-inline').onclick = openGraph;
stage.ondblclick = openGraph;
$('graph-minus').onclick = () => zoomGraph(graphView.scale / 1.25);
$('graph-plus').onclick = () => zoomGraph(graphView.scale * 1.25);
$('graph-actual').onclick = () => zoomGraph(1);
$('graph-overview').onclick = fitGraph;
$('graph-close').onclick = () => modal.close();
modal.onclose = () => {
    $('graph-panel').append(stage, graphDetail);
    fitGraph();
};
window.addEventListener('resize', () => modal.open ? centerGraphNode(jump.value) : fitGraph());
setInterval(refreshGraph, 1200);

// 节点卡片按需查询启动插件，实时状态沿用地图决策面板的数据。
const graphPluginCard = document.createElement('section');
graphPluginCard.id = 'graph-plugin-card';
graphPluginCard.hidden = true;
stage.append(graphPluginCard);
let graphInspection = null;

function hideGraphPlugins() {
    graphInspection = null;
    graphPluginCard.hidden = true;
}

// 同时支持带命名空间的 C++ 插件名和调试话题里的短名称。
function pluginShortName(className) {
    return className.split(/::|\//).pop().replace(/(?:ModuleManager|ModulePlugin|Module|Plugin)$/, '')
        .replace(/([a-z0-9])([A-Z])/g, '$1_$2').toLowerCase();
}

let inventory = {}, inventoryKey = '', inventoryBusy = false, inventoryNext = 0;

// 一次批量读取启动列表，更新徽标时不重新布局或重置缩放。
async function refreshModuleInventory() {
    const targets = state.nodes.filter(n => n.kind === 'module' && n.parameter_service).map(n => n.id).sort();
    const key = targets.join('|');
    if (state.connection_error || !targets.length) {
        inventoryKey = '';
        inventory = {};
        return;
    }
    if (inventoryBusy || (key === inventoryKey && Date.now() < inventoryNext)) return;
    inventoryBusy = true;
    inventoryKey = key;
    try {
        const response = await fetch('/api/parameters', {
            method:'POST', headers:{'Content-Type':'application/json'},
            body:JSON.stringify({node:targets[0], targets, action:'modules'})
        });
        if (!response.ok) throw Error('模块读取失败');
        const data = await response.json();
        inventory = data.modules || {};
    } catch {
        inventory = {};
    } finally {
        inventoryBusy = false;
        inventoryNext = Date.now() + (targets.every(id => id in inventory) ? 60000 : 10000);
        updateModuleCounts();
        renderGraphPlugins();
    }
}

// 运行时证据与启动配置分开统计，避免把未执行误判为未加载。
function moduleSummary(node) {
    const config = inventory[node.id];
    const kind = pluginPanels.find(p => p[2] === node.name)?.[0];
    const observed = kind === 'BPP' ? pathPlugins(node) : kind ? speedPlugins(node, kind) : [];
    const count = observed.length || config?.length;
    const label = count ? count + ' 个模块' + (observed.length ? ' · 已观测' : ' · 启动配置') :
        count === 0 ? '0 个模块 · 启动配置' : config === null ? '未公开模块列表' :
        inventoryBusy ? '读取模块中…' : '模块数未知';
    return {config, observed, label, tone:count ? 'has-plugins' : count === 0 ? 'empty-plugins' : 'plain-node'};
}

// 保留容器边框色，通过底色和文字区分节点。
function updateModuleCounts() {
    for (const el of graphLayer.querySelectorAll('.graph-node.module')) {
        const node = state.nodes.find(n => n.id === el.dataset.graphNode);
        if (!node) continue;
        const {label, tone} = moduleSummary(node);
        const badge = el.querySelector('.module-count');
        if (badge.textContent === label) continue;
        badge.textContent = label;
        el.classList.remove('has-plugins', 'empty-plugins', 'plain-node');
        el.classList.add(tone);
        el.setAttribute('aria-label', (catalog[node.name]?.[0] || node.name) + ' · ' + label);
        el.querySelector('title').textContent = node.name + ' · ' + label + ' · 点击查看详情';
    }
}

// 展示所选节点的模块及输入输出概况。
function inspectGraphPlugins(node) {
    if (node.kind !== 'module') return hideGraphPlugins();
    graphInspection = {id:node.id};
    graphPluginCard.hidden = false;
    graphPluginCard.innerHTML = '<div class="gp-heading"><strong>' +
        esc(catalog[node.name]?.[0] || node.name) + '</strong><button aria-label="关闭模块列表">×</button></div>' +
        '<code>' + esc(node.name) + '</code><div class="gp-content" aria-live="polite"></div>';
    graphPluginCard.querySelector('button').onclick = hideGraphPlugins;
    renderGraphPlugins();
}

// 区分运行时可观测模块、启动配置和没有公开插件列表的节点。
function renderGraphPlugins() {
    const view = graphInspection;
    if (!view) return;
    const node = state.nodes.find(n => n.id === view.id);
    if (!node || selectedNode !== view.id) return hideGraphPlugins();
    const {config, observed, label} = moduleSummary(node);
    const checkerNames = {
        latency_checker:'延迟检查', trajectory_checker:'轨迹检查',
        intersection_collision_checker:'路口碰撞检查', rear_collision_checker:'后方碰撞检查'
    };
    const rows = observed.length ? observed : (config || []).map(cls => ({
        name:pluginShortName(cls), label:'未确认运行状态', tone:'', cls
    }));
    const details = config && observed.length ?
        '<div>启动配置 · ' + config.length + ' 个模块 · ' + esc(config.map(pluginShortName).join('、')) + '</div>' : '';
    const html = '<b>' + esc(label) + '</b>' +
        '<p>' + esc(catalog[node.name]?.[2] || '') + '</p>' +
        '<div>输入 ' + node.inputs.length + ' · 输出 ' + node.outputs.length + ' 个话题</div>' + details + rows.map(row =>
        '<div class="gp-row ' + row.tone + '" title="' + esc(row.cls || row.name) + '"><span>' +
        esc(pluginLabels[row.name] || checkerNames[row.name] || row.name) +
        '<code>' + esc(row.name) + '</code></span><small>' + esc(row.label) + '</small></div>'
    ).join('');
    if (view.html !== html) {
        graphPluginCard.querySelector('.gp-content').innerHTML = html;
        view.html = html;
    }
}

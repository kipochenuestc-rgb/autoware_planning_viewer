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
const sensorInputs = new Map([
  ['/perception/obstacle_segmentation/pointcloud', '障碍物点云 · PointCloud2'],
  ['/perception/occupancy_grid_map/map', '占据栅格 · OccupancyGrid'],
]);
const coreBoundary = new Set([...sensorInputs.keys(), '/map/vector_map', '/localization/kinematic_state',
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
  // 调用方已按实时订阅关系过滤，保留两路感知输入的所有订阅者。
  if (sensorInputs.has(topic)) return true;
  if (topic === '/map/vector_map') return name === 'mission_planner';
  if (topic === '/localization/kinematic_state') return name === 'behavior_path_planner';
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
function graphTopicLabel(topics) {
  const name = topics.find(t => isGeometry(t)) || topics[0];
  if (sensorInputs.has(name)) return sensorInputs.get(name).split(' · ')[0];
  if (name.endsWith('/costmap_generator/occupancy_grid')) return '泊车栅格 · 内部';
  return short(name) + (topics.length > 1 ? ` +${topics.length - 1}` : '');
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
  let nodes = state.nodes.filter(n => full ? showInfrastructure || n.kind === 'module' : coreNodes.has(n.name) || loaded.has(n.id) || (showInfrastructure && n.kind !== 'module'));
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
  const nextSignature = JSON.stringify([nodes.map(n => n.id), edges, showInfrastructure, showDebug, state.components]);
  if (nextSignature === graphSignature) { highlightGraph(); return; }
  graphSignature = nextSignature;
  graphNodes = nodes; graphEdges = edges;
  const layout = new dagre.graphlib.Graph({compound: true});
  layout.setGraph({rankdir: 'LR', nodesep: 60, ranksep: full ? 150 : 48, marginx: 24, marginy: 24});
  layout.setDefaultEdgeLabel(() => ({}));
  for (const n of nodes) layout.setNode(n.id, {width: 236, height: 74});
  const visibleIds = new Set(nodes.map(n => n.id));
  const groups = Object.entries(state.components || {}).map(([container, members]) => ({
    container, members: members.filter(id => visibleIds.has(id)), id: 'container-group:' + container,
  })).filter(group => group.members.length);
  for (const group of groups) {
    layout.setNode(group.id, {label: group.container.split('/').pop(), clusterLabelPos: 'top'});
    for (const member of group.members) layout.setParent(member, group.id);
  }
  for (const edge of edges) layout.setEdge(edge.source, edge.target, {width: 130, height: 20});
  dagre.layout(layout);
  graphWidth = layout.graph().width; graphHeight = layout.graph().height;
  const groupBoxes = groups.map(group => {
    const p = layout.node(group.id), color = containerColor(group.container);
    return `<g class="graph-container" data-container="${esc(group.container)}" transform="translate(${p.x - p.width / 2} ${p.y - p.height / 2})"><rect width="${p.width}" height="${p.height}" rx="14" fill="${color}" fill-opacity=".06" stroke="${color}" stroke-width="2" stroke-dasharray="8 4"/><text x="9" y="21" fill="${color}">${esc(group.container.split('/').pop())} · ${group.members.length} 节点</text><title>${esc([group.container, ...group.members].join('\n'))}</title></g>`;
  }).join('');
  const paths = edges.map((edge, index) => {
    const geometry = layout.edge(edge.source, edge.target);
    const d = geometry.points.map((p, i) => `${i ? 'L' : 'M'} ${p.x} ${p.y}`).join(' ');
    return `<g class="graph-edge" data-edge="${index}"><path class="edge-visible" d="${d}" marker-end="url(#arrow)"/><path class="edge-hit" d="${d}"/><rect x="${geometry.x - 88}" y="${geometry.y - 11}" width="176" height="22" rx="4"/><text x="${geometry.x}" y="${geometry.y + 4}" text-anchor="middle">${esc(graphTopicLabel(edge.topics))}</text><title>${esc(edge.topics.join('\n'))}</title></g>`;
  }).join('');
  const boxes = nodes.map(n => {
    const p = layout.node(n.id), title = n.kind === 'boundary' ? (n.role === 'input' ? (sensorInputs.get(n.name) || 'Planning 外部输入') : 'Planning 对外输出') : catalog[n.name]?.[0] || (n.kind === 'container' ? '组件容器' : n.kind === 'transform' ? '坐标变换监听' : n.name);
    const label = n.kind === 'boundary' ? short(n.name) : n.name;
    const name = label.length > 32 ? label.slice(0, 29) + '…' : label;
    return `<g class="graph-node ${n.kind} ${n.role || ''}" data-graph-node="${esc(n.id)}" transform="translate(${p.x - 118} ${p.y - 37})" tabindex="0" role="button" aria-label="${esc(title)}"><rect width="236" height="74" rx="9"/><text x="16" y="30" class="graph-title">${esc(title)}</text><text x="16" y="52" class="graph-name">${esc(name)}</text><title>${esc(n.name)}</title></g>`;
  }).join('');
  graphLayer.innerHTML = groupBoxes + paths + boxes;
  $('graph-count').textContent = `${full ? '完整视图' : '主链视图'} · ${groups.length} 个容器 · ${groups.reduce((sum, g) => sum + g.members.length, 0)} 个容器内节点 · ${nodes.filter(n => n.kind === "module" && !loaded.has(n.id)).length} 个独立功能节点 · ${edges.length} 组连接`;
  graphLayer.querySelectorAll('[data-graph-node]').forEach(el => {
    const select = () => {
      if (graphMoved) return;
      const n = nodes.find(n => n.id === el.dataset.graphNode);
      if (modal.open) jump.value = n.id;
      if (n.kind === 'boundary') {
        $('graph-detail').innerHTML = `<strong>${n.role === 'input' ? (sensorInputs.get(n.name) || 'Planning 外部输入') : 'Planning 对外输出'}</strong> · ${esc(n.name)}<br>${n.role === 'input' ? '外部发布节点' : '外部订阅节点'} · ${esc(n.peers.join(' · '))}`;
        return;
      }
      chooseNode(n.id); highlightGraph();
      $('graph-detail').innerHTML = `<strong>${esc(catalog[n.name]?.[0] || n.name)}</strong> · ${n.inputs.length} 个输入话题 · ${n.outputs.length} 个输出话题 <button id="graph-go-module">查看下方模块详情 ↓</button>`;
      $('graph-go-module').onclick = showModuleFromGraph;
    };
    el.onclick = select;
    el.onkeydown = event => { if (event.key === 'Enter') select(); };
  });
  graphLayer.querySelectorAll('[data-edge]').forEach(el => el.onclick = () => {
    if (graphMoved) return;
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

jump.onchange = () => centerGraphNode(jump.value);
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

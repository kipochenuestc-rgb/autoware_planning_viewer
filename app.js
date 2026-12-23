const catalog = {
  mission_planner: ['路线规划', '先选要经过的车道', '根据目标点与道路地图输出 LaneletRoute。它给出车道段序列和目标位姿，局部规划继续在这些车道上生成可行路径。', '车道连接关系适合做全局路线搜索；局部轨迹需要更高频地响应周围障碍物。'],
  route_selector: ['路线选择', '确定当前使用的路线', '接收任务路线与最小风险操作路线，向下游提供当前路线及状态。', '多个路线来源需要统一的输出接口。'],
  behavior_path_planner: ['行为路径规划', '决定车从哪里走', '读取路线、本车状态和预测障碍物，输出带车道 ID 的几何路径、道路边界与初始速度。变道、静态绕障、起步和靠边停车等子模块在这个节点内部协作。', '横向路径决策需要处理车道、边界和行为状态，路径上的交通规则随后由速度规划处理。'],
  behavior_velocity_planner: ['行为速度规划', '在哪减速、在哪停车', '接收带车道 ID 的路径，结合红绿灯、人行横道、路口等条件修改路径点速度，输出 Path。', '同一条几何路径在红灯和绿灯时的速度要求不同。交通规则可以保留路径形状并独立设置速度约束。'],
  elastic_band_smoother: ['路径平滑', '消除局部几何折角', '接收行为规划路径，用弹性带方法平滑几何形状，输出平滑后的 Path。', '行为决策产生的偏移和拼接可能导致曲率变化，需要进一步平滑。'],
  path_optimizer: ['路径优化', '让车辆可以跟踪', '接收平滑路径，结合车辆运动学和道路边界优化，输出 Trajectory。', '几何平滑之后仍需要考虑车辆转向能力、边界约束和跟踪性能。'],
  motion_velocity_planner: ['运动速度规划', '根据障碍物调整速度', '接收优化轨迹和障碍物预测，计算跟车、减速与停车速度。各子模块同时发布 PlanningFactor，说明采取的动作和控制位置。', '动态碰撞风险依赖最终路径与时间关系，在几何路径明确后评估更准确。'],
  scenario_selector: ['场景选择', '选择行驶或泊车轨迹', '根据当前场景与位置选择 lane driving 或 parking 的轨迹，提供统一输出。', '车道行驶与自由空间泊车使用不同规划方法，控制器需要一个统一入口。'],
  velocity_smoother: ['速度平滑', '限制加速度与加加速度', '在速度约束基础上生成连续速度曲线，约束加速度与 jerk，向轨迹校验器输出 Trajectory。', '突然从行驶速度变成零会造成激烈制动。速度曲线需要在停车要求与舒适性之间满足约束。'],
  planning_validator: ['轨迹校验', '检查最终结果', '检查规划轨迹的有效性和配置启用的风险项，发布校验状态和最终 /planning/trajectory。', '多阶段规划得到的最终结果需要独立检查，控制器才能消费稳定的轨迹接口。'],
  costmap_generator: ['泊车代价地图', '把空间转成网格', '为泊车生成占据栅格或代价地图，表示可通行区域和障碍物。', '停车区域的自由空间规划需要栅格环境。'],
  freespace_planner: ['自由空间泊车', '搜索泊车轨迹', '接收代价地图与目标位姿，生成自由空间泊车轨迹。车道行驶场景下可能没有轨迹消息。', '泊车包含倒车和非车道内运动，需要相应的搜索与运动模型。'],
  external_velocity_limit_selector: ['外部限速选择', '合并限速请求', '收集各来源限速请求，输出当前生效的 VelocityLimit。', '多个模块提出限速时，需要统一协调。'],
  planning_evaluator: ['规划评估', '观察规划质量', '根据轨迹、本车和环境数据发布规划评估指标。', '这些指标帮助分析舒适性与规划表现。'],
  remaining_distance_time_calculator: ['剩余路程与时间', '提供任务进度', '沿当前路线计算剩余距离与估计时间。', '任务进度供显示和上层系统使用。'],
  manual_lane_change_handler: ['手动变道请求', '接收操作请求', '通过服务处理手动变道请求。这个节点可能没有常规输出话题，展开下方服务列表可查看接口。', '请求处理与变道路径生成分别实现。'],
  goal_pose_visualizer: ['目标显示', '显示路线终点', '发布目标位姿供可视化使用。', '将目标位姿提供给界面观察。'],
  autoware_hazard_lights_selector: ['危险警示灯选择', '输出警示灯指令', '根据规划状态生成危险警示灯命令。', '车辆信号需要随着规划行为变化。'],
};
const order = ['mission_planner','behavior_path_planner','behavior_velocity_planner','elastic_band_smoother','path_optimizer','motion_velocity_planner','scenario_selector','velocity_smoother','planning_validator'];
const $ = id => document.getElementById(id);
const esc = value => String(value ?? '').replace(/[&<>"']/g, ch=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[ch]));
let state = {nodes:[],topics:{},samples:{}}, selectedNode = '', selectedTopic = '', direction = 'outputs', signature = '';
let displayedInput, displayedOutput;
const short = topic => topic.split('/').filter(Boolean).slice(-2).join('/');
const isNoise = topic => topic.includes('/debug/') || topic.includes('marker') || topic.includes('virtual_wall') || topic.startsWith('/tf') || ['/rosout','/parameter_events','/diagnostics'].includes(topic);
const isGeometry = topic => ['Path','Trajectory','PathWithLaneId'].includes(state.topics[topic]?.type.split('/').pop());
function topicRank(topic) {
 if(isNoise(topic))return 100;
 if(topic.startsWith('/planning/path_candidate/'))return 20;
 if(topic.startsWith('/planning/path_reference/'))return 25;
 if(isGeometry(topic))return 0;
 return 10;
}
function ranked(topics) {return [...topics].sort((a,b)=>topicRank(a)-topicRank(b)||a.localeCompare(b));}
function nodeInfo(){return state.nodes.find(x=>x.id===selectedNode);}
function chooseNode(id){selectedNode=id; const node=nodeInfo(); selectedTopic=ranked(node.outputs).find(t=>isGeometry(t))||ranked(node.outputs).find(t=>!isNoise(t))||node.inputs[0]||'';direction=node.outputs.includes(selectedTopic)?'outputs':'inputs';renderModule();render();}
function renderNavigation(){
 const nodes=state.nodes.filter(n=>n.kind==='module');
 const button=n=>`<button data-node="${esc(n.id)}" class="${n.id===selectedNode?'active':''}"><span>${esc(catalog[n.name]?.[0]||n.name)}</span><small>${esc(n.name)}</small></button>`;
 $('pipeline').innerHTML=order.map(name=>nodes.find(n=>n.name===name)).filter(Boolean).map(button).join('');
 $('other-nodes').innerHTML=nodes.filter(n=>!order.includes(n.name)).map(button).join('');
 $('infra-nodes').innerHTML=state.nodes.filter(n=>n.kind!=='module').map(button).join('');
 document.querySelectorAll('[data-node]').forEach(b=>b.onclick=()=>chooseNode(b.dataset.node));
 $('node-count').textContent=`${nodes.length} 个功能节点`;
}
function renderModule(){
 const n=nodeInfo(); if(!n)return;
 const c=catalog[n.name]||[n.name,n.kind==='container'?'组件容器':'坐标变换监听','该节点是规划栈的运行基础设施，接口从 ROS 图中读取。','容器负责承载组件，坐标变换监听负责获取参考坐标关系。'];
 $('module-heading').innerHTML=`<div class="eyebrow">${esc(c[1])}</div><h2>${esc(c[0])}</h2><div class="mono">${esc(n.id)}</div><div class="explanation">${esc(c[2])}<br><strong>为什么需要这一层</strong> · ${esc(c[3])}</div>`;
 $('services').innerHTML=n.services.map(x=>`${esc(x.name)}<br><span class="muted">${esc(x.types.join(', '))}</span>`).join('<br>')||'没有应用服务';
 renderNavigation();
}
function renderTopics(){
 const n=nodeInfo(); if(!n)return;
 const build=(items,dir)=>ranked(items).map(topic=>{
   const sample=state.samples[topic],age=sample?Date.now()/1000-sample.received_at:Infinity;
   const label=sample?(age>3?`距今 ${Math.round(age)}s`:`${sample.hz} Hz`):'未采样';
   return `<button class="topic ${selectedTopic===topic&&direction===dir?'selected':''}" data-topic="${esc(topic)}" data-direction="${dir}"><div class="topic-top"><strong>${esc(short(topic))}</strong><em>${label}</em></div><small>${esc(state.topics[topic]?.type||'')}</small></button>`;
 }).join('')||'<div class="empty">没有该方向的话题</div>';
 // Preserve the list scroll position while updating live status.
 for(const dir of ['inputs','outputs']){const y=$(dir).scrollTop;$(dir).innerHTML=build(n[dir],dir);$(dir).scrollTop=y;}
 document.querySelectorAll('[data-topic]').forEach(b=>b.onclick=()=>{selectedTopic=b.dataset.topic;direction=b.dataset.direction;render();});
}
function metric(value,label){return `<div class="metric"><b>${esc(value)}</b><span>${esc(label)}</span></div>`;}
function render(){
 renderTopics();
 const sample=state.samples[selectedTopic], info=state.topics[selectedTopic];
 $('direction').textContent=direction==='inputs'?'输入消息':'输出消息';
 $('topic-title').textContent=selectedTopic?short(selectedTopic):'该节点没有可选话题';
 $('topic-path').textContent=selectedTopic;
 let metrics='';
 if(sample){const age=Math.max(0,Date.now()/1000-sample.received_at); metrics+=metric(sample.hz,'接收频率 Hz')+metric(age<2?'实时':`${age.toFixed(0)} 秒前`,'最近消息');
 if(sample.summary){const s=sample.summary;metrics+=metric(s.point_count,'路径点')+metric(s.length_m,'长度 m')+metric(s.max_velocity_mps,'最大目标速度 m/s');}}
 else metrics=metric('—',info?'未收到或未采样':'等待节点数据');
 $('topic-metrics').innerHTML=metrics;
 $('raw-data').textContent=sample?JSON.stringify(sample.raw,null,2):'此话题尚无采样。大型点云、标记与部分调试话题仅显示接口。事件话题与未激活场景可能暂时没有消息。';
 let note='';const raw=sample?.raw;
 if(raw?.factors){const f=Array.isArray(raw.factors)?raw.factors:raw.factors.first_items||[];note=f.length?f.map(x=>`<div class="factor"><strong>${esc(x.module)}</strong> · ${esc(({3:'停车 STOP',2:'减速 SLOW_DOWN',4:'左移 SHIFT_LEFT',5:'右移 SHIFT_RIGHT'})[x.behavior]||x.behavior)}<br>${esc(x.detail||'该消息没有附加原因文本')}<br>控制点 ${esc(JSON.stringify(x.control_points))}</div>`).join(''):'当前 PlanningFactor 数组为空，该模块此刻没有发布动作。';}
 if(raw?.segments){note=`当前路线包含 ${Array.isArray(raw.segments)?raw.segments.length:raw.segments.array_length} 个车道段。路线给出经过哪些车道，路径点与速度由后续模块生成。`;}
 if(raw?.current_scenario)note=`当前场景 ${esc(raw.current_scenario)}。`;
 if(raw?.info?.width)note=`栅格尺寸 ${raw.info.width} × ${raw.info.height}，分辨率 ${raw.info.resolution} m。`;
 if(raw?.max_velocity!==undefined)note=`生效速度上限 ${esc(raw.max_velocity)} m/s，来源 ${esc(raw.sender||'消息未提供')}。`;
 const n=nodeInfo();
 if(n && !sample)note+=' 可以从上方话题列表选择主路径或轨迹，查看其实际字段。';
 $('message-summary').innerHTML=note;
 const inputTopic=n?ranked(n.inputs).find(t=>isGeometry(t)&&state.samples[t]?.points?.length):null;
 const outputTopic=n?ranked(n.outputs).find(t=>isGeometry(t)&&state.samples[t]?.points?.length):null;
 displayedInput=state.samples[inputTopic]; displayedOutput=state.samples[outputTopic];
 if(sample?.points){if(direction==='inputs')displayedInput=sample;else displayedOutput=sample;}
 draw();
 $('chart-note').textContent=sample?.points?'横轴为从该路径首点累计的距离（m）。蓝色为模块输入，绿色为模块输出。':'本话题没有路径点，图中显示该节点可用的主要输入和输出。';
}
function canvas(id){const el=$(id),dpr=window.devicePixelRatio||1;el.width=Math.max(100,el.clientWidth*dpr);el.height=el.clientHeight*dpr;const c=el.getContext('2d');c.scale(dpr,dpr);return [c,el.clientWidth,el.clientHeight];}
function grid(c,w,h){c.clearRect(0,0,w,h);c.strokeStyle='#e8ede8';c.lineWidth=1;for(let i=1;i<5;i++){c.beginPath();c.moveTo(0,h*i/5);c.lineTo(w,h*i/5);c.stroke();}c.font='10px Inter, sans-serif';c.fillStyle='#83938b';}
function line(c,points,transform,color){if(!points?.length)return;c.beginPath();points.forEach((p,i)=>{const [x,y]=transform(p);i?c.lineTo(x,y):c.moveTo(x,y)});c.strokeStyle=color;c.lineWidth=2;c.stroke();}
function draw(){
 const a=displayedInput?.points||[],b=displayedOutput?.points||[];
 let [c,w,h]=canvas('path-chart');grid(c,w,h);
 const all=[...a,...b];
 if(!all.length){c.fillText('该节点尚无可绘制路径',25,h/2);}else{
 const xs=all.map(p=>p[0]),ys=all.map(p=>p[1]);const xmin=Math.min(...xs),xmax=Math.max(...xs),ymin=Math.min(...ys),ymax=Math.max(...ys);
 const scale=Math.min((w-44)/Math.max(xmax-xmin,8),(h-40)/Math.max(ymax-ymin,8));const cx=(xmin+xmax)/2,cy=(ymin+ymax)/2;
 const tx=p=>[w/2+(p[0]-cx)*scale,h/2-(p[1]-cy)*scale];
 line(c,a,tx,'#5685c7');line(c,b,tx,'#087f69');
 const ego=state.samples['/localization/kinematic_state']?.ego;
 if(ego){const [x,y]=tx([ego.x,ego.y]);c.fillStyle='#172c2b';c.beginPath();c.arc(x,y,5,0,Math.PI*2);c.fill();}
 for(const obj of state.samples['/perception/object_recognition/objects']?.objects||[]){const[x,y]=tx([obj.x,obj.y]);c.fillStyle='#cf7947';c.fillRect(x-4,y-4,8,8);}
 c.fillStyle='#83938b';c.fillText(`范围 ${(xmax-xmin).toFixed(0)} × ${(ymax-ymin).toFixed(0)} m`,12,h-6);
 }
 [c,w,h]=canvas('speed-chart');grid(c,w,h);
 function speed(points){let d=0;return points.map((p,i)=>{if(i)d+=Math.hypot(p[0]-points[i-1][0],p[1]-points[i-1][1]);return[d,p[2]];});}
 const av=speed(a),bv=speed(b),pts=[...av,...bv];
 if(!pts.length){c.fillText('该节点尚无速度曲线',25,h/2);return;}
 const maxX=Math.max(1,...pts.map(p=>p[0])),maxY=Math.max(1,...pts.map(p=>p[1]));const trans=p=>[32+p[0]/maxX*(w-47),h-24-p[1]/maxY*(h-42)];
 line(c,av,trans,'#5685c7');line(c,bv,trans,'#087f69');c.fillStyle='#83938b';c.fillText(maxY.toFixed(1),4,16);c.fillText('0',13,h-20);c.fillText(maxX.toFixed(0)+' m',w-42,h-5);
}
async function poll(){try{const response=await fetch('/api/state',{cache:'no-store'});if(!response.ok)throw new Error(response.status);const next=await response.json();window.updateDrive?.(next);if($('pause').checked)return;state=next;
 const age=Date.now()/1000-(state.updated_at||0),connected=!state.connection_error&&age<5;
 $('connection').textContent=connected?'● 已连接实时仿真':`连接异常 · ${state.connection_error||'采样已过期'}`;$('connection').classList.toggle('bad',!connected);
 const ego=state.samples['/localization/kinematic_state']?.ego, factors=Object.entries(state.samples).filter(([t,s])=>t.startsWith('/planning/planning_factors/')&&Array.isArray(s.raw?.factors)&&s.raw.factors.some(f=>f.behavior===3)&&Date.now()/1000-s.received_at<3);
 $('overview').innerHTML=metric(state.nodes.filter(n=>n.kind==='module').length,'规划功能节点')+metric(ego?ego.speed.toFixed(2):'—','本车速度 m/s')+metric(factors.length,'当前停车约束');
 $('last-update').textContent=state.updated_at?new Date(state.updated_at*1000).toLocaleTimeString():'';
 const sig=state.nodes.map(n=>n.id).join('|');if(sig!==signature){signature=sig;if(!nodeInfo())selectedNode=state.nodes.find(n=>n.name==='behavior_path_planner')?.id||state.nodes[0]?.id||'';chooseNode(selectedNode);}else render();
 window.dispatchEvent(new Event('planning-update'));
 }catch(e){window.updateDrive?.(null);$('connection').textContent='无法连接网页服务';$('connection').classList.add('bad');}finally{setTimeout(poll,1000);}}
window.addEventListener('resize',draw);poll();

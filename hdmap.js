/* Lanelet2 local coordinates, odometry, and all sampled planning Path/Trajectory topics. */
const hdCanvas = $('hd-canvas'), hdViewport = $('hd-viewport');
const hdLayers = new Map();
let hdMap = null, hdView = {x: 0, y: 0, scale: 5}, hdReady = false;
let hdDrag = null, hdMoved = false, hdLastState = null, hdLayerSignature = '', hdGotEgo = false;
const hdColors = ['#087f69','#c75178','#5b6cd6','#da8c22','#1b99b4','#c04c32','#8263b0','#538e36','#96583b','#b54aaf','#407faf','#879521'];
const cascadeSuffixes = ['/behavior_planning/path_with_lane_id', '/behavior_planning/path',
  '/motion_planning/path_smoother/path', '/motion_planning/path_optimizer/trajectory',
  '/lane_driving/trajectory', '/scenario_selector/trajectory', '/velocity_smoother/trajectory', '/planning/trajectory'];
function cascadeRank(topic) {
  const rank = cascadeSuffixes.findIndex(suffix => topic.endsWith(suffix));
  return rank < 0 ? 100 : rank;
}
function hdActivity(topic) {
  const sample = state.samples[topic];
  const fresh = sample && Date.now()/1000 - sample.received_at < 3;
  if (!fresh) return {label:sample?'输出已过期':'等待输出',active:false};
  if (!sample.points?.length) return {label:'无有效路径',active:false};
  return {label:'已收到路径',active:false};
}
function hdLayerName(topic) {
  if(topic.includes('/debug/'))return '调试 · '+short(topic);
  if(topic.includes('/path_candidate/'))return '候选 · '+topic.split('/').pop();
  if(topic.includes('/path_reference/'))return '参考 · '+topic.split('/').pop();
  if(topic.endsWith('/path_with_lane_id'))return '行为路径 · 带车道 ID';
  if(topic.endsWith('/behavior_planning/path'))return '行为速度 · Path';
  if(topic.endsWith('/path_smoother/path'))return '路径平滑 · Path';
  if(topic.includes('/elastic_band_smoother/'))return '弹性带 · Trajectory';
  if(topic.includes('/path_optimizer/trajectory'))return '路径优化 · Trajectory';
  if(topic.endsWith('/lane_driving/trajectory'))return '运动速度 · Trajectory';
  if(topic.includes('/scenario_selector/trajectory'))return '场景选择 · Trajectory';
  if(topic.includes('/velocity_smoother/trajectory'))return '速度平滑 · Trajectory';
  if(topic==='/planning/trajectory')return '最终规划 · Trajectory';
  if(topic.includes('/parking/trajectory'))return '泊车 · Trajectory';
  return short(topic);
}
function hdIsMain(topic){return !topic.includes('/path_candidate/')&&!topic.includes('/path_reference/')&&!topic.includes('/debug/');}
function hdSize(){return [hdViewport.clientWidth,hdViewport.clientHeight];}
function hdScreen(x,y){const [w,h]=hdSize();return [w/2+(x-hdView.x)*hdView.scale,h/2-(y-hdView.y)*hdView.scale];}
function hdWorld(x,y){const [w,h]=hdSize();return [hdView.x+(x-w/2)/hdView.scale,hdView.y-(y-h/2)/hdView.scale];}
function hdFit(bounds){
  const [w,h]=hdSize();hdView.x=(bounds[0]+bounds[2])/2;hdView.y=(bounds[1]+bounds[3])/2;
  hdView.scale=Math.max(.08,Math.min((w-70)/Math.max(12,bounds[2]-bounds[0]),(h-70)/Math.max(12,bounds[3]-bounds[1]),30));
  hdReady=true;drawHD();
}
function hdFitPlan(){
  $('hd-follow').checked=false;
  const points=[];
  for(const [topic, layer] of hdLayers)if(layer.enabled)points.push(...(state.samples[topic]?.points||[]));
  const ego=state.samples['/localization/kinematic_state']?.ego;
  if(ego)points.push([ego.x,ego.y]);
  if(points.length)hdFit([Math.min(...points.map(p=>p[0])),Math.min(...points.map(p=>p[1])),Math.max(...points.map(p=>p[0])),Math.max(...points.map(p=>p[1]))]);
}
function refreshHDLayers(){
  const topics=Object.keys(state.topics).filter(t=>t.startsWith('/planning/')&&isGeometry(t)&&state.topics[t].publishers.length).sort((a,b)=>cascadeRank(a)-cascadeRank(b)||a.localeCompare(b));
  for(const topic of topics){if(!hdLayers.has(topic)){const index=hdLayers.size;hdLayers.set(topic,{enabled:true,color:hdColors[index%hdColors.length]});}}
  for(const topic of hdLayers.keys())if(!topics.includes(topic))hdLayers.delete(topic);
  const signature=topics.map(t=>`${t}:${state.samples[t]?.points?.length??'-'}:${hdActivity(t).label}`).join('|')+selectedTopic+JSON.stringify(state.components);
  if(signature===hdLayerSignature)return;
  hdLayerSignature=signature;
  const x=$('hd-layer-list').scrollLeft;
  const extraOpen=$('hd-extra-layers')?.open;
  function layerMarkup(topic,index){
    const layer=hdLayers.get(topic),sample=state.samples[topic],count=sample?.summary?.point_count;
    const stale=sample&&Date.now()/1000-sample.received_at>5;
    const rank=cascadeRank(topic),activity=hdActivity(topic);
    const source=state.topics[topic].publishers[0];
    const nodeName=source?.split('/').pop()||'';
    return `<div class="hd-layer ${rank<100?'cascade-stage':''} ${selectedTopic===topic?'current':''}"><input type="checkbox" data-hd-toggle="${index}" ${layer.enabled?'checked':''} aria-label="显示 ${esc(hdLayerName(topic))}"><span class="hd-color" style="background:${layer.color}"></span><button data-hd-topic="${index}" title="${esc(topic)}"><strong>${esc(hdLayerName(topic))}</strong><span class="hd-node-name">${esc(nodeName)}</span><small>${count===undefined?'等待消息':count+' 点'}${stale?' · 历史消息':''}</small><span class="hd-activity ${activity.active?'active':''}">${esc(activity.label)}</span></button></div>`;
  }
  const groups=[];
  const extras=[];
  topics.forEach((topic,index)=>{
    if(cascadeRank(topic)===100){extras.push(layerMarkup(topic,index));return;}
    const source=state.topics[topic].publishers[0];
    const container=Object.keys(state.components||{}).find(id=>state.components[id].includes(source));
    const key=container||source;
    let group=groups.find(g=>g.key===key);
    if(!group){group={key,container,source,items:[]};groups.push(group);}
    group.items.push(layerMarkup(topic,index));
  });
  $('hd-layer-list').innerHTML=groups.map(group=>{
    const title=group.container?.split('/').pop()||'独立节点';
    const color=containerColor(group.container||group.source)||'#087f69';
    return `<section class="hd-container-group" style="--container-color:${color}"><header>${esc(title)}</header><div>${group.items.join('')}</div></section>`;
  }).join('');
  $('hd-layer-list').scrollLeft=x;
  $('hd-extra-list').innerHTML=extras.join('');
  $('hd-extra-layers').open=Boolean(extraOpen);
  document.querySelectorAll('[data-hd-toggle]').forEach(el=>el.onchange=()=>{hdLayers.get(topics[Number(el.dataset.hdToggle)]).enabled=el.checked;drawHD();});
  document.querySelectorAll('[data-hd-topic]').forEach(el=>el.onclick=()=>{
    const topic=topics[Number(el.dataset.hdTopic)],source=state.topics[topic].publishers[0];
    if(source){chooseNode(source);selectedTopic=topic;direction='outputs';render();}
    $('hd-detail').textContent=topic+' · '+(state.samples[topic]?.summary?.point_count??0)+' 个规划点';
    drawHD();
  });
}
function hdVisible(points){
  const [w,h]=hdSize(),margin=40/hdView.scale;
  const left=hdView.x-w/hdView.scale/2-margin,right=hdView.x+w/hdView.scale/2+margin;
  const low=hdView.y-h/hdView.scale/2-margin,high=hdView.y+h/hdView.scale/2+margin;
  const xs=points.map(p=>p[0]),ys=points.map(p=>p[1]);
  return Math.max(...xs)>=left&&Math.min(...xs)<=right&&Math.max(...ys)>=low&&Math.min(...ys)<=high;
}
function hdPolyline(ctx,points,color,width,dash=[]){
  if(!points?.length||!hdVisible(points))return;
  ctx.beginPath();points.forEach((p,i)=>{const [x,y]=hdScreen(p[0],p[1]);if(i)ctx.lineTo(x,y);else ctx.moveTo(x,y);});
  ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dash);ctx.stroke();ctx.setLineDash([]);
}
function drawHD(){
  const [w,h]=hdSize();if(w===0||h===0)return;
  const dpr=devicePixelRatio||1;
  if(hdCanvas.width!==Math.round(w*dpr)||hdCanvas.height!==Math.round(h*dpr)){hdCanvas.width=w*dpr;hdCanvas.height=h*dpr;}
  const ctx=hdCanvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,w,h);ctx.fillStyle='#f1f4ef';ctx.fillRect(0,0,w,h);
  if(!hdMap){ctx.fillStyle='#647a6c';ctx.fillText('正在加载 HD Map…',24,35);return;}
  const route=state.samples['/planning/route']||state.samples['/planning/mission_planning/route'];
  const routeIds=new Set(route?.lane_ids||[]);
  for(const lane of hdMap.lanes){
    if(!hdVisible(lane.polygon))continue;
    ctx.beginPath();lane.polygon.forEach((p,i)=>{const [x,y]=hdScreen(p[0],p[1]);i?ctx.lineTo(x,y):ctx.moveTo(x,y);});ctx.closePath();
    ctx.fillStyle=routeIds.has(lane.id)?'#dceadd':lane.subtype==='crosswalk'?'#d6ded6':'#e5eae3';ctx.fill();
  }
  for(const way of hdMap.ways){
    if(['traffic_sign','traffic_light'].includes(way.type))continue;
    const dashed=way.subtype.includes('dash');
    hdPolyline(ctx,way.points,way.type==='curbstone'?'#7f9081':'#acb7aa',way.type==='curbstone'?1.4:.8,dashed?[4,5]:[]);
  }
  const enabled=[...hdLayers].filter(([topic,layer])=>layer.enabled&&state.samples[topic]?.points?.length);
  enabled.sort(([a],[b])=>Number(a===selectedTopic)-Number(b===selectedTopic));
  for(const [topic,layer] of enabled){
    const sample=state.samples[topic];
    if(sample.frame_id&&sample.frame_id!=='map')continue;
    ctx.globalAlpha=Date.now()/1000-sample.received_at>5?.25:.82;
    hdPolyline(ctx,sample.points,layer.color,topic===selectedTopic?4.5:2.4,topic.includes('/path_reference/')?[5,5]:[]);
    if($('hd-bounds').checked){for(const points of Object.values(sample.bounds||{}))hdPolyline(ctx,points,layer.color,1,[2,4]);}
  }
  ctx.globalAlpha=1;
  for(const obj of avRead('/perception/object_recognition/objects')?.objects||[]){
    const [x,y]=hdScreen(obj.x,obj.y);ctx.save();ctx.translate(x,y);ctx.rotate(-obj.yaw);ctx.fillStyle='#cf7947aa';ctx.strokeStyle='#a95830';
    const length=Math.max(5,Math.min(250,(obj.length||.6)*hdView.scale)),width=Math.max(5,Math.min(120,(obj.width||.6)*hdView.scale));
    ctx.fillRect(-length/2,-width/2,length,width);ctx.strokeRect(-length/2,-width/2,length,width);ctx.restore();
    if(obj.uuid){
      ctx.save();ctx.font='bold 11px monospace';ctx.fillStyle='#903e19';
      ctx.fillText(obj.uuid.slice(0,8),x+6,y-8);ctx.restore();
    }
  }
  if($('hd-stops').checked){
    for(const [topic,sample] of Object.entries(state.samples)){
      if(!topic.startsWith('/planning/planning_factors/')||Date.now()/1000-sample.received_at>4)continue;
      for(const factor of sample.stops||[])for(const point of factor.points){
        const [x,y]=hdScreen(...point);ctx.fillStyle=factor.behavior===3?'#ba4b3c':'#ac7629';ctx.beginPath();ctx.arc(x,y,4,0,Math.PI*2);ctx.fill();
        ctx.font='10px Inter,sans-serif';ctx.fillText(factor.module||topic.split('/').pop(),x+7,y-7);
      }
    }
  }
  const ego=state.samples['/localization/kinematic_state']?.ego;
  if(ego){
    const [x,y]=hdScreen(ego.x,ego.y);ctx.save();ctx.translate(x,y);ctx.rotate(-ego.yaw);
    const length=Math.max(14,Math.min(180,4.8*hdView.scale)),width=Math.max(7,Math.min(80,1.8*hdView.scale));
    ctx.fillStyle='#183e36';ctx.strokeStyle='white';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(length*.5,0);ctx.lineTo(length*.2,-width*.5);ctx.lineTo(-length*.5,-width*.5);ctx.lineTo(-length*.5,width*.5);ctx.lineTo(length*.2,width*.5);ctx.closePath();ctx.fill();ctx.stroke();ctx.restore();
    ctx.fillStyle='#183e36';ctx.font='bold 11px Inter,sans-serif';ctx.fillText('EGO · '+ego.speed.toFixed(2)+' m/s',x+12,y+23);
  }
  if(route?.goal){const [x,y]=hdScreen(...route.goal);ctx.strokeStyle='#087f69';ctx.lineWidth=2;ctx.strokeRect(x-6,y-6,12,12);ctx.fillStyle='#087f69';ctx.fillText('GOAL',x+10,y);}
  window.drawMapGesture?.(ctx);
  const scaleMeters=[1,2,5,10,20,50,100,200,500].find(m=>m*hdView.scale>=65)||500;
  const px=scaleMeters*hdView.scale;ctx.strokeStyle='#314f42';ctx.lineWidth=2;ctx.beginPath();ctx.moveTo(w-25-px,h-28);ctx.lineTo(w-25,h-28);ctx.stroke();ctx.fillStyle='#314f42';ctx.font='11px Inter,sans-serif';ctx.fillText(scaleMeters+' m',w-25-px,h-36);
  $('hd-status').textContent=`${hdMap.lanes.length} 条 Lanelet · ${enabled.length} 个非空规划图层 · map 坐标系`;
}
function refreshHD(){
  refreshPlugins();
  if(hdLastState===state)return;hdLastState=state;
  refreshHDLayers();
  const ego=state.samples['/localization/kinematic_state']?.ego;
  if(ego&&($('hd-follow').checked||!hdReady)){hdView.x=ego.x;hdView.y=ego.y;if(!hdGotEgo)hdView.scale=5;hdReady=true;hdGotEgo=true;}
  drawHD();
}
hdCanvas.addEventListener('wheel',event=>{
  event.preventDefault();const r=hdCanvas.getBoundingClientRect(),x=event.clientX-r.left,y=event.clientY-r.top;const anchor=hdWorld(x,y);
  hdView.scale=Math.max(.08,Math.min(45,hdView.scale*Math.exp(-event.deltaY*.0015)));
  const after=hdWorld(x,y);hdView.x+=anchor[0]-after[0];hdView.y+=anchor[1]-after[1];$('hd-follow').checked=false;drawHD();
},{passive:false});
hdCanvas.addEventListener('pointerdown',event=>{if(event.button!==0)return;hdDrag={x:event.clientX,y:event.clientY,cx:hdView.x,cy:hdView.y};hdMoved=false;hdCanvas.setPointerCapture(event.pointerId);});
hdCanvas.addEventListener('pointermove',event=>{
  const r=hdCanvas.getBoundingClientRect(),x=event.clientX-r.left,y=event.clientY-r.top,p=hdWorld(x,y);
  $('hd-coordinates').textContent=`map · x ${p[0].toFixed(2)} · y ${p[1].toFixed(2)} m`;
  if(hdDrag){const dx=event.clientX-hdDrag.x,dy=event.clientY-hdDrag.y;if(Math.hypot(dx,dy)>3)hdMoved=true;if(hdMoved){$('hd-follow').checked=false;hdView.x=hdDrag.cx-dx/hdView.scale;hdView.y=hdDrag.cy+dy/hdView.scale;drawHD();}}
});
hdCanvas.addEventListener('pointerup',event=>{
  if(!hdDrag)return;hdDrag=null;if(hdMoved)return;
  const r=hdCanvas.getBoundingClientRect(),p=hdWorld(event.clientX-r.left,event.clientY-r.top);let nearest=null;
  for(const [topic,layer] of hdLayers)if(layer.enabled)for(const [index,point] of (state.samples[topic]?.points||[]).entries()){
    const d=Math.hypot(p[0]-point[0],p[1]-point[1]);if(!nearest||d<nearest.d)nearest={d,topic,index,point};
  }
  if(nearest&&nearest.d*hdView.scale<20){
    $('hd-detail').textContent=`${hdLayerName(nearest.topic)} · 采样点 ${nearest.index} · x ${nearest.point[0].toFixed(2)} · y ${nearest.point[1].toFixed(2)} · 目标速度 ${nearest.point[2].toFixed(3)} m/s`;
    const source=state.topics[nearest.topic]?.publishers[0];if(source){chooseNode(source);selectedTopic=nearest.topic;direction='outputs';render();}
    drawHD();
  }
});
for(const id of ['hd-bounds','hd-stops'])$(id).onchange=drawHD;
$('hd-follow').onchange=()=>{hdLastState=null;refreshHD();};
$('hd-fit-plan').onclick=hdFitPlan;
$('hd-fit-map').onclick=()=>{$('hd-follow').checked=false;if(hdMap)hdFit(hdMap.bounds);};
for(const [id,mode] of [['hd-all','all'],['hd-main','main'],['hd-none','none']])$(id).onclick=()=>{for(const [topic,layer] of hdLayers)layer.enabled=mode==='all'||(mode==='main'&&hdIsMain(topic));hdLayerSignature='';refreshHDLayers();drawHD();};
$('hd-expand').onclick=()=>{const expanded=$('hd-panel').classList.toggle('expanded');$('hd-expand').textContent=expanded?'收起地图':'展开地图';requestAnimationFrame(drawHD);};
window.addEventListener('resize',drawHD);
fetch('/api/map').then(r=>{if(!r.ok)throw Error('HTTP '+r.status);return r.json();}).then(map=>{hdMap=map;if(!hdReady)hdFit(map.bounds);drawHD();}).catch(e=>{$('hd-status').textContent='地图读取失败 · '+e.message;});
setInterval(refreshHD,500);

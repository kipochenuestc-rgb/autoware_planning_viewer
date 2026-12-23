/* Runtime plugin observations. A publisher identifies a plugin, never its execution state. */
const pluginLabels = {
  start_planner:'起步', side_shift:'横向偏移', static_obstacle_avoidance:'静态绕障',
  avoidance_by_lane_change:'变道绕障', lane_change_left:'左变道', lane_change_right:'右变道',
  bidirectional_traffic:'双向通行', goal_planner:'终点停车',
  crosswalk:'人行横道', walkway:'人行道', traffic_light:'信号灯', intersection:'交叉口',
  blind_spot:'盲区', detection_area:'检测区域', virtual_traffic_light:'虚拟信号灯',
  no_stopping_area:'禁停区', stop_line:'停止线',
  obstacle_stop:'障碍物停车', obstacle_slow_down:'障碍物减速', obstacle_cruise:'跟车',
  out_of_lane:'驶出车道', obstacle_velocity_limiter:'障碍物限速', dynamic_obstacle_stop:'动态障碍物停车',
  run_out:'突然闯入', boundary_departure_prevention:'边界防越界', road_user_stop:'道路使用者停车'
};
const pluginPanels = [
  ['BPP','行为路径','behavior_path_planner'],
  ['BVP','行为速度','behavior_velocity_planner'],
  ['MVP','运动速度','motion_velocity_planner']
];
const pluginSelection = {};
let topWindow = 30;

// 限制浮窗在可视区域内，避免缩放窗口后找不到标题栏。
function placePanel(panel, x, y) {
    panel.style.left = Math.max(6, Math.min(x, innerWidth-panel.offsetWidth-8))+'px';
    panel.style.top = Math.max(6, Math.min(y, innerHeight-panel.offsetHeight-8))+'px';
}

// 仅标题栏接受拖动；浮窗外仍能缩放、平移和设置地图。
function dragPanel(panel, bar) {
    let grab;
    panel.onpointerdown = () => panel.style.zIndex = ++topWindow;
    bar.onpointerdown = e => {
        if (e.button || e.target.closest('button')) return;
        grab = [e.clientX-panel.offsetLeft, e.clientY-panel.offsetTop];
        bar.setPointerCapture(e.pointerId);
    };
    bar.onpointermove = e => {
        if (grab) placePanel(panel, e.clientX-grab[0], e.clientY-grab[1]);
    };
    bar.onlostpointercapture = () => grab = null;
}

// 保持窗口本身不变，只更新其中的实时决策，避免刷新打断拖动。
function createPanel([kind,title], index) {
    const toggle = document.createElement('button');
    toggle.textContent = kind + ' · ' + title;
    toggle.id = 'toggle-'+kind;
    toggle.setAttribute('aria-pressed','false');
    $('decision-buttons').append(toggle);
    const panel = document.createElement('section');
    panel.className = 'plugin-card floating-plugin';
    panel.id = 'panel-'+kind;
    panel.hidden = true;
    panel.setAttribute('aria-label', kind+' '+title);
    panel.innerHTML = `<div class="plugin-title"><strong>${kind} · ${title}</strong>
        <button class="fold">全部插件</button><button aria-label="关闭 ${kind}" class="dismiss">×</button></div>
        <div class="plugin-summary"></div><div class="plugin-body" hidden>
        <div class="plugin-list"></div><div class="plugin-evidence" hidden></div></div>`;
    $('plugin-board').append(panel);
    const body = panel.querySelector('.plugin-body'), fold = panel.querySelector('.fold');
    fold.onclick = () => {
        if (body.hidden) panel.dataset.foldTop = panel.offsetTop;
        body.hidden = !body.hidden;
        fold.textContent = body.hidden ? '全部插件' : '收起';
        fold.setAttribute('aria-expanded',String(!body.hidden));
        placePanel(panel,panel.offsetLeft,body.hidden ? Number(panel.dataset.foldTop) : panel.offsetTop);
    };
    toggle.onclick = () => {
        panel.hidden = !panel.hidden;
        toggle.setAttribute('aria-pressed',String(!panel.hidden));
        const open = document.querySelectorAll('.floating-plugin:not([hidden])').length;
        $('decision-all').textContent = open===pluginPanels.length ? '隐藏全部' : '全部浮窗';
        $('hd-panel').classList.toggle('watching',open>0);
        drawHD();
        if (panel.hidden) return;
        panel.style.zIndex = ++topWindow;
        const map = $('hd-viewport').getBoundingClientRect();
        const y = Math.max(8,Math.min(map.top+46,innerHeight-300));
        placePanel(panel,parseFloat(panel.style.left)||map.left+12,
            parseFloat(panel.style.top)||y+index*94);
    };
    panel.querySelector('.dismiss').onclick = toggle.onclick;
    dragPanel(panel,panel.querySelector('.plugin-title'));
}

pluginPanels.forEach(createPanel);
// 一键并排观察三个决策摘要，再次点击全部隐藏。
$('decision-all').onclick = () => {
    const buttons = [...$('decision-buttons').children];
    const hide = buttons.every(b => b.getAttribute('aria-pressed')==='true');
    for (const b of buttons) if ((b.getAttribute('aria-pressed')==='true') === hide) b.click();
};
window.addEventListener('resize', () => {
    for (const p of $('plugin-board').children) if (!p.hidden) placePanel(p,p.offsetLeft,p.offsetTop);
});
function pluginFresh(sample){
  return !state.connection_error && Date.now()/1000-sample?.received_at < 3;
}
function pathPlugins(node){
  const topic=node.outputs.find(t=>t.endsWith('/debug/internal_state'));
  const sample=state.samples[topic], data=sample?.raw?.data||'';
  const line=key=>data.split('\n').find(s=>s.trimStart().startsWith(key))?.split(':')[1];
  const names=[...(line('registered modules')||'').matchAll(/\[([\w-]+)\]/g)].map(m=>m[1]);
  const approved=line('approved modules'), candidate=line('candidate modules');
  const rows=new Map(names.map(name=>[name,{name,label:'未列入执行或候选',tone:'',topic}]));
  for(const [value,isCandidate] of [[candidate,true],[approved,false]]){
    value?.split('==>').forEach((slot,i)=>{
      for(const [,name,status] of slot.matchAll(/([\w-]+)\(([^)]+)\)/g)){
        const running=!isCandidate && status==='RUNNING';
        rows.set(name,{name,topic,label:'S'+(i+1)+' · '+(isCandidate?'候选 ':running?'执行中 ':'已批准 ')+status,
          tone:running?'running':isCandidate?'decision':''});
      }
    });
  }
  for(const row of rows.values()){
    if(!pluginFresh(sample)||!approved||!candidate){
      row.label=pluginFresh(sample)?'状态未知':'状态过期';
      row.tone='';
    }
  }
  return [...rows.values()];
}
function speedPlugins(node,kind){
  const pattern=kind==='BVP'?/\/debug\/processing_time_detail_ms\/([^/]+)$/:/\/debug\/([^/]+)\/processing_time_ms$/;
  const names=new Set(node.outputs.map(t=>t.match(pattern)?.[1]).filter(n=>n&&n!=='mvp_common'));
  return [...names].map(name=>{
    const keys=name==='intersection'?[name,'intersection_occlusion']:[name];
    const topics=keys.flatMap(k=>['/planning/planning_factors/'+k,'/planning/cooperate_status/'+k]).filter(t=>node.outputs.includes(t));
    const rtc=[],actions=[],sources=[];
    let current=0;
    for(const t of topics){
      const s=state.samples[t];
      if(!pluginFresh(s))continue;
      current++;
      const controls=s.raw?.statuses;
      for(const entry of controls?.first_items||controls||[]){
        const code=entry.state?.type;
        if(Number.isInteger(code)){
          rtc.push(code);
          sources.push(t);
        }
      }
      for(const f of s.stops||s.raw?.factors||[]){
        const action=['未知行为',null,'减速','停车','左移','右移','左转','右转'][f.behavior];
        if(action){actions.push(action);sources.push(t);}
      }
    }
    const running=rtc.includes(1);
    const labels=[...new Set(rtc.map(i=>['等待执行','执行中','中止中','成功','失败'][i]||'未知状态'))];
    if(actions.length)labels.push([...new Set(actions)].join('/')+'决策');
    const label=labels.join(' · ')||(!topics.length?'无状态接口':!current?'暂无实时数据':current<topics.length?'数据不全':'无决策记录');
    return {name,label,tone:running?'running':actions.length||rtc.includes(0)?'decision':'',topics,sources};
  });
}
function refreshPlugins(){
  pluginPanels.forEach(([kind,title,nodeName])=>{
    const panel=$('panel-'+kind), evidence=panel.querySelector('.plugin-evidence');
    let detail='';
    const node=state.nodes.find(n=>n.name===nodeName);
    const container=Object.keys(state.components||{}).find(c=>state.components[c].includes(node?.id));
    const rows=!node?[]:kind==='BPP'?pathPlugins(node):speedPlugins(node,kind);
    const count=rows.filter(r=>r.tone==='running').length;
    const decisions=rows.filter(r=>r.tone==='decision').length;
    const summary=[count?count+' 执行中':'',decisions?decisions+(kind==='BPP'?' 候选':' 有决策或等待'):''].filter(Boolean).join(' · ');
    const list=rows.map(row=>{
      const id=kind+'/'+row.name, selected=id===pluginSelection[kind];
      if(selected){
        const topics=row.topic?[row.topic]:row.topics;
        detail='<strong>'+esc(id)+' · '+esc(row.label)+'</strong>';
        if(!topics.length)detail+=' · 未发现该插件的 PlanningFactor 或 RTC 发布接口，无法确认激活状态。';
        for(const t of topics){
          const s=state.samples[t];
          const value=row.topic?s?.raw?.data?.split('\n').filter(l=>/^(approved|candidate|slot_status)/.test(l)).join('\n'):
            JSON.stringify(s?.raw?.statuses??s?.raw?.factors);
          detail+='<code>'+esc(t)+'</code><pre>'+esc(pluginFresh(s)?value||'无数据':s?'数据已过期':'等待消息')+'</pre>';
        }
      }
      return '<div class="plugin-pair"><button class="plugin-row '+row.tone+'" data-plugin="'+esc(id)+'" aria-pressed="'+selected+'"><span>'+esc(pluginLabels[row.name]||row.name)+'<code>'+esc(row.name)+'</code></span><b>'+esc(row.label)+'</b></button><button class="param-open" data-module="'+esc(row.name)+'" data-planner="'+esc(nodeName)+'" aria-label="'+esc(pluginLabels[row.name]||row.name)+'参数">参数</button></div>';
    }).join('');
    const active=rows.filter(r=>['running','decision'].includes(r.tone));
    const overview=panel.querySelector('.plugin-summary');
    const text=active.map(r=>(pluginLabels[r.name]||r.name)+' · '+r.label).join('；') ||
      (!rows.length?'等待插件信息':'未观测到执行或决策');
    if(overview.textContent!==text) overview.textContent=text;
    overview.dataset.tone=count?'running':decisions?'decision':'';
    const toggle=$('toggle-'+kind);
    toggle.title=summary||text;
    toggle.dataset.tone=overview.dataset.tone;
    const html='<div class="planner-info"><code>'+esc(nodeName)+'</code><button class="param-open" data-planner="'+esc(nodeName)+'">'+kind+' 参数</button></div>'+list;
    const target=panel.querySelector('.plugin-list');
    if(target.markup!==html){target.innerHTML=html;target.markup=html;}
    evidence.hidden=!detail;
    if(evidence.innerHTML!==detail)evidence.innerHTML=detail;
  });
}
$('plugin-board').onclick=e=>{
  const key=e.target.closest('[data-plugin]')?.dataset.plugin;
  if(key){
    const kind=key.split('/')[0];
    pluginSelection[kind]=key===pluginSelection[kind]?'':key;
    refreshPlugins();
    const body=$('panel-'+kind).querySelector('.plugin-body');
    if(pluginSelection[kind]) body.scrollTop=body.scrollHeight;
  }
};

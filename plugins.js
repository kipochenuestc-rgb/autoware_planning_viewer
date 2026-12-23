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
let pluginSelection='', pluginMarkup='';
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
  const board=$('plugin-board'), evidence=$('plugin-evidence');
  let detail='';
  const html=pluginPanels.map(([kind,title,nodeName])=>{
    const node=state.nodes.find(n=>n.name===nodeName);
    const container=Object.keys(state.components||{}).find(c=>state.components[c].includes(node?.id));
    const rows=!node?[]:kind==='BPP'?pathPlugins(node):speedPlugins(node,kind);
    const count=rows.filter(r=>r.tone==='running').length;
    const decisions=rows.filter(r=>r.tone==='decision').length;
    const summary=[count?count+' 执行中':'',decisions?decisions+(kind==='BPP'?' 候选':' 有决策或等待'):''].filter(Boolean).join(' · ');
    const list=rows.map(row=>{
      const id=kind+'/'+row.name, selected=id===pluginSelection;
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
    return '<section class="plugin-card" style="--accent:'+(container?containerColor(container):'#708478')+'"><div class="plugin-title"><strong>'+kind+' · '+title+'</strong><button class="param-open" data-planner="'+esc(nodeName)+'">'+kind+' 参数</button><span>'+rows.length+' 项</span></div><code>'+esc(container?.split('/').pop()||'容器待确认')+'</code><code>'+nodeName+'</code><div class="plugin-summary">'+esc(summary||(!rows.length?'等待插件信息':kind==='BPP'?'未确认运行模块':'未观测到执行或决策'))+'</div>'+list+'</section>';
  }).join('');
  if(pluginMarkup!==html){board.innerHTML=html;pluginMarkup=html;}
  evidence.hidden=!detail;
  if(evidence.innerHTML!==detail)evidence.innerHTML=detail;
}
$('plugin-board').onclick=e=>{
  const key=e.target.closest('[data-plugin]')?.dataset.plugin;
  if(key){pluginSelection=key===pluginSelection?'':key;refreshPlugins();}
};
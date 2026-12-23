// Static avoidance telemetry. Keep module decisions separate from geometric estimates.
const avReasons = {
    TOO_NEAR_TO_CENTERLINE:'离车道中心太近', IS_NOT_PARKING_OBJECT:'未判为停放车辆',
    MOVING_OBJECT:'目标仍在移动', TOO_NEAR_TO_GOAL:'离终点太近', FURTHER_THAN_GOAL:'位于终点之后',
    FURTHER_THAN_THRESHOLD:'超出距离阈值', IS_NOT_TARGET_OBJECT:'不属于目标类型',
    OUT_OF_TARGET_AREA:'在检测区域外', ENOUGH_LATERAL_DISTANCE:'横向间距已足够',
    LESS_THAN_EXECUTION_THRESHOLD:'所需偏移小于执行阈值', CROSSWALK_USER:'人行横道使用者',
    AMBIGUOUS_STOPPED_VEHICLE:'停车意图不明确', UNSTABLE_OBJECT:'目标状态不稳定',
    INVALID_SHIFT_LINE:'偏移线无效', PARKING_VIOLATION_VEHICLE:'违停车辆',
    IS_ADJACENT_LANE_STOP_VEHICLE:'相邻车道停车', PARALLEL_TO_EGO_LANE:'与本车道平行',
    MERGING_TO_EGO_LANE:'正在汇入本车道', DEVIATING_FROM_EGO_LANE:'正在驶离本车道'
};
const avTypes=['未知','汽车','卡车','公交车','挂车','摩托车','自行车','行人'];
const avHistory=[];
let avPrevious=new Map(), avSeen=0;
function avNumber(value,unit='') {
    return Number.isFinite(value) ? value.toFixed(2)+unit : '—';
}
function avRead(suffix) {
    const key=Object.keys(state.samples).find(t=>t.endsWith(suffix));
    const s=state.samples[key];
    return pluginFresh(s)?s:null;
}
function avMetrics(text) {
    const values={};
    for(const [,key,value] of text.matchAll(/^([a-z_]+):\s*([^\s]+)/gm)) {
        values[key]=value==='true'?true:value==='false'?false:Number(value);
    }
    return values;
}
function avObjects(perception,ego,debug,info,details) {
    const objects=perception.objects||[];
    const synced=s=>s&&Math.abs(s.received_at-perception.received_at)<1;
    const markers=[debug,info].filter(synced).flatMap(s=>s.raw.markers||[]);
    // Autoware uses the first four UUID bytes, plus 255 for the first active instance.
    // Do not attribute a marker if two objects could share its ID.
    const ids=new Map();
    for(const obj of objects) {
        if(!obj.uuid)continue;
        const prefix=parseInt(obj.uuid.slice(0,8),16);
        for(const id of [prefix,(prefix+255)>>>0])ids.set(id,ids.has(id)?null:obj);
    }
    return objects.map(obj=>{
        const matches=markers.filter(m=>ids.get(m.id>>>0)===obj);
        // Some BPP builds only publish others_<reason>_info with numeric metrics.
        const reasonMarker=matches.find(m=>m.ns.startsWith('others_')&&m.ns.endsWith('_info_reason'));
        const rejected=reasonMarker||matches.find(m=>/^others_.+_info$/.test(m.ns));
        const target=matches.find(m=>/^(?:unavoidable_|avoidable_)?target_objects_info(?:_reason)?$/.test(m.ns));
        const targetReason=matches.find(m=>m.ns.endsWith('target_objects_info_reason'));
        const reason=reasonMarker?.text?.trim()||(
            rejected?rejected.ns.replace(/^others_|_info(?:_reason)?$/g,'').toUpperCase():targetReason?.text?.trim()||'');
        const code=reason.split('(')[0].trim();
        const metrics=avMetrics(matches.find(m=>m.ns.endsWith('_info'))?.text||'');
        const exact=synced(details)&&obj.uuid?details.raw.avoidance_info?.find(x=>
            x.object_id.replaceAll('-','').toLowerCase()===obj.uuid):null;
        const lateral=metrics.lateral??exact?.lateral_distance_from_centerline;
        let longitudinal=exact?.longitudinal_distance, estimate=false;
        if(!Number.isFinite(longitudinal)&&synced(ego)&&ego.ego&&perception.frame_id==='map'&&ego.frame_id==='map') {
            const e=ego.ego;
            longitudinal=(obj.x-e.x)*Math.cos(e.yaw)+(obj.y-e.y)*Math.sin(e.yaw);
            estimate=true;
        }
        let status='未收到判定',tone='';
        if(rejected&&target)status='标记切换中';
        else if(rejected){status='已过滤';tone='filtered';}
        else if(target?.ns.startsWith('unavoidable_')){status='目标不可绕';tone='filtered';}
        else if(target){status='列为绕障目标';tone='target';}
        else if(exact?.failed_reason){status='模块报告失败';tone='filtered';}
        const raw=rejected&&target?'':reason||exact?.failed_reason||'';
        const message=raw?(avReasons[code]||raw):'';
        return {obj,status,tone,raw,message,metrics,lateral,longitudinal,estimate};
    });
}
function avHistoryView() {
    $('av-count').textContent=avHistory.length;
    $('av-log').innerHTML=avHistory.map(line=>'<div>'+esc(line)+'</div>').join('')||'本页尚未收到目标判定。';
}
function refreshAvoidance() {
    const perception=avRead('/perception/object_recognition/objects');
    const debug=avRead('/behavior_path_planner/debug/static_obstacle_avoidance');
    const info=avRead('/behavior_path_planner/info/static_obstacle_avoidance');
    const internal=avRead('/behavior_path_planner/debug/internal_state')?.raw?.data||'';
    const approved=internal.split('\n').find(l=>l.startsWith('approved modules'));
    const candidate=internal.split('\n').find(l=>l.startsWith('candidate modules'));
    const phase=approved?.includes('static_obstacle_avoidance(RUNNING)')?'执行中':
        candidate?.includes('static_obstacle_avoidance(')?'候选中':
        !internal.includes('[static_obstacle_avoidance]')?'状态未知':'未执行';
    const points=avRead('/path_candidate/static_obstacle_avoidance')?.summary?.point_count;
    $('av-status').textContent=phase+' · 候选路径 '+(points==null?'未知':points+' 点');
    $('av-signals').textContent='调试标记 '+(debug&&info?'已连接':debug||info?'部分可用':'未收到');
    const rows=perception?avObjects(perception,avRead('/localization/kinematic_state'),debug,info,
        avRead('/behavior_path_planner/debug/avoidance_debug_message_array')):[];
    $('av-total').textContent=perception?rows.length+' 个感知目标':'感知不可用';
    $('av-empty').hidden=!!rows.length;
    $('av-empty').textContent=perception?'当前没有感知目标。放置障碍物后，这里将显示逐个目标的筛选结果。':'等待最新感知数据，暂时无法判断。';
    $('av-table').hidden=!rows.length;
    const current=new Map();
    $('av-rows').innerHTML=rows.map(r=>{
        const {obj,metrics:m}=r;
        const label=(avTypes[obj.label]||'未知')+' · '+(obj.uuid?.slice(0,8)||'未知 ID');
        const decision=r.status+' '+r.message;
        const key=decision+phase;
        if(r.tone&&obj.uuid) {
            current.set(obj.uuid,key);
            if(perception.received_at!==avSeen&&avPrevious.get(obj.uuid)!==key) {
                const time=new Date(perception.received_at*1000).toLocaleTimeString('zh-CN',{hour12:false});
                avHistory.unshift(time+'　'+label+'　'+decision+'　横偏 '+avNumber(r.lateral,' m')+'　模块'+phase);
                avHistory.length=Math.min(avHistory.length,20);
            }
        }
        const flags=[r.raw.includes('(PARKED)')?'停放车辆':'',m.necessity===true?'需要绕行':m.necessity===false?'未标记为需绕行':''].filter(Boolean).join(' · ');
        return '<tr><td title="'+esc(obj.uuid)+'">'+esc(label)+'<small>速度 '+avNumber(obj.speed,' m/s')+'</small></td>'+
            '<td>'+(r.estimate?'≈ ':'')+avNumber(r.longitudinal,' m')+'<small>横偏 '+avNumber(r.lateral,' m')+'</small></td>'+
            '<td>'+avNumber(m.ratio)+'<small>静止 '+avNumber(m.stop_time,' s')+'</small></td>'+
            '<td><b class="'+r.tone+'">'+esc(r.status)+'</b> '+esc(r.message)+'<small>'+esc([r.raw!==r.message?r.raw:'',flags].filter(Boolean).join(' · '))+'</small></td></tr>';
    }).join('');
    if(perception&&avSeen!==perception.received_at) {
        avSeen=perception.received_at;
        avPrevious=current;
        avHistoryView();
    }
}
$('av-clear').onclick=()=>{avHistory.length=0;avHistoryView();};
setInterval(refreshAvoidance,500);

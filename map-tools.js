// 地图交互只作用于本机规划仿真，所有坐标均使用 map 坐标系。
(() => {
    const buttons = [...document.querySelectorAll('.map-tools [data-tool]')];
    const speed = $('dummy-speed');
    const clear = $('map-clear');
    const feedback = $('map-feedback');
    const run = $('map-run'), stop = $('map-stop'), driving = $('drive-state');
    let changing = false;

    // 模式以实时状态为准，暂停图层刷新时仍可停车。
    window.updateDrive = snapshot => {
        const live = snapshot && !snapshot.connection_error && Date.now()/1000 - snapshot.updated_at < 6;
        const m = live && snapshot.samples['/api/operation_mode/state']?.raw;
        const route = snapshot?.samples?.['/planning/mission_planning/state']?.raw?.state;
        const trajectory = snapshot?.samples?.['/planning/trajectory'];
        const fresh = trajectory?.points?.length && Date.now()/1000 - trajectory.received_at < 3;
        const ready = route === 4 && fresh && m?.mode === 1 && !m.is_in_transition && m.is_autonomous_mode_available;
        run.disabled = changing || pending || !ready;
        driving.textContent = !m ? '等待仿真连接' : m.is_in_transition ? '模式切换中' :
            m.mode === 2 && route !== 4 ? '请先停车，再设置终点' :
            route === 6 ? '已到达 · 请重新设置终点' : route === 2 ? '请设置终点' :
            route === 4 && !fresh ? '等待新轨迹' : m.mode === 2 ? '自动驾驶中' : ready ? '可运行' :
            m.mode === 1 ? '停车模式 · 等待路线就绪' : '请先切换到停车模式';
    };

    // 只请求一次模式切换；保留用户选定的路线与障碍物。
    async function drive(action) {
        const start = action === 'run';
        if (start) select('pan');
        changing = true;
        run.disabled = true;
        stop.disabled = !start;
        status(start ? '正在启动自动驾驶…' : '正在请求停车…');
        try {
            const response = await fetch('/api/map-tool', {
                method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify({action})
            });
            const data = await response.json();
            if (!response.ok || data.error) throw Error(data.error || '切换失败');
            status(data.message);
        } catch (e) {
            status(e.message, true);
        } finally {
            changing = false;
            stop.disabled = false;
        }
    }
    run.onclick = () => drive('run');
    stop.onclick = () => drive('stop');
    const help = {
        pan: '左键拖动障碍物，拖空白处平移，滚轮缩放，右键编辑属性。',
        initial: '拖出自车初始朝向。请先让仿真车停稳，重新定位后检查路线。',
        goal: '停车后从终点沿车道方向拖动。勾选居中时，西侧测试直路会自动对齐车道。',
        rough: '沿车道方向拖动设置终点，允许 Goal Planner 寻找靠停位置。左侧演示请使用 Start-PullOver.cmd。',
        checkpoint: '拖动标记途经位置及行驶方向，交由 RViz 路由适配器处理。',
        pedestrian: '拖出行人行走方向。',
        car: '拖出小车的车头方向。',
        bus: '拖出公交车的车头方向。'
    };
    const objects = new Set(['pedestrian', 'car', 'bus']);
    let mode = 'pan', gesture = null, pending = false;

    // 保持工具反馈独立于每帧刷新的地图信息。
    function status(message, bad = false) {
        feedback.textContent = message;
        feedback.classList.toggle('bad', bad);
    }

    // 一次放置后恢复平移模式，防止误触重复发送。
    function select(tool) {
        if (pending) return;
        const previous = gesture;
        gesture = null;
        if (previous && hdCanvas.hasPointerCapture(previous.id)) hdCanvas.releasePointerCapture(previous.id);
        hdCanvas.style.cursor = '';
        mode = tool;
        hdDrag = null;
        hdCanvas.classList.toggle('placing', mode !== 'pan');
        for (const button of buttons) button.setAttribute('aria-pressed', button.dataset.tool === mode);
        status(help[mode] + (objects.has(mode) ? '速度为 0 时保持静止。' : '') +
            (mode === 'pan' ? '' : ' 右键或 Esc 取消。'));
        drawHD();
    }

    // 以最近的道路边界线段插值估算地图高程。
    function elevation(x, y) {
        let best = Infinity, z = 0;
        for (const lane of hdMap.lanes) {
            if (lane.subtype !== 'road') continue;
            const points = lane.polygon;
            for (let i = 1; i < points.length; i++) {
                const a = points[i-1], b = points[i];
                const dx = b[0]-a[0], dy = b[1]-a[1];
                const t = Math.max(0, Math.min(1, ((x-a[0])*dx+(y-a[1])*dy)/(dx*dx+dy*dy || 1)));
                const d = (x-a[0]-t*dx)**2 + (y-a[1]-t*dy)**2;
                if (d < best) {
                    best = d;
                    z = a[2] + (b[2]-a[2])*t;
                }
            }
        }
        return z;
    }

    // 拖动箭头与路径使用同一地图变换，叠加绘制时保留底图。
    window.drawMapGesture = ctx => {
        if (!gesture) return;
        if (gesture.obj) {
            const {obj,x,y} = gesture;
            const [sx,sy] = hdScreen(x,y);
            const [ox,oy] = hdScreen(obj.x,obj.y);
            ctx.save();
            ctx.strokeStyle = '#1262a6';
            ctx.lineWidth = 2;
            ctx.setLineDash([5,4]);
            ctx.beginPath();
            ctx.moveTo(ox,oy);
            ctx.lineTo(sx,sy);
            ctx.stroke();
            ctx.setLineDash([]);
            ctx.translate(sx,sy);
            ctx.rotate(-obj.yaw);
            const l = Math.max(5,Math.min(250,obj.length*hdView.scale));
            const w = Math.max(5,Math.min(120,obj.width*hdView.scale));
            ctx.fillStyle = '#459ee599';
            ctx.fillRect(-l/2,-w/2,l,w);
            ctx.strokeRect(-l/2,-w/2,l,w);
            ctx.restore();
            return;
        }
        const {x,y,yaw,length} = gesture;
        ctx.save();
        ctx.translate(...hdScreen(x,y));
        ctx.rotate(-yaw);
        const color = objects.has(mode) ? '#bc5629' : '#087f69';
        const size = Math.max(24, length);
        ctx.fillStyle = color + '35';
        ctx.strokeStyle = color;
        ctx.lineWidth = 2;
        if (objects.has(mode)) {
            const [l,w] = {car:[4,1.8],bus:[10,2.5],pedestrian:[.6,.6]}[mode];
            const k = hdView.scale;
            ctx.fillRect(-l*k/2,-w*k/2,l*k,w*k);
            ctx.strokeRect(-l*k/2,-w*k/2,l*k,w*k);
        }
        ctx.fillStyle = color;
        ctx.beginPath();
        ctx.arc(0,0,5,0,Math.PI*2);
        ctx.fill();
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.moveTo(0,0);
        ctx.lineTo(size,0);
        ctx.lineTo(size-12,-7);
        ctx.moveTo(size,0);
        ctx.lineTo(size-12,7);
        ctx.stroke();
        ctx.restore();
    };

    // ROS 发送确认与路线规划成功分别反馈，避免把已发送误认为已到达。
    async function send(payload) {
        if (pending) return;
        const label = payload.action === 'edit' ? '移动障碍物' : payload.action === 'clear' ? '清空模拟目标' :
            buttons.find(b => b.dataset.tool === payload.action).textContent;
        pending = true;
        for (const b of [...buttons, speed, clear]) b.disabled = true;
        status('正在发送 · ' + label);
        try {
            const response = await fetch('/api/map-tool', {
                method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(payload)
            });
            if (!response.headers.get('content-type')?.includes('application/json')) {
                throw Error('请通过本机 127.0.0.1:8765 访问新版服务');
            }
            const data = await response.json();
            if (!response.ok || data.error) throw Error(data.error || '发送失败');
            status(data.message || (label + ' 已发送 · ' + data.topic + ' · 请在地图或 RViz 核对实际结果。'));
        } catch (error) {
            status(error.message, true);
        } finally {
            pending = false;
            for (const b of [...buttons, speed, clear]) b.disabled = false;
        }
    }

    // 将浏览器坐标换算为地图坐标。
    function point(e) {
        const rect = hdCanvas.getBoundingClientRect();
        return hdWorld(e.clientX-rect.left,e.clientY-rect.top);
    }

    // 纵轴方向由 hdWorld 转换，航向角从地图 X 正方向逆时针计算。
    function update(e) {
        const [x,y] = point(e);
        // 保留鼠标相对车身中心的抓取偏移，只在松手时发送一次。
        if (gesture.obj) {
            gesture.x = x + gesture.dx;
            gesture.y = y + gesture.dy;
            const d = Math.hypot(gesture.x-gesture.obj.x, gesture.y-gesture.obj.y);
            status('移动障碍物 · ' + d.toFixed(2) + ' m · X ' + gesture.x.toFixed(2) +
                ' · Y ' + gesture.y.toFixed(2) + ' · 松开确认，Esc 取消');
            drawHD();
            return;
        }
        gesture.yaw = Math.atan2(y-gesture.y,x-gesture.x);
        gesture.length = Math.hypot(y-gesture.y,x-gesture.x)*hdView.scale;
        status(help[mode] + '  X ' + gesture.x.toFixed(2) + ' · Y ' + gesture.y.toFixed(2) +
            ' · 航向 ' + (gesture.yaw*180/Math.PI).toFixed(1) + '°');
        drawHD();
    }

    for (const b of buttons) b.onclick = () => select(b.dataset.tool);
    clear.onclick = () => {
        if (confirm('清空仿真中的全部模拟目标？包括从 RViz 添加的目标。')) {
            select('pan');
            send({action:'clear',confirm:true});
        }
    };

    hdCanvas.addEventListener('pointerdown', e => {
        if (gesture) {
            e.stopImmediatePropagation();
            return;
        }
        const obj = mode === 'pan' && hdMap && e.button === 0 && hitObject(e);
        if (mode === 'pan' && !obj) return;
        e.stopImmediatePropagation();
        if (!hdMap || pending || changing || e.button !== 0) return;
        if (obj && !kinds[obj.label]) return status('仅支持拖动小车、公交车和行人。',true);
        if ($('pause').checked) return status('请先取消暂停画面，再在实时地图中放置。',true);
        if (objects.has(mode) && (!speed.value || !speed.reportValidity())) return;
        $('hd-follow').checked = false;
        const [x,y] = point(e);
        if (obj) {
            gesture = {id:e.pointerId,obj,x:obj.x,y:obj.y,dx:obj.x-x,dy:obj.y-y};
            hdCanvas.style.cursor = 'grabbing';
        } else {
            gesture = {id:e.pointerId,x,y,yaw:0,length:0};
        }
        hdCanvas.setPointerCapture(e.pointerId);
        drawHD();
    }, true);
    hdCanvas.addEventListener('pointermove', e => {
        if (gesture?.id === e.pointerId) update(e);
        else if (!gesture && mode === 'pan' && !hdDrag) {
            hdCanvas.style.cursor = !pending && hitObject(e) ? 'move' : '';
        }
    }, true);
    hdCanvas.addEventListener('pointerup', e => {
        if (gesture?.obj && gesture.id === e.pointerId) {
            e.stopImmediatePropagation();
            update(e);
            const {obj,x,y} = gesture;
            const rect = hdCanvas.getBoundingClientRect();
            select('pan');
            if ($('pause').checked || e.clientX < rect.left || e.clientX >= rect.right ||
                e.clientY < rect.top || e.clientY >= rect.bottom) return status('已取消移动');
            if (Math.hypot(x-obj.x,y-obj.y)*hdView.scale < 3) return;
            const {uuid,yaw,speed,length,width,height} = obj;
            send({action:'edit',move:true,kind:kinds[obj.label],uuid,x,y,yaw,speed,length,width,height});
            return;
        }
        if (mode === 'pan') return;
        e.stopImmediatePropagation();
        if (gesture?.id !== e.pointerId) return;
        update(e);
        const {x,y,yaw,length} = gesture;
        gesture = null;
        drawHD();
        if (length < 6) return status('请按住左键并拖出方向，单击不会发送。',true);
        const payload = {action:mode,x,y,yaw,z:elevation(x,y),speed:Number(speed.value)};
        // 西侧仿真直路有三条宽 4 米的北向车道，终点要给车头留出余量。
        if ($('snap-goal').checked && ['goal','rough'].includes(mode) &&
            x >= 3544 && x <= 3556 && y >= 73480 && y <= 73720) {
            payload.x = x < 3548 ? 3546 : x < 3552 ? 3550 : 3554;
            payload.y = Math.max(73483, Math.min(y, 73715));
            payload.yaw = Math.PI / 2;
        }
        select('pan');
        send(payload);
    }, true);
    hdCanvas.addEventListener('wheel', e => {
        if (gesture) { e.preventDefault(); e.stopImmediatePropagation(); }
    }, {capture:true,passive:false});
    const dialog = $('object-editor'), form = $('object-form'), fields = form.elements;
    const kinds = {1:'car', 3:'bus', 7:'pedestrian'};
    let selected = null;

    // 按车身方向和当前缩放命中目标，重叠时优先选择中心更近的目标。
    function hitObject(e) {
        const [x,y] = point(e);
        const objects = hdLive().truth || avRead('/ground_truth_objects')?.objects || [];
        const distance = o => Math.hypot(o.x-x, o.y-y);
        return objects.filter(o => {
            const dx = (x-o.x)*hdView.scale, dy = (y-o.y)*hdView.scale;
            const c = Math.cos(o.yaw), s = Math.sin(o.yaw);
            return Math.abs(dx*c+dy*s) <= Math.max(8, Math.min(125,o.length*hdView.scale/2)+4) &&
                Math.abs(dy*c-dx*s) <= Math.max(8, Math.min(60,o.width*hdView.scale/2)+4);
        }).sort((a,b) => distance(a)-distance(b))[0];
    }

    // 保留打开时的坐标，用于识别用户是否主动移动了目标。
    function editObject(obj) {
        if ($('pause').checked) return status('请先取消暂停画面。',true);
        if (!kinds[obj.label]) return status('仅支持编辑小车、公交车和行人。',true);
        selected = obj;
        fields.kind.value = kinds[obj.label];
        for (const key of ['x','y','speed','length','width','height']) {
            fields.namedItem(key).value = Number(obj[key].toFixed(4));
        }
        fields.angle.value = Number((obj.yaw*180/Math.PI).toFixed(3));
        $('object-id').textContent = '仿真 ID · ' + obj.uuid.slice(0,8);
        $('object-result').textContent = '';
        dialog.showModal();
    }

    // 切换类型时填入常用尺寸，仍可手工修改。
    fields.kind.onchange = () => {
        const dims = {car:[4,1.8,1.6],bus:[10,2.5,3.2],pedestrian:[0.6,0.6,1.7]};
        ['length','width','height'].forEach((key,i) => fields.namedItem(key).value = dims[fields.kind.value][i]);
    };
    $('object-cancel').onclick = () => dialog.close();
    dialog.oncancel = e => { if ($('object-save').disabled) e.preventDefault(); };

    // 只修改选中的仿真 UUID，不通过重新添加目标模拟编辑。
    form.onsubmit = async e => {
        e.preventDefault();
        const payload = {action:'edit',uuid:selected.uuid,kind:fields.kind.value};
        for (const key of ['x','y','speed','length','width','height']) {
            payload[key] = fields.namedItem(key).valueAsNumber;
        }
        payload.move = ['x','y'].some(k => payload[k] !== Number(selected[k].toFixed(4)));
        payload.yaw = fields.angle.valueAsNumber * Math.PI / 180;
        await updateObject(payload);
    };

    // 删除只使用打开面板时选中的仿真编号，不提交未保存的属性。
    $('object-delete').onclick = () => {
        if (confirm('删除这个' + avTypes[selected.label] + '（' + selected.uuid.slice(0,8) + '）？')) {
            updateObject({action:'delete',uuid:selected.uuid,confirm:true});
        }
    };

    // 等待服务器确认期间禁止重复提交。
    async function updateObject(payload) {
        const controls = form.querySelectorAll('button');
        controls.forEach(b => b.disabled = true);
        $('object-result').textContent = payload.action === 'delete' ? '正在删除…' : '正在保存…';
        try {
            const res = await fetch('/api/map-tool', {method:'POST',headers:{'Content-Type':'application/json'},
                body:JSON.stringify(payload)});
            const data = await res.json();
            if (!res.ok || data.error) throw Error(data.error || '操作失败');
            dialog.close();
            status(data.message);
        } catch (err) {
            $('object-result').textContent = err.message;
        } finally {
            controls.forEach(b => b.disabled = false);
        }
    }
    hdCanvas.addEventListener('contextmenu', e => {
        e.preventDefault();
        const obj = !gesture && mode === 'pan' && !pending && hitObject(e);
        select('pan');
        if (obj) editObject(obj);
    });
    hdCanvas.addEventListener('pointercancel', e => {
        if (gesture?.id === e.pointerId) select('pan');
    });
    hdCanvas.addEventListener('lostpointercapture', e => {
        if (gesture?.id === e.pointerId) select('pan');
    });
    window.addEventListener('keydown', e => {
        if (e.key === 'Escape' && (gesture || mode !== 'pan')) {
            e.preventDefault();
            select('pan');
        }
    });
})();

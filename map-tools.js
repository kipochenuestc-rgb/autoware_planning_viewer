// 地图交互只作用于本机规划仿真，所有坐标均使用 map 坐标系。
(() => {
    const buttons = [...document.querySelectorAll('.map-tools [data-tool]')];
    const speed = $('dummy-speed');
    const clear = $('map-clear');
    const feedback = $('map-feedback');
    const help = {
        pan: '按住左键平移，滚轮缩放，点击轨迹点查看详情。',
        initial: '拖出自车初始朝向。请先让仿真车停稳，重新定位后检查路线。',
        goal: '从终点位置沿车头方向拖动，松开发送固定终点。',
        rough: '拖动指定大致终点和朝向，允许规划器调整最终停车位置。',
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
        if (gesture && hdCanvas.hasPointerCapture(gesture.id)) hdCanvas.releasePointerCapture(gesture.id);
        mode = tool;
        gesture = null;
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
        const label = payload.action === 'clear' ? '清空模拟目标' :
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
            status(label + ' 已发送 · ' + data.topic + ' · 请在地图或 RViz 核对实际结果。');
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
        if (mode === 'pan') return;
        e.stopImmediatePropagation();
        if (!hdMap || gesture || e.button !== 0) return;
        if ($('pause').checked) return status('请先取消暂停画面，再在实时地图中放置。',true);
        if (objects.has(mode) && (!speed.value || !speed.reportValidity())) return;
        $('hd-follow').checked = false;
        const [x,y] = point(e);
        gesture = {id:e.pointerId,x,y,yaw:0,length:0};
        hdCanvas.setPointerCapture(e.pointerId);
        drawHD();
    }, true);
    hdCanvas.addEventListener('pointermove', e => {
        if (gesture?.id === e.pointerId) update(e);
    }, true);
    hdCanvas.addEventListener('pointerup', e => {
        if (mode === 'pan') return;
        e.stopImmediatePropagation();
        if (gesture?.id !== e.pointerId) return;
        update(e);
        const {x,y,yaw,length} = gesture;
        gesture = null;
        drawHD();
        if (length < 6) return status('请按住左键并拖出方向，单击不会发送。',true);
        const payload = {action:mode,x,y,yaw,z:elevation(x,y),speed:Number(speed.value)};
        select('pan');
        send(payload);
    }, true);
    hdCanvas.addEventListener('wheel', e => {
        if (gesture) { e.preventDefault(); e.stopImmediatePropagation(); }
    }, {capture:true,passive:false});
    hdCanvas.addEventListener('contextmenu', e => {
        e.preventDefault();
        select('pan');
    });
    hdCanvas.addEventListener('lostpointercapture', e => {
        if (gesture?.id === e.pointerId) select('pan');
    });
    window.addEventListener('keydown', e => {
        if (e.key === 'Escape' && mode !== 'pan') select('pan');
    });
})();

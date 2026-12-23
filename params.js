(() => {
    const get = id => document.getElementById('param-' + id);
    const node = get('node'), group = get('group'), query = get('query'), list = get('list');
    const labels = {behavior_path_planner:'BPP', behavior_velocity_planner:'BVP', motion_velocity_planner:'MVP'};
    const types = ['未设置','bool','int64','double','string','byte[]','bool[]','int64[]','double[]','string[]'];
    const dialog = document.getElementById('params');
    let rows = [], busy = false, moduleName = '';

    // 模块名与实际 ROS 命名空间不同的情况按当前版本 YAML 映射。
    const scopes = {
        static_obstacle_avoidance: ['avoidance', 'static_obstacle_avoidance'],
        lane_change_left: ['lane_change', 'lane_change_left'],
        lane_change_right: ['lane_change', 'lane_change_right'],
        obstacle_velocity_limiter: ['min_ttc', 'distance_buffer', 'min_adjusted_velocity',
            'max_deceleration', 'trajectory_preprocessing', 'simulation', 'obstacles']
    };

    // 模块窗口内按子分组筛选，节点窗口仍按顶层分组。
    function groupKey(name) {
        const parts = name.split('.');
        return moduleName && parts.length > 2 ? parts.slice(0, 2).join('.') : parts[0];
    }

    // 只使用文本节点显示 ROS 返回的内容。
    function element(tag, text, cls) {
        const el = document.createElement(tag);
        el.textContent = text;
        if (cls) el.className = cls;
        return el;
    }

    // 写入期间锁定筛选和编辑，防止切换到其他节点。
    function lock(flag) {
        busy = flag;
        get('close').disabled = flag && rows.length > 0;
        for (const control of [node, query, group, get('refresh')]) control.disabled = flag;
        list.inert = flag;
    }

    // 使用当前规划节点的完整名称调用本机接口。
    async function request(payload) {
        const response = await fetch('/api/parameters', {
            method:'POST', headers:{'Content-Type':'application/json'},
            body:JSON.stringify({node:targetId(), ...payload})
        });
        if (!response.headers.get('content-type')?.includes('application/json')) {
            throw Error('请通过本机 127.0.0.1:8765 或 localhost:8765 访问');
        }
        const data = await response.json();
        if (!response.ok || data.error) throw Error(data.error || '参数操作失败');
        return data;
    }

    // 显示回读结果或节点原始错误信息。
    function status(text, failed = false) {
        get('status').textContent = text;
        get('status').classList.toggle('failed', failed);
    }

    // 在提交前显示完整变更，成功后仅替换当前行。
    async function apply(row, value, line) {
        if (busy || row.value === value) return;
        if (!confirm([targetId(), row.name, '当前值  ' + row.value, '新值  ' + value,
            '确认写入仿真节点？'].join('\n'))) return;
        hideTip();
        lock(true);
        status('写入并回读中…');
        try {
            const result = await request({action:'set', name:row.name, type:row.type, old:row.value, value});
            Object.assign(row, result.row);
            line.replaceWith(renderRow(row));
            status('已回读 · ' + row.name + ' = ' + row.value);
        } catch (err) {
            status(err.message, true);
        } finally {
            lock(false);
        }
    }

    // 提示框放在对话框内，避开列表的滚动裁剪。
    const tip = element('div', '', 'pr-tip');
    tip.id = 'param-tip';
    tip.setAttribute('role', 'tooltip');
    tip.hidden = true;
    dialog.append(tip);

    // 对靠近边缘的行调整方向，保持完整说明可见。
    function showTip(line, row) {
        const cn = describePlanningParam(row.name);
        tip.replaceChildren(element('strong', cn.title));
        if (cn.path) tip.append(element('div', cn.path));
        if (row.type === 1) tip.append(element('small', 'true 表示是，false 表示否'));
        tip.hidden = false;
        const r = line.getBoundingClientRect();
        const left = Math.max(8, Math.min(r.left + 10, innerWidth - tip.offsetWidth - 8));
        const top = r.top > tip.offsetHeight + 12 ? r.top - tip.offsetHeight - 6 : r.bottom + 6;
        tip.style.left = left + 'px';
        tip.style.top = Math.max(8, Math.min(top, innerHeight - tip.offsetHeight - 8)) + 'px';
    }

    // 滚动、刷新和关闭弹窗时清理悬浮说明。
    function hideTip() {
        tip.hidden = true;
    }
    list.addEventListener('scroll', hideTip);
    dialog.addEventListener('scroll', hideTip);
    dialog.addEventListener('close', hideTip);
    window.addEventListener('resize', hideTip);

    // 布尔量使用下拉框，数组按 JSON 编辑，长文本允许展开。
    function renderRow(row) {
        const line = element('div', '', 'pr-line');
        const info = element('div', '', 'pr-info');
        const split = row.name.lastIndexOf('.') + 1;
        info.append(element('span', row.name.slice(0, split)), element('b', row.name.slice(split)));
        if (row.hint) info.append(element('small', row.hint));
        const editor = document.createElement(row.type === 1 ? 'select' : row.type >= 4 ? 'textarea' : 'input');
        if (row.type === 1) editor.append(new Option('true'), new Option('false'));
        if (editor.tagName === 'TEXTAREA') editor.rows = 1;
        editor.value = row.value;
        editor.setAttribute('aria-description', describePlanningParam(row.name).search);
        line.onpointerenter = () => showTip(line, row);
        line.onpointerleave = hideTip;
        editor.onfocus = () => showTip(line, row);
        editor.onblur = hideTip;
        editor.onpointerdown = hideTip;
        info.onclick = () => showTip(line, row);
        editor.setAttribute('aria-label', row.name);
        editor.disabled = row.readonly;
        const button = element('button', row.readonly ? '只读' : '应用');
        button.disabled = true;
        editor.oninput = () => { button.disabled = row.readonly || editor.value === row.value; };
        button.onclick = () => apply(row, editor.value, line);
        line.append(info, element('code', types[row.type]), editor, button);
        return line;
    }

    // 按一级命名空间以及关键词筛选全部已读参数。
    function render() {
        hideTip();
        const words = query.value.toLowerCase().trim().split(/\s+/);
        const matches = rows.filter(row =>
            words.every(word => (row.name + ' ' + row.hint + ' ' + row.zh).toLowerCase().includes(word)));
        const shown = matches.filter(row => !group.value || groupKey(row.name) === group.value);
        get('count').textContent = shown.length + ' / ' + rows.length;
        list.replaceChildren(...shown.map(renderRow));
        if (!shown.length && rows.length) {
            if (matches.length) {
                const all = element('button', '在全部分组中查看 ' + matches.length + ' 个匹配项');
                all.onclick = () => {
                    group.value = '';
                    render();
                };
                list.append(element('p', '当前分组 ' + group.value + ' 中没有匹配项。'), all);
            } else {
                list.append(element('p', '当前范围没有匹配项，请更换关键词。'));
            }
        }
        list.scrollTop = 0;
    }

    // 仅在切换节点或手动刷新时拉取，避免地图刷新覆盖正在编辑的值。
    async function load(reset) {
        if (busy || !node.value) return;
        hideTip();
        lock(true);
        const prev = reset ? '' : group.value;
        if (reset) query.value = '';
        rows = [];
        list.replaceChildren();
        get('count').textContent = '';
        get('path').textContent = targetId() + (moduleName ? '  /  ' + moduleName : '');
        if (moduleName.startsWith('lane_change_')) get('path').textContent += ' · lane_change 参数左右共用';
        group.replaceChildren(new Option('全部分组', ''));
        status('读取 ROS 参数中…');
        try {
            rows = (await request({action:'list'})).rows;
            if (moduleName) {
                const keys = scopes[moduleName] || [moduleName];
                rows = rows.filter(row => keys.includes(row.name.split('.')[0]));
            }
            for (const row of rows) row.zh = describePlanningParam(row.name).search;
            const counts = new Map();
            for (const row of rows) {
                const key = groupKey(row.name);
                counts.set(key, (counts.get(key) || 0) + 1);
            }
            for (const [key, count] of counts) group.add(new Option(key + ' · ' + count, key));
            if (counts.has(prev)) group.value = prev;
            render();
            status(rows.length ? '读取于 ' + new Date().toLocaleTimeString() + ' · 数组使用 JSON 格式' : '当前范围没有已声明参数');
        } catch (err) {
            status(err.message, true);
        } finally {
            lock(false);
        }
    }

    // 下拉菜单按实际注册的插件展开，ROS 请求仍发给所属规划节点。
    function discover() {
        node.replaceChildren();
        const available = state.nodes.filter(n => n.id.startsWith('/planning/') &&
            n.kind === 'module' && n.parameter_service !== false);
        for (const [kind, title, planner] of pluginPanels) {
            const target = available.find(n => n.name === planner);
            if (!target) continue;
            const section = document.createElement('optgroup');
            section.label = kind + ' · ' + title;
            section.append(new Option(kind + ' · 全部参数', target.id));
            const plugins = kind === 'BPP' ? pathPlugins(target) : speedPlugins(target, kind);
            for (const {name} of plugins) {
                const title = (pluginLabels[name] || name) + ' · ' + name;
                section.append(new Option(title, target.id + '#' + name));
            }
            node.append(section);
        }
        const other = document.createElement('optgroup');
        other.label = '其他规划节点';
        for (const target of available) {
            if (!labels[target.name]) other.append(new Option(target.name, target.id));
        }
        if (other.children.length) node.append(other);
    }

    // 选择器中的插件标识只用于本地过滤，不能作为 ROS 节点名称。
    function targetId() {
        return node.value.split('#')[0];
    }

    // 手动切换分组时展示该组全部参数，避免上一次搜索遮住结果。
    group.onchange = () => {
        query.value = '';
        render();
    };
    query.oninput = render;
    get('refresh').onclick = () => load(false);
    node.onchange = () => {
        moduleName = node.value.split('#')[1] || '';
        get('title').textContent = moduleName ? (pluginLabels[moduleName] || moduleName) + ' · 参数' : '规划参数';
        load(true);
    };
    // 每次打开时重新读取指定节点，避免复用上一个弹窗的参数。
    async function openPanel(planner, name = '') {
        if (busy || dialog.open) return;
        discover();
        moduleName = name;
        const target = state.nodes.find(n => n.name === planner);
        node.value = target ? target.id + (name ? '#' + name : '') : (planner ? '' : node.options[0]?.value || '');
        node.hidden = Boolean(name);
        dialog.classList.toggle('scoped', Boolean(name));
        get('title').textContent = name ? (pluginLabels[name] || name) + ' · 参数' : '规划参数';
        dialog.showModal();
        if (!node.value) {
            list.replaceChildren();
            get('count').textContent = get('path').textContent = '';
            status('等待规划节点，请关闭后重试', true);
            return;
        }
        await load(true);
        if (dialog.open) query.focus();
    }

    get('all').onclick = () => openPanel('');
    get('close').onclick = () => dialog.close();
    dialog.oncancel = event => {
        if (busy && rows.length) event.preventDefault();
    };
    document.getElementById('plugin-board').addEventListener('click', event => {
        const button = event.target.closest('[data-planner]');
        if (button) openPanel(button.dataset.planner, button.dataset.module);
    });
})();

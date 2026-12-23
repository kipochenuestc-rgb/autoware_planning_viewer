// 本地中文词表。完整字段优先，未知缩写保留原文，不猜测量纲。
const describePlanningParam = (() => {
    const terms = new Map();
    const vocabulary = `
x X轴方向
y Y轴方向
z Z轴方向
voxel_grid_filter 体素网格滤波
goal_planner 终点停车
goal_search 停车位置搜索
path_safety_check 路径安全检查
target_filtering 目标筛选
object_types_to_check 参与检查的目标类型
object_lane_configuration 参与检查的车道范围
object_recognition 目标识别
pull_over 靠边停车
obstacle_stop 障碍物停车
obstacle_filtering 障碍物筛选
pointcloud_preprocessing 点云预处理
pointcloud_segmentation 点云分割
stop_planning 停车规划
occupancy_grid 占据栅格
avoidance 静态绕障
avoidance_by_lane_change 变道绕障
side_shift 横向偏移
start_planner 起步规划
lane_change 变道
lane_change_left 左变道
lane_change_right 右变道
bidirectional_traffic 双向通行
traffic_light 交通信号灯
no_stopping_area 禁停区
blind_spot 盲区
out_of_lane 驶出车道
dynamic_obstacle_stop 动态障碍物停车
obstacle_slow_down 障碍物减速
obstacle_cruise 障碍物跟车
road_user_stop 道路使用者停车
boundary_departure_prevention 道路边界防越界
run_out 突然闯入
dynamic_expansion 可行驶区域动态扩展
freespace_parking 自由空间泊车
parallel_parking 平行泊车
shift_parking 横移泊车
ego_predicted_path 自车预测路径
vehicle_circles 车辆包络圆
rss_params RSS安全距离参数
qos_overrides 服务质量设置
/parameter_events 参数事件
planning_hz 规划频率（赫兹）
wheel_base 轴距
wheel_tread 轮距
wheel_radius 车轮半径
wheel_width 车轮宽度
front_overhang 前悬长度
rear_overhang 后悬长度
left_overhang 左侧外伸量
right_overhang 右侧外伸量
use_sim_time 使用仿真时钟
is_simulation 是否为仿真模式
launch_modules 启动时加载的插件列表
enable_rtc 启用实时协作审批接口（RTC）
enable_simultaneous_execution_as_approved_module 允许作为已批准模块与其他模块同时运行
enable_simultaneous_execution_as_candidate_module 允许作为候选模块与其他模块同时运行
safety_check_time_horizon 安全检查的预测时长（秒）
safety_check_time_resolution 安全检查的时间采样间隔（秒）
check_all_predicted_path 检查目标的所有预测路径
use_all_predicted_path 使用目标的全部预测路径
use_predicted_path_outside_lanelet 使用车道区段外的预测路径
ignore_object_velocity_threshold 忽略目标的速度阈值
include_opposite_lane 将对向车道纳入检查范围
invert_opposite_lane 反转对向车道的参考方向
th_offset_from_centerline 停放车辆判定的车道中心线横向偏移阈值（米）
th_stopped_time 判定车辆已停稳所需的持续时间（秒）
th_stopped_velocity 判定车辆静止的速度阈值（米/秒）
th_arrived_distance 判定到达目标的距离阈值（米）
center_line_path_interval 中心线路径的采样间距（米）
forward_path_length 前向路径长度（米）
backward_path_length 后向路径长度（米）
object_check_forward_distance 自车前方的目标检查距离（米）
object_check_backward_distance 自车后方的目标检查距离（米）
time_horizon_for_front_object 前方目标的预测时长（秒）
time_horizon_for_rear_object 后方目标的预测时长（秒）
collision_check_yaw_diff_threshold 碰撞检查的航向角差阈值
hysteresis_factor_expand_rate 安全检查的滞回放大系数
keep_unsafe_time 保持不安全判定的时间（秒）
rear_vehicle_reaction_time 后车反应时间（秒）
rear_vehicle_safety_time_margin 后车安全时间余量（秒）
longitudinal_velocity_delta_time 计算纵向速度变化的时间间隔
lateral_distance_max_threshold 横向距离上限
longitudinal_distance_min_threshold 纵向距离下限
goal_priority 停车目标的优先级规则
prioritize_goals_before_objects 优先选择障碍物前的停车位置
parking_policy 停车侧选择策略
forward_goal_search_length 向前搜索停车位置的距离（米）
backward_goal_search_length 向后搜索停车位置的距离（米）
goal_search_interval 候选停车位置的采样间距（米）
time_horizon 预测时长
time_resolution 时间分辨率
min_cluster_size 聚类最小点数
max_cluster_size 聚类最大点数
cluster_tolerance 点云聚类距离容差
max_compensation_time 目标丢失后的最长补偿时间
th_moving_speed 判断目标运动的速度阈值
th_moving_time 判断目标运动的时间阈值
publish_debug_marker 发布调试可视化标记
enable_safety_check 启用安全检查
behavior_output_path_interval 行为规划输出路径的采样间距
ego_nearest_dist_threshold 自车最近点搜索的距离阈值
ego_nearest_yaw_threshold 自车最近点搜索的航向角阈值
delay_until_departure 起步前延迟时间
`;
    for (const line of vocabulary.trim().split('\n')) {
        const [key, value] = line.split(' ');
        terms.set(key, value);
    }

    const words = `
abandon放弃 abnormal异常 abnormality异常 abs绝对值 acc加速度 accel加速度 acceleration加速度 accelerations加速度 action动作 activate激活 activation激活 adapt自适应 additional附加 adjacent相邻 adjusted调整后 after之后 against相对 ahead前方 algorithm算法 all全部 allow允许 allowed允许 already已 amber黄灯 ambiguous模糊 and与 angle角度 angles角度 animal动物 approaching接近 approval批准 approved已批准 approximate近似 arc弧线 area区域 areas区域 around周围 arrival到达 arrived到达 arrives到达 arrow箭头 as作为 assigned指定 association关联 assumed假定 astar星形搜索 at在 attention关注 auto自动 autonomous自动驾驶 average平均 avoid避开 avoidance绕障 aware感知
back后方 backward后向 band带 base基准 based基于 bbox包围框 before之前 behavior行为 behaviors行为 behind后方 between之间 beyond超出 bezier贝塞尔 bicycle自行车 bidirectional双向 bike自行车 blind盲区 blinker转向灯 blocking阻塞 border边缘 bottom底部 bound边界 boundary边界 box框 brake制动 braking制动 buf缓冲 buffer缓冲 bump减速带 bus公交车 by按
calculate计算 calculation计算 cancel取消 candidate候选 cannot无法 car小汽车 cast投射 center中心 centerline中心线 change变化 changing改变 check检查 checker检查器 circle圆 circles圆 clamp限幅 classification分类 clear清除 clearance净距 close近距离 closest最近 clothoid回旋线 cluster点簇 clustering聚类 cog重心 collision碰撞 collisions碰撞 common通用 compensation补偿 condition条件 conditions条件 confidence置信度 configs配置 configuration配置 connection连接 conservative保守 console控制台 consider考虑 constant恒定 constraint约束 constraints约束 controller控制器 convergence收敛 correct校正 cost代价 costmap代价地图 count计数 course航线 cover覆盖 creep蠕行 critical临界 crop裁剪 cross交叉 crossing横穿 crosswalk人行横道 cruise巡航 current当前 curvature曲率 curve弯道 cusp尖点 custom自定义 cut截断 cutoff截止 cyclic周期
dangerous危险 data数据 dead死区 debounce防抖 debug调试 decel减速度 deceleration减速度 decide决定 decision决策 decisions决策 decimate抽稀 decrease减小 default默认 deg度 delay延迟 delta变化量 denoise降噪 dense密集 departure驶离 depth深度 detect检测 detected已检测 detection检测 deviation偏差 diag诊断 diagnostic诊断 diff差值 direct直接 direction方向 disable禁用 display显示 dist距离 distance距离 divide划分 down向下 downsample降采样 drivable可行驶 ds距离步长 dt时间步长 durability持久性策略 duration持续时间 during期间 dynamic动态
effective有效 efficient高效 ego自车 elastic弹性 enable启用 enabled已启用 end结束 engage接管 enter进入 entire整个 entry入口 envelop包络 envelope包络 eps容差 error误差 estimated估计 estimation估算 euclidean欧氏距离 evaluate评估 evaluation评估 exclude排除 exclusion排除 execute执行 execution执行 exit出口 expand扩展 expansion扩展 expected预期 extended扩展 external外部 extra额外 extract提取
factor系数 filter滤波 filtering筛选 finish完成 first首个 fitting拟合 fix固定 fixed固定 fixing固定 footprint占地轮廓 footprints占地轮廓 for用于 force强制 forward前向 found已找到 fqn全限定名 frame坐标系 free自由 freespace自由空间 from来自 front前方 fully完全 function函数 gain增益 generation生成 geometric几何 goal目标点 goals目标点 grad梯度 gradient梯度 green绿灯 grid栅格 handling处理 hard硬约束 hatched斜线标记 hazard危险警示 heading航向 height高度 heuristic启发式 high高 highest最高 history历史 hold保持 horizon预测时域 hysteresis滞回 hz赫兹
ideal理想 idling空闲 if如果 ignore忽略 immediately立即 in内 include包含 incoming来向 indicator指示灯 inf无穷大 info信息 informed知情 initial初始 inner内侧 input输入 insert插入 insertion插入 inside内部 integral积分 intention意图 interpolation插值 intersection交叉口 interval间隔 invert反转 is是否 iteration迭代 jerk加加速度 joint联合 judge判断 kd微分增益 keep保持 kernel核 ki积分增益 kinematics运动学 kmph千米每小时 kp比例增益
label标签 labels标签 lamp灯 lane车道 lanelet车道区段 lanelets车道区段 lanes车道 last上次 lat横向 latacc横向加速度 latency延迟 lateral横向 launch启动 left左 length长度 lidar激光雷达 light灯 lim限制 limit限制 limits限制 line线 linestring折线 list列表 lon纵向 longitudinal纵向 lookahead前视 low低 lpf低通滤波
m米 manual手动 map地图 margin余量 margins余量 marker标记 max最大 maximum最大 message消息 method方法 metric指标 metrics指标 mild缓和 min最小 minimum最小 mode模式 model模型 module模块 modules模块 monolithic整体式 motorcycle摩托车 moving移动 mps米每秒 mps2米每二次方秒 mps3米每三次方秒 multi多 near附近 nearest最近 negative负向 neighbor邻近 new新 no无 nominal标称 non非 norm范数 normal常规 normalized归一化 not不 num数量
obj目标 object目标 objects目标 observation观测 obstacle障碍物 obstacles障碍物 obstruction遮挡 occluded被遮挡 occlusion遮挡 occupancy占据 occupied已占用 of的 off偏离 offset偏移量 on上 oncoming迎面来车 only仅 opposing对向 opposite对向 optimization优化 option选项 order顺序 other其他 out外 outer外侧 output输出 outside外部 over超过 overhang悬伸量 overlap重叠 overlapping重叠 override覆盖 overrides覆盖 overshoot超调 overtaking超车
parallel平行 parameters参数 params参数 parked停放 parking停车 parkinglot停车场 partially部分 participants参与者 partition分区 pass通过 passing通过 path路径 paths路径 pedestrian行人 peeking探出 per每 period周期 permanence持续性 persistence持续性 phase阶段 pipeline处理流程 plan规划 planner规划器 planning规划 point点 pointcloud点云 points点 policy策略 polygon多边形 pose位姿 position位置 positions位置 positive正向 possible可能 post后置 pre前置 precision精度 predicted预测 prediction预测 preferred首选 prepare准备 preprocessing预处理 preserved保留 prev上次 prevention防止 previous上次 print打印 prioritize优先 prioritized优先 priority优先级 private私有 processing处理 profile曲线 prohibit禁止 pseudo伪 pub发布 publish发布 publisher发布端 pull驶入 quantize量化 query查询
radius半径 range范围 rate变化率 ratio比率 ray射线 reach到达 reached到达 reaction反应 rear后方 recognition识别 red红灯 reference参考 refine细化 regulation规则 rel相对 relative相对 relax放宽 release释放 reliability可靠性策略 remaining剩余 replan重新规划 request请求 required所需 reroute重新选路 resample重采样 resampling重采样 reset重置 resolution分辨率 response响应 restart重新启动 retention保留 return返回 reuse复用 reverse反向 right右 road道路 roadside路侧 roundabout环岛 run运行 runtime运行时
s秒 safe安全 safety安全 same相同 sampling采样 scale缩放系数 scenario场景 search搜索 sec秒 section区段 segmentation分割 segments分段 semi半 series序列 set设置 shape形状 shift偏移 shiftable可偏移 shifting偏移 shorten缩短 shoulder路肩 show显示 side侧 signal信号 signalling信号 similar相似 sim仿真 simulation仿真 simultaneous同时 size大小 skip跳过 slice切片 slot1槽位一 slot2槽位二 slot3槽位三 slot4槽位四 slots槽位列表 slow慢速 slowdown减速 small小 smooth平滑 smoothing平滑 smoothness平滑度 soft软约束 solutions解 source来源 space空间 span跨度 sparse稀疏 spatial空间 speed速度 spline样条 spot位置 standstill静止 start起始 state状态 static静态 steer转向 steering转向 step步长 steps步数 stop停车 stopline停止线 stopped静止 stopping停车 straight直行 strict严格 stuck受阻 subtypes子类型 successive连续 sudden突然 suppress抑制 suppression抑制 surround周边 swerving转向避让 switching切换 system系统
tags标签 target目标 temporal时间 terminal末端 th阈值 theta角度 thr阈值 thres阈值 threshold阈值 thresholds阈值 time时间 timeout超时 times次数 to至 tolerance容差 top顶部 topic话题 track跟踪 tracking跟踪 traffic交通 trailer挂车 traj轨迹 trajectory轨迹 trajs轨迹 transparency透明度 tread轮距 trigger触发 trim裁剪 trimming裁剪 truck货车 ttc预计碰撞时间 turn转弯 turning转弯 two两个 type类型 types类型
unavoidable无法避开 under低于 uniform均匀 unknown未知类别 unsafe不安全 unstable不稳定 unstoppable无法停车 until直到 update更新 upper上限 upstream上游 use使用 user使用者 validate校验 validation校验 value值 values数值 vehicle车辆 vehicles车辆 vel速度 velocities速度 velocity速度 violation违规 virtual虚拟 visualize可视化 voxel体素 vru弱势交通参与者 wait等待 walk步行 walkway人行道 wall墙 warm热启动 warn警告 wayarea道路区域 waypoint路径点 waypoints路径点 weight权重 weighted加权 weights权重 wheel车轮 wheelbase轴距 when当 while期间 width宽度 window窗口 with包含 without不含 wo不含 worst最差 wrong错误 yaw航向角 yellow黄灯 yield让行 zero零 zone区域
`;
    const lexicon = new Map(words.trim().split(/\s+/).map(pair => pair.match(/^([a-z0-9]+)(.+)$/).slice(1)));
    const targets = {
        current_lane:'当前车道内的目标', left_side_lane:'左侧车道内的目标',
        right_side_lane:'右侧车道内的目标', shoulder_lane:'路肩车道内的目标',
        other_lane:'其他车道内的目标', unknown:'未知类别目标',
        bicycle:'自行车', bus:'公交车', car:'小汽车', truck:'货车',
        trailer:'挂车', motorcycle:'摩托车', pedestrian:'行人'
    };

    // 对常见开关给出具体语义，其他参数按原有层级翻译。
    function translate(key) {
        if (terms.has(key)) return terms.get(key);
        const target = key.startsWith('check_') && targets[key.slice(6)];
        if (target) return '是否将' + target + '纳入本项检查';
        return key.split('_').map(word => lexicon.get(word.toLowerCase()) || word).join('');
    }

    return function describe(name) {
        const parts = name.split('.');
        const key = parts.pop();
        const title = parts.at(-1) === 'voxel_grid_filter' && ['x','y','z'].includes(key)
            ? translate(key) + '的体素尺寸' : translate(key);
        const path = parts.map(translate).join(' › ');
        return {title, path, search: title + ' ' + path};
    };
})();

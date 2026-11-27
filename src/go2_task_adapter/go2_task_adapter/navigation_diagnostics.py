"""Correlate supported Nav2 diagnostics with the current task goal."""


def failure_message(logger, message):
    if logger == 'planner_server' and 'failed to plan calculation' in message:
        for markers, explanation in (
            (('start_footprint_bridges_blocked', 'start_bridge_blocked'),
             '当前位置接入可通行地面的连接段被判定为碰撞'),
            (('goal_orientation_footprint_collision', 'rectangular-footprint-safe goal'),
             '目标附近没有能按指定朝向安全停下的位置'),
            (('no_support_xy', 'support_outside_height_window', 'no safe ground surface',
              'has not received a point-cloud map', 'start support has no observed height'),
             '起点或目标附近缺少符合高度条件的地面支撑'),
            (('search_time_limit', 'search_node_limit', 'alternate_start_time_limit'),
             '搜索达到时间或节点上限'),
            (('no ground-connected route', 'ground_disconnected', 'no traversable goal option'),
             '当前地形和障碍条件下找不到连通路径'),
            (('Known-map navigation gate is not ready', 'Fixed-map input is not verified'),
             '定位或离线地图身份尚未就绪'),
            (('Global live obstacle map is not ready',),
             '实时障碍数据不可用'),
            (('Cannot safely reconnect planned route', 'Latest map rejected planned'),
             '规划完成时的当前位置或地图已变化，无法安全接入路径'),
        ):
            if any(marker in message for marker in markers):
                return '全局规划：' + explanation
        return '全局规划器拒绝了路径请求'

    if logger == 'bt_navigator_navigate_to_pose_rclcpp_node':
        if 'validation_rpc_timeout' in message:
            return '地形路径检查：服务响应超时，跟踪已暂停'
        if 'validation_rpc_error' in message:
            return '地形路径检查：服务调用失败'
        if ('Terrain geometry repeatedly invalid' in message or
                'Cannot resume terrain path' in message):
            if 'local_detour_timeout' in message:
                return '路径检查：局部绕行后未能在时限内接回路径'
            if 'current_footprint_collision' in message:
                return '路径检查：机器人当前轮廓被判定与障碍重叠'
            if 'footprint_collision' in message:
                return '路径检查：沿路线行走时矩形轮廓被判定会碰撞'
        if 'Terrain validation unavailable' in message:
            for marker, explanation in (
                ('localization', '定位未就绪'),
                ('obstacle', '障碍数据不可用或已过期'),
                ('transform', '缺少可用的坐标变换'),
                ('map', '地图未就绪'),
            ):
                if marker in message:
                    return '地形路径检查：' + explanation
            return '地形路径检查：当前输入不可用'

    if logger == 'controller_server':
        for marker, explanation in (
            ('WorkAlign: local footprint sweep blocked', '精对准期间，轮廓扫过的区域有障碍或未确认安全'),
            ('WorkAlign: localization changed', '精对准过程中定位发生变化'),
            ('WorkAlign: target transform unavailable', '精对准目标变换不可用'),
            ('WorkAlign: lateral error', '横向误差过大，需要重新接近'),
            ('WorkAlign: overshot target', '已越过作业点，需要重新从正向接近'),
            ('WorkAlign: entry heading', '进入作业点时朝向偏差过大'),
            ('WorkAlign: alignment budget exhausted', '精对准达到时间或脉冲次数上限'),
            ('Failed to make progress', '在规定时间内没有足够的行进或转向进展'),
            ('Controller patience exceeded', '持续无法生成可执行速度，超过控制等待时限'),
            ('Optimizer fail to compute path', 'MPPI 未能算出有效的局部轨迹'),
            ('No valid trajectories', '没有通过检查的局部轨迹'),
            ('Failed to obtain robot pose', '取不到当前机器人位姿'),
        ):
            if marker in message:
                return '局部控制：' + explanation
        lowered = message.lower()
        if 'transform' in lowered and any(
                word in lowered for word in ('failed', 'error', 'extrapolat', 'timeout')):
            return '局部控制：坐标变换失败或时间不匹配'
    return ''


class NavigationDiagnostics:
    def __init__(self, token, goal_id, started_ns):
        self.token, self.goal_id = token, goal_id
        self.owned = False
        self.superseded = False
        self.owner_stamp_ns = -1
        self.event_ns = started_ns
        self.message = ''

    def update_owner(self, goal_id, stamp_ns):
        if stamp_ns < self.owner_stamp_ns:
            return
        self.owner_stamp_ns = stamp_ns
        if goal_id == self.goal_id:
            self.owned = True
        elif self.owned:
            self.superseded = True

    def observe(self, logger, level, message, stamp_ns):
        if self.superseded or stamp_ns < self.event_ns:
            return
        if logger == 'controller_server' and (
                message.startswith('Received a goal, begin computing control effort') or
                message.startswith('Passing new path to controller')):
            self.message = ''
            self.event_ns = stamp_ns
        elif level >= 30:
            explanation = failure_message(logger, message)
            if explanation:
                self.message = explanation
                self.event_ns = stamp_ns

    def result(self, token):
        if self.token == token and self.owned and not self.superseded:
            return self.message
        return ''

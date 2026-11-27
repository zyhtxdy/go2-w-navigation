"""任务入口独有的控制权和姿态执行逻辑；不引用导航算法，也不直接发消息。"""
import json
import math
from pathlib import Path
import uuid


API_BALANCE_STAND = 1002
API_STAND_UP = 1004
API_STAND_DOWN = 1005
API_RECOVERY_STAND = 1006
POSTURE_APIS = {API_BALANCE_STAND, API_STAND_UP, API_STAND_DOWN, API_RECOVERY_STAND}


def posture_for_mode(mode):
    # Go2W 参考工作空间的模式映射；7 是阻尼，不把它冒充已物理趴下。
    if mode in (0, 1, 3):
        return 'standing'
    if mode == 5:
        return 'lying'
    if mode in (6, 8):
        return 'changing'
    return 'unknown'


class PostureFeedback:
    """姿态专用稳定证据；不把模式 5 的失真平移速度当作导航停稳证据。"""
    def __init__(self):
        self.sequence = -1
        self.mode = None
        self.received_at = -math.inf
        self.since = None

    def update(self, mode, sequence, now, gyroscope, yaw_speed):
        values = tuple(gyroscope) + (yaw_speed,)
        quiet = (len(values) == 4 and all(math.isfinite(v) for v in values) and
                 math.sqrt(sum(v*v for v in values[:3])) < .10 and abs(yaw_speed) < .035)
        consecutive = (sequence > self.sequence and 0 <= now - self.received_at < .6 and
                       mode == self.mode)
        self.since = ((self.since if consecutive and self.since is not None else now)
                      if quiet and sequence > self.sequence and mode in (0, 1, 3, 5) else None)
        self.sequence, self.mode, self.received_at = sequence, mode, now

    def settled(self, now):
        return (self.since is not None and 0 <= now - self.received_at < .6 and
                now - self.since >= .4)


def posture_can_start(sample):
    # 仅明确趴下的模式允许使用姿态证据替代平移速度；站立时仍须严格停稳。
    return (sample.get('still') is True or
            (sample.get('mode') == 5 and sample.get('posture_settled') is True))


class PostureRun:
    """每个步骤等新鲜模式反馈；锁定站高未完成就不发送趴下。"""
    def __init__(self, target, mode, sequence, now):
        self.target, self.started = target, now
        self.baseline = self.sent_sequence = sequence
        self.sent_at = None
        self.status, self.reason = 'running', ''
        if target == 'stand':
            if mode in (0, 1, 3):
                self.steps = []
            elif mode == 6:
                self.steps = [(API_BALANCE_STAND, {0, 1}, 15.)]
            elif mode in (5, 7):
                self.steps = [(API_RECOVERY_STAND, {0, 1}, 15.)]
            else:
                self.steps = []
                self.status, self.reason = 'failed', '当前运动模式不允许恢复站立'
        elif target == 'lie':
            if mode == 5:
                self.steps = []
            elif mode == 6:
                self.steps = [(API_STAND_DOWN, {5}, 15.)]
            elif mode in (0, 1, 3):
                self.steps = [(API_STAND_UP, {6}, 4.), (API_STAND_DOWN, {5}, 15.)]
            else:
                self.steps = []
                self.status, self.reason = 'failed', '当前运动模式不允许趴下'
        else:
            self.steps = []
            self.status, self.reason = 'failed', '未知姿态目标'

    def tick(self, now, mode, sequence, fresh):
        if self.status != 'running':
            return None
        if not fresh:
            self.status, self.reason = 'failed', '运动状态反馈过期，停止后续姿态步骤'
            return None
        if not self.steps:
            if sequence > self.baseline:
                expected = {0, 1, 3} if self.target == 'stand' else {5}
                self.status = 'succeeded' if mode in expected else 'failed'
                if self.status == 'failed':
                    self.reason = '等待确认期间姿态发生变化'
            return None
        api, finished, timeout = self.steps[0]
        if self.sent_at is not None and sequence > self.sent_sequence and mode in finished:
            self.steps.pop(0)
            self.sent_at = None
            if not self.steps:
                self.status = 'succeeded'
            return None
        if self.sent_at is not None and now - self.sent_at > timeout:
            self.status, self.reason = 'failed', f'姿态步骤 {api} 未获得完成反馈'
            return None
        if self.sent_at is None:
            self.sent_at, self.sent_sequence = now, sequence
            return api
        return None


class ControlAuthority:
    """交接有明确请求编号；完成、撤销均锁存，重复请求不会重做动作。"""
    def __init__(self, state_file='', quiet_s=1.):
        self.state_file = Path(state_file) if state_file else None
        self.owner, self.source = 'autonomy', None
        if self.state_file is not None and self.state_file.exists():
            record = json.loads(self.state_file.read_text())
            if record.get('owner') not in ('autonomy', 'manual'):
                raise ValueError('控制权持久记录损坏，拒绝自动恢复自主输出')
            self.owner = record['owner']
            self.source = record.get('source') if self.owner == 'manual' else None
            if self.source not in (None, 'sdk', 'remote'):
                raise ValueError('控制权来源记录损坏')
        self.ticket = uuid.uuid4().hex
        self.remote_at = -math.inf
        self.remote_active = False
        self.remote_quiet_s = quiet_s
        self.current = None
        self.ledger = {}
        self.result = None
        self.manual_fenced = self.owner == 'manual'  # 重启后先重新确认接管，不恢复旧按键。
        self.runner = None

    def _persist(self):
        if self.state_file is None:
            return
        self.state_file.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.state_file.with_name(self.state_file.name + '.' + uuid.uuid4().hex + '.tmp')
        try:
            temporary.write_text(json.dumps(dict(owner=self.owner, source=self.source)))
            temporary.replace(self.state_file)
        finally:
            temporary.unlink(missing_ok=True)

    def _finish(self, status, reason='', sequence=0):
        if self.current is None:
            return
        self.current.update(status=status, reason=reason, evidence_sequence=sequence)
        self.result = dict(self.current)
        self.ledger[self.current['request_id']] = dict(self.current)
        if status in ('succeeded', 'failed', 'canceled'):
            self.current = None
            self.runner = None

    def _waiting(self, reason):
        if self.current is not None and self.current['reason'] != reason:
            self.current['reason'] = reason
            self.result = dict(self.current)

    def request(self, request_id, action, target, sample, now):
        digest = (action, target)
        if request_id in self.ledger:
            old = self.ledger[request_id]
            if old['digest'] != digest:
                return False
            self.result = dict(old)
            return True
        if self.current is not None:
            if self.current['request_id'] == request_id:
                return self.current['digest'] == digest
            return False
        self.current = dict(request_id=request_id, action=action, target=target, digest=digest,
                            status='running', reason='', start=now,
                            sample_start=sample['sequence'], evidence_sequence=None)
        self.result = dict(self.current)
        if action == 'takeover':
            if self.owner == 'manual' and self.source == 'remote':
                self._finish('failed', '实体遥控器持权，先松开遥控器并交回')
            else:
                self.manual_fenced = True
        elif action == 'handback':
            self.manual_fenced = True
        elif action == 'posture':
            if self.owner != 'autonomy':
                self._finish('failed', '人工持权期间不能执行自主姿态动作')
            elif not sample['fresh']:
                self._finish('failed', '没有新鲜的本体运动状态')
        elif action == 'cancel':
            self._finish('succeeded', sequence=sample['sequence'])
        else:
            self._finish('failed', '未知控制权操作')
        return True

    def cancel(self, request_id, reason='操作被撤销'):
        if self.current is not None and self.current['request_id'] == request_id:
            self._finish('canceled', reason)
            # 已经交出去的控制权不因取消而自动收回；旧票据永久作废。
            self.ticket = uuid.uuid4().hex
            self.manual_fenced = self.owner == 'manual'
        elif request_id not in self.ledger:
            self.ledger[request_id] = dict(request_id=request_id, action='canceled', target=None,
                digest=('canceled', None), status='canceled', reason=reason, evidence_sequence=None)
            self.result = dict(self.ledger[request_id])
        else:
            self.result = dict(self.ledger[request_id])

    def remote(self, active, now):
        self.remote_active = bool(active)
        if not active:
            return False
        self.remote_at = now
        changed = self.owner != 'manual' or self.source != 'remote'
        if changed:
            if self.current is not None:
                self._finish('failed', '实体遥控器优先接管')
            self.owner, self.source = 'manual', 'remote'
            self.ticket, self.manual_fenced = uuid.uuid4().hex, True
            self._persist()
        return changed

    def fence_sdk(self):
        """本地看门狗停过以后，不允许旧 SDK 按住在链路恢复时自行复活。"""
        if self.owner == 'manual' and self.source == 'sdk' and not self.manual_fenced:
            self.ticket, self.manual_fenced = uuid.uuid4().hex, True

    def tick(self, now, sample, autonomous_silent, manual_silent):
        if self.current is None:
            return None
        op = self.current
        if now - op['start'] > (25. if op['action'] == 'posture' else 5.):
            self._finish('failed', '交接或姿态操作等待反馈超时')
            return None
        if op['action'] == 'posture' and self.runner is not None:
            api = self.runner.tick(now, sample['mode'], sample['sequence'], sample['fresh'])
            if self.runner.status != 'running':
                self._finish(self.runner.status, self.runner.reason, sample['sequence'])
            return api
        settled = posture_can_start(sample) if op['action'] == 'posture' else sample['still']
        if not sample['fresh'] or not settled or sample['sequence'] <= op['sample_start']:
            self._waiting('等待新鲜本体反馈确认停稳')
            return None
        if not autonomous_silent or not manual_silent:
            self._waiting('等待自主与网页运动输出静默')
            return None
        if op['action'] == 'takeover' and autonomous_silent and manual_silent:
            self.owner, self.source = 'manual', 'sdk'
            self.ticket, self.manual_fenced = uuid.uuid4().hex, False
            self._persist()
            self._finish('succeeded', sequence=sample['sequence'])
        elif op['action'] == 'handback' and autonomous_silent and manual_silent:
            if self.source == 'remote' and (self.remote_active or now - self.remote_at < self.remote_quiet_s):
                self._waiting('等待实体遥控器回零并保持安静')
                return None
            self.owner, self.source = 'autonomy', None
            self.ticket, self.manual_fenced = uuid.uuid4().hex, True
            self._persist()
            self._finish('succeeded', sequence=sample['sequence'])
        elif op['action'] == 'posture' and autonomous_silent and manual_silent:
            self.runner = PostureRun(op['target'], sample['mode'], sample['sequence'], now)
            if self.runner.status == 'failed':
                self._finish('failed', self.runner.reason)
        return None

    @property
    def autonomous_allowed(self):
        return self.owner == 'autonomy' and self.current is None

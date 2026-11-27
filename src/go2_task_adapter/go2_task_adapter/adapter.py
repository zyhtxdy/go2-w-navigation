"""公共契约到本组导航的非阻塞适配；业务状态机仍属于公共服务端。"""
import copy
import hashlib
import json
import math
import threading
import time
import uuid
from dataclasses import replace

from go2_task_adapter.public import contract


TERMINAL = ('succeeded', 'failed', 'canceled')
WORK_APPROACH_DISTANCE = .60


class NavigationAdapter:
    def __init__(self, published_map, backend, clock=time.monotonic, manual_control=True,
                 posture_control=True, work_alignment=True):
        self.map = published_map
        self.backend = backend
        self.clock = clock
        self.manual_control, self.posture_control = manual_control, posture_control
        self.work_alignment = work_alignment
        self.last_manual_source = None
        self.epoch = uuid.uuid4().hex
        self.lock = threading.RLock()
        self.operations = {}
        self.details = {}
        self.prepared = False
        self.options = dict(detour='allow', vx_max=.3)
        self.lease_at = -math.inf
        self.lease_session = None
        self.lease_sequence = -1
        self.active = None
        self.generation = 0
        self.closed = False
        self.latest = None
        self.lease_counter = 0
        self.baseline = None
        self.baseline_guard = None
        self.tick()

    def describe(self):
        return dict(protocol='adapter.v1', adapter_name='Go2W FAST-LIO 地形导航适配器',
            capabilities=dict(motion_reverse=False, regions=False, pause=True, posture=self.posture_control,
                              manual_takeover=self.manual_control, emergency_stop=False),
            limits=dict(vx_default=.3, vx_max=.6),
            safety=dict(lease_s=1., observation_max_age_s=.6, stop_confirm_s=5.,
                        localization_max_age_s=.6))

    def identity(self, sample):
        matched = sample.get('map_matches', False)
        return contract.Identity(adapter_epoch=self.epoch,
            navigation_epoch=sample.get('navigation_epoch'),
            map_epoch=sample.get('map_epoch') if matched else None,
            map_id=self.map.map_id if matched else None)

    def _new(self, kind, args, ctx):
        with self.lock:
            ctx.validate()
            encoded = json.dumps(dict(kind=kind, args=args, ctx=contract.to_dict(ctx)),
                                 sort_keys=True, allow_nan=False)
            digest = hashlib.sha256(encoded.encode()).hexdigest()
            if ctx.op_id in self.operations:
                if self.details[ctx.op_id]['digest'] != digest:
                    self.revoke_local('同一操作编号收到不同内容')
                    self._fail(ctx.op_id, 'NAV_CHECK_FAILED', '操作编号被不同内容重复使用')
                return contract.OpRef(ctx.op_id)
            sample = self.backend.snapshot()
            op = contract.Operation(ctx.op_id, kind, 'queued', self.identity(sample))
            self.operations[ctx.op_id] = op
            self.details[ctx.op_id] = dict(args=copy.deepcopy(args), ctx=ctx, digest=digest,
                start=self.clock(), sample_start=sample['sample_seq'], generation=self.generation,
                posture_sequence_start=sample.get('posture_sequence', -1),
                k=0, passed=[], token=None, stopped=False)
            if self.closed:
                self._fail(ctx.op_id, 'NAV_NOT_UP', '适配器已经关闭')
            elif kind not in ('halt', 'abort'):
                if (self.clock() - self.lease_at >= 1. or ctx.session_id != self.lease_session):
                    self._fail(ctx.op_id, 'NAV_CHECK_FAILED', '公共服务端没有新鲜执行租约')
                elif ctx.expected_identity is not None and ctx.expected_identity != self.identity(sample):
                    code = ('NAV_DIED' if ctx.expected_identity.navigation_epoch != self.identity(sample).navigation_epoch
                            else 'MAP_CHANGED')
                    self._fail(ctx.op_id, code, '导航进程或地图身份已经改变，需要重新准备')
            return contract.OpRef(ctx.op_id)

    def _fail(self, op_id, code, message):
        op = self.operations[op_id]
        op.status, op.reason = 'failed', message
        op.errors = [contract.Problem(code, message=message, source='go2_task_adapter')]
        op.update_seq += 1

    def _done(self, op_id, sample, result=None):
        op = self.operations[op_id]
        op.status = 'succeeded'
        op.identity = self.identity(sample)
        op.result.update(result or {})
        op.evidence_sample_seq = sample['sample_seq']
        op.update_seq += 1

    def list_maps(self):
        return [copy.deepcopy(self.map.descriptor)]

    def map_image(self, map_id):
        if map_id != self.map.map_id:
            from server.errors import ApiError
            raise ApiError('MAP_ID_MISMATCH')
        return dict(map_id=map_id, content_digest=self.map.descriptor.content_digest, png=self.map.png)

    def prepare_begin(self, request, ctx):
        request.validate()
        return self._new('prepare', contract.to_dict(request), ctx)

    def validate_task_begin(self, map_id, stops, regions, ctx):
        return self._new('validate_task', dict(map_id=map_id,
            stops=[contract.to_dict(s) for s in stops], regions=regions), ctx)

    def recheck_begin(self, map_id, stops, regions, ctx):
        return self._new('recheck', dict(map_id=map_id,
            stops=[contract.to_dict(s) for s in stops], regions=regions), ctx)

    def regions_begin(self, map_id, regions, ctx):
        return self._new('regions', dict(map_id=map_id, regions=regions), ctx)

    def drive_begin(self, stops, vx_max, ctx):
        return self._new('drive', dict(stops=[contract.to_dict(s) for s in stops], vx_max=vx_max), ctx)

    def halt_begin(self, cause, ctx):
        with self.lock:
            self._stop_motion()
            return self._new('halt', dict(cause=cause), ctx)

    def abort(self, op_id, ctx):
        with self.lock:
            self._stop_motion()
            old = self.operations.get(op_id)
            if old is not None and old.status not in TERMINAL:
                old.status = 'canceled'
                old.update_seq += 1
            return self._new('abort', dict(target=op_id), ctx)

    def posture_begin(self, target, ctx):
        with self.lock:
            self._stop_motion()
            self.prepared, self.baseline = False, None
            return self._new('posture', dict(target=target), ctx)

    def takeover_begin(self, ctx):
        with self.lock:
            self._stop_motion()
            return self._new('takeover', {}, ctx)

    def handback_begin(self, ctx):
        with self.lock:
            self._stop_motion()
            return self._new('handback', {}, ctx)

    def renew_lease(self, session_id, loop_seq):
        with self.lock:
            if self.lease_session not in (None, session_id):
                self.revoke_local('公共服务端会话改变，需要重新准备')
                self.lease_sequence = -1
            if loop_seq > self.lease_sequence:
                self.lease_session, self.lease_sequence = session_id, loop_seq
                self.lease_at = self.clock()

    def _stop_motion(self, cancel_controls=True):
        self.generation += 1
        self.backend.cancel_all()
        if cancel_controls:
            self.backend.cancel_control()
        if self.active is not None:
            op = self.operations[self.active]
            if op.status not in TERMINAL:
                op.status = 'canceled'
                op.update_seq += 1
        self.active = None

    def revoke_local(self, reason):
        with self.lock:
            self._stop_motion()
            self.prepared = False
            self.baseline = None
            # 外壳回调先撤权；排队的准备、目标都不能随后恢复授权。
            for op in self.operations.values():
                if op.status not in TERMINAL and op.kind not in ('halt', 'abort'):
                    self._fail(op.op_id, 'NAV_CHECK_FAILED', reason)
            self.backend.revoke()

    @staticmethod
    def _fresh_still(sample, detail):
        return (sample.get('chassis_still') is True and sample['sample_seq'] > detail['sample_start']
                and sample.get('still_age', sample.get('odom_age', 1e9)) < .6)

    @staticmethod
    def _fresh_posture(sample, detail):
        return (sample.get('guard_fresh') is True and sample.get('body_fresh') is True and
                sample.get('posture_settled') is True and sample.get('posture_age', 1e9) < .6 and
                sample.get('posture_sequence', -1) > detail['posture_sequence_start'] and
                sample['sample_seq'] > detail['sample_start'])

    def _validate(self, op_id, args):
        if args.get('map_id', self.map.map_id) != self.map.map_id:
            self._fail(op_id, 'MAP_NOT_FOUND', '本入口只提供启动时加载的这一张地图')
            return False
        if args.get('regions'):
            self._fail(op_id, 'UNSUPPORTED', '本版尚未接入任务区域，不能只画出区域却不限制路线')
            return False
        for item in args.get('stops', []):
            stop = contract.Stop.from_dict(item)
            if stop.approach == 'reverse':
                self._fail(op_id, 'UNSUPPORTED', '当前导航参数禁止倒车')
                return False
            code = self.map.validate_stop(stop)
            if code:
                self._fail(op_id, code, '目标地图内容检查未通过：' + code)
                return False
            if stop.type == 'work':
                if not self.work_alignment:
                    self._fail(op_id, 'UNSUPPORTED', '作业点精对准需要由网页入口启动 Nav2')
                    return False
                code = self.map.validate_stop(self._work_approach(stop))
                if code:
                    self._fail(op_id, code, '作业点后方 0.60 m 的预停点不可用：' + code)
                    return False
        return True

    @staticmethod
    def _work_approach(stop):
        yaw = math.radians(stop.yaw_deg)
        return replace(stop, x=stop.x - WORK_APPROACH_DISTANCE * math.cos(yaw),
                       y=stop.y - WORK_APPROACH_DISTANCE * math.sin(yaw))

    def tick(self):
        with self.lock:
            now = self.clock()
            sample = self.backend.snapshot()
            if self.clock() - self.lease_at >= 1. and any(
                    op.status not in TERMINAL and op.kind not in ('halt', 'abort')
                    for op in self.operations.values()):
                self.revoke_local('公共服务端租约过期')
            identity = self.identity(sample)
            source = sample.get('manual_source')
            if source == 'remote' and self.last_manual_source != 'remote':
                self._stop_motion(cancel_controls=False)
                # 接管观测可能晚于操作者发出的交回请求；交回仍由独立进程检查遥控器回零。
                self.backend.cancel_control(exclude_actions=('handback',))
            self.last_manual_source = source
            if self.prepared and (identity != self.baseline or not sample['healthy'] or
                                  sample.get('guard_instance') != self.baseline_guard):
                transferring = any(op.kind in ('takeover', 'handback') and op.status not in TERMINAL
                                   for op in self.operations.values())
                if sample.get('control_owner') == 'manual' or transferring:
                    # 人工接管不因定位失效被撤销；只废止旧准备资格，不能抢发自主停车。
                    self.prepared, self.baseline = False, None
                else:
                    if identity.navigation_epoch != self.baseline.navigation_epoch:
                        reason = 'Nav2 动作服务退出、重启或检测到多个发布者'
                    elif identity != self.baseline:
                        reason = '地图身份或定位会话已经改变'
                    elif sample.get('guard_instance') != self.baseline_guard:
                        reason = '独立速度保护进程已经改变'
                    else:
                        reason = sample.get('reason') or '导航状态异常'
                    self.revoke_local('任务已撤权：' + reason)
            for op_id, op in list(self.operations.items()):
                if op.status in TERMINAL:
                    continue
                detail = self.details[op_id]
                args, ctx = detail['args'], detail['ctx']
                if ctx.budget_s is not None and now - detail['start'] >= ctx.budget_s:
                    if op.kind in ('drive', 'posture', 'takeover', 'handback'):
                        self._stop_motion()
                    self._fail(op_id, 'NAV_CHECK_FAILED', '操作超过公共接口给定的时间预算')
                    continue
                if op.kind in ('posture', 'takeover', 'handback'):
                    self._control(op_id, detail, sample)
                elif op.kind in ('validate_task', 'recheck', 'regions'):
                    if self._validate(op_id, args):
                        self._done(op_id, sample, dict(baseline_identity=contract.to_dict(identity)))
                elif op.kind in ('halt', 'abort'):
                    op.status, op.phase = 'running', 'settling'
                    if (self._fresh_still(sample, detail) and sample['execution_revoked'] and
                            sample['output_silenced'] and not self.backend.cancel_pending()):
                        self._done(op_id, sample)
                elif op.kind == 'prepare':
                    if not self._validate(op_id, args):
                        continue
                    if args['near_point'] is not None or args['detour'] != 'allow':
                        self._fail(op_id, 'UNSUPPORTED', '本版使用自动重定位和现有绕行策略；暂不支持位置种子和只等待策略')
                        continue
                    if args['vx_max'] > .6:
                        self._fail(op_id, 'BAD_VALUE', '本版任务速度上限是 0.6 m/s')
                        continue
                    op.status, op.reason = 'running', sample.get('reason', '')
                    if (sample['healthy'] and self._fresh_still(sample, detail) and
                            sample['output_silenced'] and not self.backend.cancel_pending() and
                            sample.get('control_owner', 'autonomy') == 'autonomy'):
                        self.options = dict(detour=args['detour'], vx_max=args['vx_max'])
                        self.prepared, self.baseline = True, identity
                        self.baseline_guard = sample.get('guard_instance')
                        self._done(op_id, sample, dict(baseline_identity=contract.to_dict(identity)))
                elif op.kind == 'drive':
                    self._drive(op_id, detail, sample)
            enabled = self.active is not None and self.prepared and not self.closed
            active_detail = self.details[self.active] if enabled else None
            enabled = enabled and active_detail.get('work_phase') != 'settle'
            self.lease_counter += 1
            self.backend.send_lease(dict(adapter_epoch=self.epoch,
                operation_id=active_detail.get('lease_id', self.active) if enabled else None, enabled=enabled,
                sequence=self.lease_counter, sent_at=now, valid_for=.4,
                server_alive=not self.closed and now - self.lease_at < 1.,
                vx_max=(active_detail['args']['vx_max'] if enabled else self.options['vx_max'])))
            self.latest = self._observation(sample)

    def _control(self, op_id, detail, sample):
        op = self.operations[op_id]
        if ((op.kind == 'posture' and not self.posture_control) or
                (op.kind != 'posture' and not self.manual_control)):
            self._fail(op_id, 'UNSUPPORTED', '部署配置关闭了该控制能力')
            return
        owner, source = sample.get('control_owner', 'unknown'), sample.get('manual_source')
        if op.kind == 'takeover' and source == 'remote':
            self._fail(op_id, 'MANUAL_CONTROL', '实体遥控器正在持权，先交回')
            return
        if op.kind == 'posture' and owner != 'autonomy':
            self._fail(op_id, 'MANUAL_CONTROL', '人工持权时不能执行自主姿态动作')
            return
        op.status, op.phase = 'running', 'settling'
        if detail['token'] is None:
            if not sample.get('guard_fresh') or self.backend.cancel_pending():
                op.reason = '等待独立输出进程和导航撤销确认'
                return
            settled = (self._fresh_still(sample, detail) or
                       (op.kind == 'posture' and sample.get('posture') == 'lying' and
                        self._fresh_posture(sample, detail)))
            if op.kind != 'handback' and not (sample['output_silenced'] and settled):
                op.reason = '等待新鲜停稳证据与自主输出静默'
                return
            detail['token'] = self.backend.control_begin(op.kind, op_id, detail['args'].get('target'))
        state, reason = self.backend.control_result(detail['token'])
        op.reason = reason
        if state in ('failed', 'canceled'):
            self._fail(op_id, 'POSTURE_FAILED' if op.kind == 'posture' else 'STOP_NOT_CONFIRMED',
                       reason or '控制交接未完成')
        elif (state == 'succeeded' and sample['output_silenced'] and
              (self._fresh_still(sample, detail) or
               (op.kind == 'posture' and self._fresh_posture(sample, detail)))):
            if op.kind == 'takeover' and (owner != 'manual' or source != 'sdk'):
                return
            if op.kind == 'handback' and (owner != 'autonomy' or source == 'remote'):
                return
            if op.kind == 'posture':
                expected = 'standing' if detail['args']['target'] == 'stand' else 'lying'
                if sample.get('posture') != expected:
                    return
            self._done(op_id, sample)

    def _drive(self, op_id, d, sample):
        op = self.operations[op_id]
        if sample.get('control_owner', 'autonomy') != 'autonomy':
            self._fail(op_id, 'MANUAL_CONTROL', '人工持权期间禁止自主导航')
            return
        if not self.prepared or not sample['healthy']:
            self._fail(op_id, 'NOT_READY', '需要重新准备并等待定位和导航就绪')
            return
        if d['generation'] != self.generation:
            self._fail(op_id, 'NAV_CHECK_FAILED', '该操作已经撤权')
            return
        if self.active not in (None, op_id):
            self._fail(op_id, 'TASK_ACTIVE', '已有另一段导航在执行')
            return
        if not d.get('validated'):
            if not d['args']['stops'] or not self._validate(op_id, d['args']):
                if op.status != 'failed':
                    self._fail(op_id, 'BAD_VALUE', '行进段不能没有站点')
                return
            # 导出的固定地图在此进程内不可变；目标内容只验一次，不在每拍反复扫描全图。
            d['validated'] = True
        if not 0 < d['args']['vx_max'] <= self.options['vx_max']:
            self._fail(op_id, 'BAD_VALUE', '行进速度超出准备时的限速')
            return
        target = contract.Stop.from_dict(d['args']['stops'][d['k']])
        if d.get('work_phase') == 'settle':
            op.phase = 'settling_before_align'
            if (self._fresh_still(sample, d) and sample['execution_revoked'] and
                    sample['output_silenced'] and not self.backend.cancel_pending()):
                d.update(work_phase='align', lease_id=uuid.uuid4().hex, fine_start=self.clock())
            elif self.clock() - d['settle_start'] >= 5.:
                self._stop_motion()
                self._fail(op_id, 'STOP_NOT_CONFIRMED', '到预停点后未能确认停稳')
            return
        aligning = d.get('work_phase') == 'align'
        if aligning and self.clock() - d['fine_start'] >= 45.:
            self._stop_motion()
            self._fail(op_id, 'FINE_ALIGN_FAILED', '作业点精对准超过时限')
            return
        if d['stopped']:
            op.phase = 'settling'
            if (self._fresh_still(sample, d) and sample['execution_revoked'] and
                    sample['output_silenced'] and not self.backend.cancel_pending()):
                pose = sample.get('pose')
                xy = math.hypot(pose['x'] - target.x, pose['y'] - target.y)
                angle = abs((pose['yaw_deg'] - target.yaw_deg + 180) % 360 - 180)
                if xy > (.05 if target.type == 'work' else .25) or angle > (1. if target.type == 'work' else 15.):
                    self._fail(op_id, 'FINE_ALIGN_FAILED' if aligning else 'NAV_CHECK_FAILED',
                               f'导航报告到达，但实际定位偏差为 {xy:.3f} m / {angle:.2f} 度')
                    return
                self._done(op_id, sample, dict(arrived_index=target.index,
                    passed_indices=list(d['passed']), fine_aligned=target.type == 'work',
                    position_error_m=xy, yaw_error_deg=angle))
            return
        lease_id = d.get('lease_id', op_id)
        if d['token'] is None:
            if self.backend.cancel_pending():
                op.reason = '等待上一段目标撤销确认'
                return
            self.active = op_id
            op.status, op.phase = 'running', 'aligning' if aligning else 'moving'
            # 等独立输出进程确认同一操作授权后才发 Nav2 目标。
            if not self.backend.armed_for(self.epoch, lease_id):
                op.reason = '等待独立输出进程确认任务租约'
                return
            if aligning:
                d['token'] = self.backend.align(target, op_id)
            else:
                d['token'] = self.backend.navigate(
                    self._work_approach(target) if target.type == 'work' else target, op_id)
        elif not self.backend.armed_for(self.epoch, lease_id):
            self._stop_motion()
            self.prepared = False
            self._fail(op_id, 'NAV_CHECK_FAILED', '独立输出进程已经撤销本次操作，不能自动恢复旧目标')
            return
        state, reason = self.backend.navigation_result(d['token'])
        op.result.update(current_index=target.index, passed_indices=list(d['passed']), selected_approach='forward')
        if state in ('failed', 'canceled'):
            self._stop_motion()
            self._fail(op_id, 'FINE_ALIGN_FAILED' if aligning else 'NAV_ABORTED',
                       reason or 'Nav2 拒绝、取消或中止了控制')
        elif state == 'succeeded':
            if target.type == 'work' and not aligning:
                d.update(work_phase='settle', token=None, sample_start=sample['sample_seq'],
                         settle_start=self.clock())
                op.phase, op.reason = 'settling_before_align', '到达预停点，等待停稳'
            elif d['k'] < len(d['args']['stops']) - 1:
                d['passed'].append(target.index)
                d['k'] += 1
                d['token'] = None
                d.pop('work_phase', None)
            else:
                d['stopped'] = True
                d['sample_start'] = sample['sample_seq']
                self.active = None

    def _observation(self, sample):
        ready = self.prepared and sample['healthy']
        pose = sample.get('pose') if sample.get('localized') else None
        out = contract.Observation(identity=self.identity(sample), sample_seq=sample['sample_seq'],
            sample_age_s=sample.get('sample_age', sample.get('odom_age', 1e9)),
            localization=dict(state='tracking' if sample.get('localized') else 'untrusted',
                              trusted=sample.get('localized', False), age_s=sample.get('pose_age', 1e9),
                              reason=sample.get('reason', '')),
            pose=dict(map=pose, map_id=self.map.map_id if sample.get('map_matches') else None,
                      age_s=sample.get('pose_age', 1e9), untrusted_reason='' if pose else sample.get('reason', '')),
            chassis_still=sample.get('chassis_still'), still_age_s=sample.get('still_age', sample.get('odom_age', 1e9)),
            posture=sample.get('posture', 'unknown'), battery_percent=sample.get('battery_percent'),
            execution_revoked=sample['execution_revoked'], output_silenced=sample['output_silenced'],
            control_owner=sample.get('control_owner', 'autonomy' if sample.get('guard_fresh') else 'unknown'),
            manual_source=sample.get('manual_source'),
            motion_lock=dict(locked=False, lock_id=None, reason='', recovery_ready=False),
            health=dict(navigation_alive=sample.get('navigation_alive', False), ready=ready, problems=[]),
            diagnostics=dict(reason=sample.get('reason', ''),
                             physical_commands=sample.get('physical_commands', False),
                             mode='offline_loaded_map', unsupported=['regions', 'reverse']))
        out.validate()
        return out

    def observe(self, now):
        with self.lock:
            return copy.deepcopy(self.latest)

    def poll(self, op_id, now):
        with self.lock:
            if op_id not in self.operations:
                return contract.Operation(op_id, 'halt', 'failed', self.identity(self.backend.snapshot()),
                    errors=[contract.Problem('NAV_CHECK_FAILED', message='操作编号不存在')])
            return copy.deepcopy(self.operations[op_id])

    def close(self):
        with self.lock:
            self.closed = True
            self.revoke_local('任务适配器退出')

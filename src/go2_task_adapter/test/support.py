"""确定性后端替身，不创建 ROS 节点、不发机器狗指令。"""
import copy


class Clock:
    def __init__(self):
        self.value = 10.
    def __call__(self):
        return self.value


class Backend:
    def __init__(self):
        self.sample = dict(sample_seq=1, healthy=True, localized=True, pose=dict(x=0., y=0., yaw_deg=0.),
            pose_age=0., odom_age=0., navigation_alive=True, navigation_epoch='nav-1',
            map_epoch='map-session-1', map_matches=True, chassis_still=True,
            execution_revoked=True, output_silenced=True, guard_fresh=True,
            physical_commands=False, reason='就绪')
        self.lease = {}
        self.controls = {}
        self.auto_controls = False
        self.sample.update(control_owner='autonomy', manual_source=None, posture='standing')
        self.goals = []
        self.cancels = 0
        self.pending_cancel = False

    def snapshot(self):
        return copy.deepcopy(self.sample)
    def cancel_all(self):
        self.cancels += 1
        for goal in self.goals:
            if goal['state'] in ('pending', 'running'):
                goal['state'] = 'canceled'
    def revoke(self):
        self.lease = {}
    def cancel_control(self, exclude_actions=()):
        for control in self.controls.values():
            if control['state'] in ('queued', 'running') and control['action'] not in exclude_actions:
                control['state'] = 'canceled'
    def control_begin(self, action, operation_id, target=None):
        self.controls[operation_id] = dict(action=action, state='running', reason='', target=target)
        if self.auto_controls:
            self.complete_control(operation_id)
        return operation_id
    def control_result(self, token):
        data = self.controls[token]
        return data['state'], data['reason']
    def complete_control(self, token):
        data = self.controls[token]
        if data['action'] == 'takeover':
            self.sample.update(control_owner='manual', manual_source='sdk')
        elif data['action'] == 'handback':
            self.sample.update(control_owner='autonomy', manual_source=None)
        elif data['action'] == 'posture':
            self.sample['posture'] = 'standing' if data['target'] == 'stand' else 'lying'
            self.sample['healthy'] = data['target'] == 'stand' and self.sample['navigation_alive']
        self.sample.update(execution_revoked=True, output_silenced=True)
        data['state'] = 'succeeded'
        self.advance()
    def cancel_pending(self):
        return self.pending_cancel
    def send_lease(self, lease):
        self.lease = dict(lease)
        self.sample['execution_revoked'] = not lease['enabled']
        self.sample['output_silenced'] = not lease['enabled']
    def armed_for(self, epoch, operation_id):
        return self.lease.get('enabled') and self.lease.get('operation_id') == operation_id
    def navigate(self, stop, operation_id):
        self.goals.append(dict(stop=stop, kind='navigate', state='running', reason=''))
        return len(self.goals) - 1
    def align(self, stop, operation_id):
        self.goals.append(dict(stop=stop, kind='align', state='running', reason=''))
        return len(self.goals) - 1
    def navigation_result(self, token):
        data = self.goals[token]
        return data['state'], data['reason']
    def advance(self):
        self.sample['sample_seq'] += 1


class Map:
    map_id = 'lab@123456789abc'
    def validate_stop(self, stop):
        return 'TARGET_OCCUPIED' if stop.x == 99 else None

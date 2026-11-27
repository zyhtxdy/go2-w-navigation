"""独立输出进程的短租约；过期的同一操作不能被迟到消息重新激活。"""
import math
import uuid


class LeaseGate:
    def __init__(self, max_lease=.5):
        self.instance_id = uuid.uuid4().hex
        self.max_lease = max_lease
        self.epoch = None
        self.sequence = -1
        self.deadline = 0.
        self.operation_id = None
        self.enabled = False
        self.vx_max = 0.
        self.retired = set()
        self.old_epochs = set()

    def revoke(self):
        if self.operation_id:
            self.retired.add(self.operation_id)
        self.enabled = False
        self.deadline = 0.

    def accept(self, message, now):
        # 即使定时器被调度延迟，也先处理已经过期的操作，不能被新到续租复活。
        self.allowed(now)
        required = {'instance_id', 'adapter_epoch', 'operation_id', 'sequence',
                    'sent_at', 'valid_for', 'enabled', 'vx_max'}
        if not isinstance(message, dict) or not required <= set(message) or set(message) - required - {'server_alive'}:
            return False
        if 'server_alive' in message and type(message['server_alive']) is not bool:
            return False
        if (message['instance_id'] != self.instance_id or
                not isinstance(message['adapter_epoch'], str) or not message['adapter_epoch'] or
                type(message['sequence']) is not int or type(message['enabled']) is not bool):
            return False
        for key in ('sent_at', 'valid_for', 'vx_max'):
            if type(message[key]) not in (int, float) or not math.isfinite(message[key]):
                return False
        age = now - message['sent_at']
        if not (0 <= age < message['valid_for'] <= self.max_lease and 0 < message['vx_max'] <= .6):
            return False
        epoch = message['adapter_epoch']
        # 新进程先显式关闭授权，不能第一帧就直接发车；旧进程不能夺回会话。
        if epoch != self.epoch:
            if message['enabled'] or epoch in self.old_epochs:
                return False
            self.revoke()
            if self.epoch:
                self.old_epochs.add(self.epoch)
            self.epoch, self.sequence, self.retired = epoch, -1, set()
        if message['sequence'] <= self.sequence:
            return False
        self.sequence = message['sequence']
        operation = message['operation_id']
        if message['enabled']:
            if not isinstance(operation, str) or not operation or operation in self.retired:
                return False
            if self.enabled and operation != self.operation_id:
                self.revoke()
                return False
            self.operation_id = operation
            self.enabled = True
            self.deadline = message['sent_at'] + message['valid_for']
        else:
            self.revoke()
            self.operation_id = None
        self.vx_max = message['vx_max']
        return True

    def allowed(self, now):
        if self.enabled and now >= self.deadline:
            self.revoke()
        return self.enabled

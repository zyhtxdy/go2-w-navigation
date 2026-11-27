"""目标接受和取消的竞态：直接调用真实后端回调，替身只覆盖 ROS Future。"""
import threading
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from go2_task_adapter.navigation_diagnostics import NavigationDiagnostics
from go2_task_adapter.ros_backend import RosBackend


class Future:
    def __init__(self, value=None, error=None):
        self.value, self.error, self.callback = value, error, None
    def result(self):
        if self.error:
            raise self.error
        return self.value
    def add_done_callback(self, callback):
        self.callback = callback


class Handle:
    accepted = True
    def __init__(self):
        self.cancel_count = 0
        self.future = Future()
    def get_result_async(self):
        return self.future
    def cancel_goal_async(self):
        self.cancel_count += 1
        return Future()


def backend():
    instance = RosBackend.__new__(RosBackend)
    instance.lock = threading.RLock()
    instance.epoch = 1
    instance.navigation_diagnostics = None
    instance.goals = {'token': dict(state='pending', reason='', handle=None, cancel=False,
                                    epoch=1, terminal_confirmed=False)}
    return instance


def test_cancel_before_accept_cancels_late_handle_and_does_not_accept_late_success():
    instance = backend()
    instance.cancel_all()
    assert instance.cancel_pending()
    handle = Handle()
    instance._accepted('token', Future(handle))
    assert handle.cancel_count == 1
    assert instance.cancel_pending()
    instance._finished('token', Future(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)))
    assert instance.navigation_result('token')[0] == 'canceled'
    assert not instance.cancel_pending()


def test_cancel_response_is_not_terminal_proof():
    instance = backend()
    handle = Handle()
    instance._accepted('token', Future(handle))
    instance.cancel_all()
    assert handle.cancel_count == 1 and instance.cancel_pending()
    instance._finished('token', Future(SimpleNamespace(status=GoalStatus.STATUS_CANCELED)))
    assert not instance.cancel_pending()


def test_result_transport_error_does_not_clear_cancellation_barrier():
    instance = backend()
    instance.cancel_all()
    instance._finished('token', Future(error=RuntimeError('transport unavailable')))
    assert instance.cancel_pending()


def test_transport_error_before_cancel_still_requires_terminal_proof():
    instance = backend()
    instance._finished('token', Future(error=RuntimeError('transport unavailable')))
    instance.cancel_all()
    assert instance.cancel_pending()


def test_rejection_is_terminal_and_requires_no_motion_cancel():
    instance = backend()
    instance.cancel_all()
    instance._accepted('token', Future(SimpleNamespace(accepted=False)))
    assert not instance.cancel_pending()
    assert instance.navigation_result('token')[0] == 'failed'


def test_abort_returns_scoped_planner_cause_and_ignores_other_goals():
    instance = backend()
    trace = instance.navigation_diagnostics = NavigationDiagnostics('token', b'our-goal', 100)
    warning = 'GridBased plugin failed to plan calculation: start_footprint_bridges_blocked'
    trace.observe('planner_server', 30, warning, 99)
    trace.update_owner(b'our-goal', 20)
    trace.update_owner(b'old-goal', 19)
    assert trace.result('token') == ''
    trace.observe('planner_server', 30, warning, 101)
    assert trace.result('another-token') == ''
    instance._finished('token', Future(SimpleNamespace(status=GoalStatus.STATUS_ABORTED)))
    state, reason = instance.navigation_result('token')
    assert state == 'failed'
    assert '当前位置接入可通行地面' in reason


def test_recovered_fault_and_superseded_goal_are_not_reported():
    trace = NavigationDiagnostics('token', b'our-goal', 100)
    trace.update_owner(b'our-goal', 20)
    trace.observe('bt_navigator_navigate_to_pose_rclcpp_node', 30,
                  'Terrain validation unavailable: validation_rpc_timeout', 110)
    assert '响应超时' in trace.result('token')
    trace.observe('controller_server', 20, 'Received a goal, begin computing control effort.', 120)
    trace.observe('bt_navigator_navigate_to_pose_rclcpp_node', 30, 'validation_rpc_timeout', 119)
    assert trace.result('token') == ''
    trace.observe('controller_server', 40, 'Failed to make progress', 121)
    assert '没有足够的行进' in trace.result('token')
    trace.update_owner(b'other-goal', 21)
    assert trace.result('token') == ''


def test_cancel_never_attaches_old_collision_diagnostic():
    instance = backend()
    trace = instance.navigation_diagnostics = NavigationDiagnostics('token', b'our-goal', 100)
    trace.update_owner(b'our-goal', 20)
    trace.observe('controller_server', 40, 'Failed to make progress', 110)
    instance._finished('token', Future(SimpleNamespace(status=GoalStatus.STATUS_CANCELED)))
    assert instance.navigation_result('token') == ('canceled', 'Nav2 导航目标已取消')

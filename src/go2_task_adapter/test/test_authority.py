import pytest

from go2_task_adapter.authority import (
    ControlAuthority, PostureFeedback, PostureRun, posture_for_mode,
)


def sample(sequence=1, mode=1, still=True, fresh=True):
    return dict(sequence=sequence, mode=mode, still=still, fresh=fresh)


def test_posture_lie_waits_for_each_actual_feedback_and_never_repeats():
    run = PostureRun('lie', 1, 10, 0.)
    assert run.tick(.1, 1, 11, True) == 1004
    assert run.tick(.2, 6, 11, True) is None  # 旧样本不能证明发指令之后完成。
    assert len(run.steps) == 2
    assert run.tick(.3, 6, 12, True) is None
    assert run.tick(.4, 6, 13, True) == 1005
    assert run.tick(.5, 5, 14, True) is None
    assert run.status == 'succeeded'
    assert run.tick(1., 5, 15, True) is None


def test_missing_lock_feedback_does_not_send_standdown():
    run = PostureRun('lie', 1, 0, 0.)
    assert run.tick(.1, 1, 1, True) == 1004
    assert run.tick(4.2, 1, 2, True) is None
    assert run.status == 'failed'
    assert run.tick(5., 6, 3, True) is None


@pytest.mark.parametrize('mode,api', [(5,1006), (7,1006), (6,1002)])
def test_stand_uses_mode_and_confirms_new_sample(mode, api):
    run = PostureRun('stand', mode, 1, 0.)
    assert run.tick(.1, mode, 2, True) == api
    assert run.tick(.2, 1, 3, True) is None
    assert run.status == 'succeeded'


def test_already_standing_still_requires_new_unchanged_evidence():
    run = PostureRun('stand', 1, 3, 0.)
    run.tick(.1, 1, 3, True)
    assert run.status == 'running'
    run.tick(.2, 5, 4, True)
    assert run.status == 'failed'


def test_stale_mode_stops_later_steps():
    run = PostureRun('lie', 1, 0, 0.)
    assert run.tick(.1, 1, 1, True) == 1004
    assert run.tick(.2, 6, 2, False) is None
    assert run.status == 'failed'


def test_takeover_waits_for_fresh_still_and_silent_outputs_then_persists(tmp_path):
    path = tmp_path / 'authority.json'
    gate = ControlAuthority(str(path))
    assert gate.request('take', 'takeover', None, sample(), 0.)
    gate.tick(.1, sample(2, still=False), True, True)
    assert gate.owner == 'autonomy'
    gate.tick(.2, sample(3), False, True)
    assert gate.owner == 'autonomy'
    gate.tick(.3, sample(4), True, True)
    assert gate.owner == 'manual' and gate.source == 'sdk'
    assert gate.result['status'] == 'succeeded'
    ticket = gate.ticket
    restarted = ControlAuthority(str(path))
    assert restarted.owner == 'manual' and restarted.manual_fenced
    assert restarted.ticket != ticket


def test_handback_does_not_restore_until_still_and_manual_output_silent():
    gate = ControlAuthority()
    gate.request('take', 'takeover', None, sample(), 0.)
    gate.tick(.1, sample(2), True, True)
    gate.request('back', 'handback', None, sample(2), .2)
    assert gate.manual_fenced
    gate.tick(.3, sample(3), True, False)
    assert gate.owner == 'manual'
    gate.tick(.4, sample(4, still=False), True, True)
    assert gate.owner == 'manual'
    gate.tick(.5, sample(5), True, True)
    assert gate.owner == 'autonomy' and gate.source is None
    assert gate.result['status'] == 'succeeded'


def test_cancelled_handback_cannot_later_recover_old_authority():
    gate = ControlAuthority()
    gate.request('take', 'takeover', None, sample(), 0.)
    gate.tick(.1, sample(2), True, True)
    gate.request('back', 'handback', None, sample(2), .2)
    gate.cancel('back')
    for index in range(5):
        gate.tick(.3 + index, sample(3 + index), True, True)
    assert gate.owner == 'manual'
    assert gate.request('back', 'handback', None, sample(9), 8.)
    assert gate.current is None and gate.owner == 'manual'


def test_remote_priority_latches_and_requires_quiet_handback():
    gate = ControlAuthority()
    gate.request('pose', 'posture', 'lie', sample(), 0.)
    assert gate.remote(True, .1)
    assert gate.owner == 'manual' and gate.source == 'remote'
    assert gate.current is None and gate.result['status'] == 'failed'
    gate.request('back', 'handback', None, sample(), .2)
    gate.remote(False, .3)
    gate.tick(.8, sample(2), True, True)
    assert gate.owner == 'manual'
    gate.tick(1.2, sample(3), True, True)
    assert gate.owner == 'autonomy'


def test_remote_takeover_never_grants_sdk_and_posture_is_refused_when_manual():
    gate = ControlAuthority()
    gate.remote(True, 0.)
    gate.request('sdk', 'takeover', None, sample(), .1)
    assert gate.result['status'] == 'failed'
    gate.request('pose', 'posture', 'lie', sample(), .2)
    assert gate.result['status'] == 'failed'


def test_posture_cancel_before_arrival_blocks_late_request():
    gate = ControlAuthority()
    gate.cancel('old-pose')
    assert gate.result['request_id'] == 'old-pose' and gate.result['status'] == 'canceled'
    assert not gate.request('old-pose', 'posture', 'lie', sample(), 0.)
    assert gate.current is None


def test_damping_is_not_falsely_reported_as_lying():
    assert posture_for_mode(7) == 'unknown'
    assert posture_for_mode(5) == 'lying'


def test_stopped_locomotion_mode_is_already_standing_without_recovery_request():
    run = PostureRun('stand', 3, 1, 0.)
    assert run.tick(.1, 3, 2, True) is None
    assert run.status == 'succeeded'


def test_manual_hold_survives_handback_timeout():
    gate = ControlAuthority()
    gate.request('take', 'takeover', None, sample(), 0.)
    gate.tick(.1, sample(2), True, True)
    gate.request('back', 'handback', None, sample(2), .2)
    gate.tick(5.3, sample(3, still=False), True, False)
    assert gate.owner == 'manual' and gate.manual_fenced
    assert gate.result['status'] == 'failed'


def test_sdk_watchdog_fences_old_ticket_until_explicit_new_handover():
    gate = ControlAuthority()
    gate.request('take', 'takeover', None, sample(), 0.)
    gate.tick(.1, sample(2), True, True)
    ticket = gate.ticket
    gate.fence_sdk()
    assert gate.manual_fenced and gate.ticket != ticket
    gate.tick(.2, sample(3), True, True)
    assert gate.manual_fenced and gate.owner == 'manual'
    gate.request('back', 'handback', None, sample(3), .3)
    gate.tick(.4, sample(4), True, True)
    gate.request('take-again', 'takeover', None, sample(4), .5)
    gate.tick(.6, sample(5), True, True)
    assert not gate.manual_fenced and gate.ticket != ticket


def test_posture_feedback_requires_continuous_new_quiet_mode():
    feedback = PostureFeedback()
    feedback.update(5, 1, 0., (0., 0., 0.), 0.)
    assert not feedback.settled(.2)
    feedback.update(5, 2, .41, (0., 0., .01), 0.)
    assert feedback.settled(.41)
    assert not feedback.settled(1.02)
    feedback.update(5, 3, 1.03, (0., 0., 0.), 0.)
    assert not feedback.settled(1.03)
    feedback.update(1, 4, 1.1, (0., 0., 0.), 0.)
    assert not feedback.settled(1.1)


@pytest.mark.parametrize('mode,gyro,yaw', [
    (7, (0., 0., 0.), 0.), (6, (0., 0., 0.), 0.),
    (5, (.11, 0., 0.), 0.), (5, (0., 0., 0.), .04),
    (5, (float('nan'), 0., 0.), 0.),
])
def test_posture_feedback_does_not_accept_unknown_changing_or_turning(mode, gyro, yaw):
    feedback = PostureFeedback()
    feedback.update(mode, 1, 0., gyro, yaw)
    feedback.update(mode, 2, .41, gyro, yaw)
    assert not feedback.settled(.41)


def test_repeated_body_sequence_cannot_complete_posture_stability():
    feedback = PostureFeedback()
    feedback.update(5, 1, 0., (0., 0., 0.), 0.)
    feedback.update(5, 1, .41, (0., 0., 0.), 0.)
    assert not feedback.settled(.41)


def test_lying_velocity_drift_does_not_block_stand_but_not_takeover():
    lying = dict(sample(mode=5, still=False), posture_settled=True)
    gate = ControlAuthority()
    gate.request('stand', 'posture', 'stand', lying, 0.)
    gate.tick(.1, dict(lying, sequence=2), True, True)
    assert gate.runner is not None
    assert gate.tick(.2, dict(lying, sequence=3), True, True) == 1006
    gate.tick(.3, sample(4, mode=1), True, True)
    assert gate.result['status'] == 'succeeded'
    gate.request('take', 'takeover', None, lying, .4)
    gate.tick(.5, dict(lying, sequence=5), True, True)
    assert gate.owner == 'autonomy' and gate.current is not None


@pytest.mark.parametrize('change', [dict(fresh=False), dict(posture_settled=False),
                                    dict(mode=1), dict(sequence=1)])
def test_lying_exception_does_not_start_on_stale_unsettled_or_standing_body(change):
    lying = dict(sample(mode=5, still=False), posture_settled=True)
    gate = ControlAuthority()
    gate.request('stand', 'posture', 'stand', lying, 0.)
    gate.tick(.1, dict(lying, sequence=2, **change) if 'sequence' not in change else dict(lying, **change),
              True, True)
    assert gate.runner is None


@pytest.mark.parametrize('autonomous,manual', [(False, True), (True, False)])
def test_lying_posture_exception_keeps_output_silence_requirement(autonomous, manual):
    lying = dict(sample(mode=5, still=False), posture_settled=True)
    gate = ControlAuthority()
    gate.request('stand', 'posture', 'stand', lying, 0.)
    gate.tick(.1, dict(lying, sequence=2), autonomous, manual)
    assert gate.runner is None

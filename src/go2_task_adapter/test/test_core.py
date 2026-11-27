import os
import pytest

if not os.environ.get('DOG_TASK_API_ROOT'):
    pytest.skip('需要公共 dog-task-api 仓库', allow_module_level=True)
from go2_task_adapter.adapter import NavigationAdapter
from go2_task_adapter.public import contract
from support import Backend, Clock, Map


@pytest.fixture
def system():
    clock, backend = Clock(), Backend()
    adapter = NavigationAdapter(Map(), backend, clock)
    adapter.renew_lease('session', 0)
    return adapter, backend, clock


def context(name, expected=None):
    return contract.Context('session', 1, name, expected)


def prepare(adapter, backend):
    adapter.prepare_begin(contract.PrepareRequest(adapter.map.map_id), context('prepare'))
    backend.advance()
    adapter.tick()
    assert adapter.poll('prepare', 0).status == 'succeeded'


def start_drive(adapter, backend, name='drive', kind='stop'):
    stops = [contract.Stop(0, 2., 0., 0., kind, 'forward')]
    adapter.drive_begin(stops, .3, context(name, adapter.baseline))
    adapter.tick()
    adapter.tick()
    return stops


def test_prepare_requires_new_physical_evidence(system):
    adapter, backend, _ = system
    adapter.prepare_begin(contract.PrepareRequest(adapter.map.map_id), context('prepare'))
    adapter.tick()
    assert adapter.poll('prepare', 0).status == 'running'
    backend.advance()
    adapter.tick()
    assert adapter.poll('prepare', 0).status == 'succeeded'
    adapter.observe(0).validate()


def test_posture_stand_from_lying_with_sdk_velocity_drift(system):
    adapter, backend, _ = system
    backend.sample.update(chassis_still=False, posture='lying', healthy=False, body_fresh=True,
                          posture_settled=True, posture_age=0., posture_sequence=10)
    adapter.posture_begin('stand', context('stand'))
    backend.advance()
    adapter.tick()
    assert not backend.controls  # 新 odom 样本不能替代新的本体模式证据。
    backend.sample['posture_sequence'] += 1
    adapter.tick()
    assert backend.controls['stand']['action'] == 'posture'
    backend.complete_control('stand')
    backend.sample['posture_settled'] = False
    adapter.tick()
    assert adapter.poll('stand', 0).status == 'running'
    backend.sample.update(posture_settled=True, posture_sequence=12)
    adapter.tick()
    assert adapter.poll('stand', 0).status == 'succeeded'
    assert not adapter.prepared and backend.sample['chassis_still'] is False


def test_lie_completion_does_not_require_invalid_sdk_translation_speed(system):
    adapter, backend, _ = system
    adapter.posture_begin('lie', context('lie'))
    backend.advance()
    adapter.tick()
    backend.complete_control('lie')
    backend.sample.update(chassis_still=False, body_fresh=True, posture_settled=True,
                          posture_age=0., posture_sequence=11)
    adapter.tick()
    assert adapter.poll('lie', 0).status == 'succeeded'
    assert adapter.observe(0).chassis_still is False  # 不伪造通用停车证据。


@pytest.mark.parametrize('change', [dict(guard_fresh=False), dict(body_fresh=False),
    dict(posture_age=.7), dict(posture_settled=False), dict(output_silenced=False),
    dict(posture='standing')])
def test_posture_start_exception_remains_limited_to_fresh_silent_lying(system, change):
    adapter, backend, _ = system
    backend.sample.update(chassis_still=False, posture='lying', body_fresh=True,
                          posture_settled=True, posture_age=0., posture_sequence=1)
    adapter.posture_begin('stand', context('stand'))
    backend.advance()
    backend.sample.update(posture_sequence=2, **change)
    adapter.tick()
    assert not backend.controls


@pytest.mark.parametrize('kind', ['prepare', 'takeover', 'handback', 'halt'])
def test_pose_stability_does_not_replace_navigation_or_handover_still(system, kind):
    adapter, backend, _ = system
    backend.sample.update(chassis_still=False, posture='lying', body_fresh=True,
                          posture_settled=True, posture_age=0., posture_sequence=1)
    if kind == 'prepare':
        adapter.prepare_begin(contract.PrepareRequest(adapter.map.map_id), context(kind))
    elif kind == 'halt':
        adapter.halt_begin('stop', context(kind))
    else:
        getattr(adapter, kind + '_begin')(context(kind))
    backend.advance()
    backend.sample['posture_sequence'] += 1
    adapter.tick()
    if kind == 'handback':
        backend.complete_control(kind)
        adapter.tick()
    assert adapter.poll(kind, 0).status != 'succeeded'
    if kind == 'takeover':
        assert not backend.controls


def test_drive_needs_prepare_and_does_not_send_goal_before_gate_ack(system):
    adapter, backend, _ = system
    start_drive(adapter, backend)
    assert not backend.goals
    assert adapter.poll('drive', 0).errors[0].code == 'NOT_READY'


def test_success_requires_nav_result_actual_position_and_fresh_still(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    start_drive(adapter, backend)
    assert len(backend.goals) == 1
    backend.goals[0]['state'] = 'succeeded'
    backend.sample['pose']['x'] = 2.
    adapter.tick()
    assert adapter.poll('drive', 0).status == 'running'
    backend.advance()
    adapter.tick()
    op = adapter.poll('drive', 0)
    assert op.status == 'succeeded' and op.result['arrived_index'] == 0
    assert op.evidence_sample_seq == backend.sample['sample_seq']
    assert backend.lease['enabled'] is False


def test_nav_success_far_away_is_not_arrival(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    start_drive(adapter, backend)
    backend.goals[0]['state'] = 'succeeded'
    adapter.tick()
    backend.advance()
    adapter.tick()
    assert adapter.poll('drive', 0).status == 'failed'


@pytest.mark.parametrize('change', [dict(healthy=False), dict(navigation_epoch='new-nav'),
                                    dict(map_epoch='new-map'), dict(map_matches=False),
                                    dict(guard_instance='restarted-output-process')])
def test_identity_or_health_change_revokes_without_new_goal(system, change):
    adapter, backend, _ = system
    prepare(adapter, backend)
    start_drive(adapter, backend)
    backend.sample.update(change)
    adapter.tick()
    assert not adapter.prepared and not backend.lease['enabled']
    backend.sample.update(healthy=True)
    adapter.tick()
    assert len(backend.goals) == 1


def test_halt_waits_for_cancel_ack_new_still_and_output_silence(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    start_drive(adapter, backend)
    backend.pending_cancel = True
    adapter.halt_begin('cancel', context('halt'))
    backend.advance()
    adapter.tick()
    assert adapter.poll('halt', 0).status == 'running'
    backend.pending_cancel = False
    backend.sample['output_silenced'] = False
    adapter.tick()
    assert adapter.poll('halt', 0).status == 'running'
    adapter.tick()
    assert adapter.poll('halt', 0).status == 'succeeded'


def test_late_result_and_new_queued_work_do_not_revive_revoked_execution(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    start_drive(adapter, backend)
    adapter.revoke_local('disconnect')
    backend.goals[0]['state'] = 'succeeded'
    backend.advance()
    adapter.tick()
    assert not backend.lease['enabled'] and not adapter.prepared
    assert adapter.poll('drive', 0).status != 'succeeded'


def test_duplicate_id_is_idempotent_but_changed_content_is_rejected(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    stops = start_drive(adapter, backend)
    adapter.drive_begin(stops, .3, context('drive', adapter.baseline))
    adapter.tick()
    assert len(backend.goals) == 1
    adapter.drive_begin(stops, .2, context('drive', adapter.baseline))
    adapter.tick()
    assert adapter.poll('drive', 0).status == 'failed'
    assert not backend.lease['enabled']


def test_public_lease_expiry_revokes_and_repeat_sequence_does_not_renew(system):
    adapter, backend, clock = system
    prepare(adapter, backend)
    start_drive(adapter, backend)
    clock.value += 1.1
    adapter.renew_lease('session', 0)
    adapter.tick()
    assert not backend.lease['enabled'] and not adapter.prepared


def test_prepare_cannot_succeed_after_lease_expiry(system):
    adapter, backend, clock = system
    adapter.prepare_begin(contract.PrepareRequest(adapter.map.map_id), context('p'))
    clock.value += 1.1
    backend.advance()
    adapter.tick()
    assert adapter.poll('p', 0).status == 'failed'


def test_output_watchdog_revoke_cannot_be_undone_by_resuming_adapter_loop(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    start_drive(adapter, backend)
    backend.lease = {}
    adapter.tick()
    assert adapter.poll('drive', 0).status == 'failed'
    assert not backend.lease['enabled'] and not adapter.prepared


def test_unsupported_capabilities_are_rejected_not_silently_ignored(system):
    adapter, backend, _ = system
    adapter.manual_control = adapter.posture_control = False
    adapter.regions_begin(adapter.map.map_id, [{'type': 'forbidden'}], context('r'))
    adapter.posture_begin('stand', context('s'))
    adapter.takeover_begin(context('t'))
    adapter.tick()
    for name in ('r', 's', 't'):
        assert adapter.poll(name, 0).errors[0].code == 'UNSUPPORTED'
    capabilities = adapter.describe()['capabilities']
    assert not capabilities['regions'] and not capabilities['manual_takeover']


def test_work_alignment_is_checked_and_snapshot_has_no_shared_mutation(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    stops = start_drive(adapter, backend, kind='work')
    coarse_lease = backend.lease['operation_id']
    assert backend.goals[0]['kind'] == 'navigate'
    assert backend.goals[0]['stop'].x == pytest.approx(1.4)
    backend.goals[0]['state'] = 'succeeded'
    adapter.tick()
    assert adapter.poll('drive', 0).phase == 'settling_before_align'
    assert not backend.lease['enabled']
    adapter.tick()
    assert len(backend.goals) == 1  # 粗导航完成后的新鲜停稳样本是必须的。
    backend.advance()
    adapter.tick()
    assert backend.lease['enabled'] and backend.lease['operation_id'] != coarse_lease
    adapter.tick()
    assert backend.goals[1]['kind'] == 'align' and backend.goals[1]['stop'] == stops[0]
    assert adapter.poll('drive', 0).phase == 'aligning'
    assert 'fine_aligned' not in adapter.poll('drive', 0).result
    backend.goals[1]['state'] = 'succeeded'
    backend.sample['pose'] = dict(x=2.01, y=0., yaw_deg=.5)
    adapter.tick()
    assert not backend.lease['enabled']
    backend.advance()
    adapter.tick()
    assert adapter.poll('drive', 0).result['fine_aligned'] is True
    snapshot = adapter.observe(0)
    snapshot.pose['map']['x'] = 99
    assert adapter.observe(0).pose['map']['x'] != 99


@pytest.mark.parametrize('reason', ['collision', 'outside_final_tolerance'])
def test_work_alignment_failure_releases_lease(system, reason):
    adapter, backend, _ = system
    prepare(adapter, backend)
    start_drive(adapter, backend, kind='work')
    backend.goals[0]['state'] = 'succeeded'
    adapter.tick()
    backend.advance()
    adapter.tick()
    adapter.tick()
    if reason == 'collision':
        backend.goals[1].update(state='failed', reason='矩形轮廓扫掠有障碍')
    else:
        backend.sample['pose'] = dict(x=2.02, y=0., yaw_deg=1.5)
        backend.goals[1]['state'] = 'succeeded'
    adapter.tick()
    backend.advance()
    adapter.tick()
    result = adapter.poll('drive', 0)
    assert result.status == 'failed' and result.errors[0].code == 'FINE_ALIGN_FAILED'
    assert 'fine_aligned' not in result.result and not backend.lease['enabled']


def test_takeover_preserves_prepared_identity_but_blocks_old_navigation(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    baseline = adapter.baseline
    start_drive(adapter, backend)
    adapter.takeover_begin(context('take', baseline))
    backend.advance()
    adapter.tick()
    assert adapter.poll('take', 0).status == 'running'
    adapter.tick()  # 独立输出进程先确认上一段已经静默。
    backend.complete_control('take')
    adapter.tick()
    assert adapter.poll('take', 0).status == 'succeeded'
    assert adapter.baseline == baseline and adapter.prepared
    assert adapter.observe(0).control_owner == 'manual'
    assert not backend.lease['enabled']
    start_drive(adapter, backend, name='forbidden')
    assert adapter.poll('forbidden', 0).errors[0].code == 'MANUAL_CONTROL'
    assert len(backend.goals) == 1


def test_handback_does_not_resume_old_task_and_retains_navigation_identity(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    baseline = adapter.baseline
    adapter.takeover_begin(context('take', baseline))
    backend.advance()
    adapter.tick()
    backend.complete_control('take')
    adapter.tick()
    adapter.handback_begin(context('back', baseline))
    adapter.tick()
    backend.complete_control('back')
    adapter.tick()
    assert adapter.poll('back', 0).status == 'succeeded'
    assert adapter.baseline == baseline and adapter.prepared
    assert adapter.observe(0).control_owner == 'autonomy'
    assert not backend.lease['enabled'] and not backend.goals


@pytest.mark.parametrize('kind', ['takeover', 'handback', 'posture'])
def test_controls_work_without_navigation_or_localization(system, kind):
    adapter, backend, _ = system
    backend.sample.update(healthy=False, localized=False, navigation_alive=False, navigation_epoch=None,
                          map_matches=False, map_epoch=None, odom_age=1e9, still_age=0., sample_age=0.)
    if kind == 'handback':
        backend.sample.update(control_owner='manual', manual_source='sdk')
        adapter.handback_begin(context('control'))
    elif kind == 'posture':
        adapter.posture_begin('stand', context('control'))
    else:
        adapter.takeover_begin(context('control'))
    backend.advance()
    adapter.tick()
    backend.complete_control('control')
    adapter.tick()
    assert adapter.poll('control', 0).status == 'succeeded'
    assert not adapter.prepared


def test_posture_requires_reported_actual_target_and_invalidates_prepare(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    adapter.posture_begin('lie', context('pose'))
    assert not adapter.prepared
    backend.advance()
    adapter.tick()
    backend.controls['pose']['state'] = 'succeeded'
    backend.advance()
    adapter.tick()
    assert adapter.poll('pose', 0).status == 'running'
    backend.sample['posture'] = 'lying'
    adapter.tick()
    assert adapter.poll('pose', 0).status == 'succeeded'


def test_health_loss_in_manual_does_not_steal_control_or_keep_prepare(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    backend.sample.update(control_owner='manual', manual_source='sdk', healthy=False)
    adapter.tick()
    assert not adapter.prepared
    assert adapter.observe(0).control_owner == 'manual'
    assert adapter.observe(0).manual_source == 'sdk'


def test_remote_takeover_cancels_goals_and_keeps_remote_owner(system):
    adapter, backend, _ = system
    prepare(adapter, backend)
    start_drive(adapter, backend)
    backend.sample.update(control_owner='manual', manual_source='remote')
    adapter.tick()
    assert adapter.poll('drive', 0).status == 'canceled'
    assert not backend.lease['enabled']
    assert adapter.observe(0).manual_source == 'remote'

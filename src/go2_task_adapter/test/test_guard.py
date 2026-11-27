import math
import pytest

from go2_task_adapter.lease import LeaseGate


def message(gate, **kwargs):
    return dict(instance_id=gate.instance_id, adapter_epoch='adapter-1', operation_id=None,
                sequence=0, sent_at=10., valid_for=.4, enabled=False, vx_max=.3, **kwargs)


def setup_gate():
    gate = LeaseGate()
    assert gate.accept(message(gate), 10.)
    active = dict(message(gate), operation_id='op-1', sequence=1, enabled=True)
    assert gate.accept(active, 10.)
    assert gate.allowed(10.1)
    return gate, active


def test_no_first_frame_enable_or_old_instance():
    gate = LeaseGate()
    assert not gate.accept(dict(message(gate), enabled=True, operation_id='op'), 10.)
    assert not gate.accept(dict(message(gate), instance_id='old-guard'), 10.)
    assert not gate.allowed(10.)


def test_expiration_latches_operation_but_allows_new_operation():
    gate, active = setup_gate()
    assert not gate.allowed(10.4)
    assert not gate.accept(dict(active, sequence=2, sent_at=10.4), 10.4)
    assert gate.accept(dict(active, operation_id='op-2', sequence=3, sent_at=10.4), 10.4)


def test_delayed_watchdog_cannot_allow_same_operation_to_renew_after_expiry():
    gate, active = setup_gate()
    assert not gate.accept(dict(active, sequence=2, sent_at=10.41), 10.41)
    assert not gate.enabled


@pytest.mark.parametrize('change', [dict(sent_at=9.), dict(sent_at=11.), dict(valid_for=20.),
    dict(sequence=True), dict(sequence=0), dict(vx_max=math.nan), dict(vx_max=True),
    dict(vx_max=.7), dict(vx_max=0), dict(enabled='true')])
def test_reject_bad_or_replayed_lease(change):
    gate, active = setup_gate()
    assert not gate.accept(dict(active, **change), 10.1)


def test_epoch_change_revokes_and_old_epoch_cannot_return():
    gate, active = setup_gate()
    assert gate.accept(dict(message(gate), adapter_epoch='adapter-2'), 10.1)
    assert not gate.allowed(10.1)
    assert not gate.accept(dict(message(gate), sequence=10, sent_at=10.1), 10.1)


def test_disable_is_silent_and_cannot_revive_same_operation():
    gate, active = setup_gate()
    assert gate.accept(dict(message(gate), sequence=2), 10.1)
    assert not gate.accept(dict(active, sequence=3), 10.1)

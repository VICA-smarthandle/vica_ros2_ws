"""앱 수동 주행 점유(2026-12-03) — 판정(ManualDriveLock)과 노드 배선.

노드는 rclpy 없이 __new__ 로 맨몸 생성한다(test_dock_node.py 와 같은 방식).
"""
import json
import threading
from types import SimpleNamespace

import pytest

from vica_mission_manager.manual_drive_lock import (
    MSG_ESTOP, MSG_MANUAL_BUSY, MSG_NOT_IDLE, MSG_OTHER_OWNER, ManualDriveLock,
)

A, B = "aaaa-device", "bbbb-device"


# ── 판정 ─────────────────────────────────────────────────────────────────

def test_claim_when_idle():
    lock = ManualDriveLock()
    assert lock.claim(A, 0.0, idle=True, estop=False)[0]
    assert lock.active and lock.owner == A


def test_claim_refused_when_busy_or_estop_or_empty():
    lock = ManualDriveLock()
    assert lock.claim(A, 0.0, idle=False, estop=False) == (False, MSG_NOT_IDLE)
    assert lock.claim(A, 0.0, idle=True, estop=True) == (False, MSG_ESTOP)
    assert not lock.claim("  ", 0.0, idle=True, estop=False)[0]
    assert not lock.active


def test_other_device_cannot_claim_or_release_or_keep_alive():
    lock = ManualDriveLock()
    lock.claim(A, 0.0, True, False)
    assert lock.claim(B, 0.5, True, False) == (False, MSG_OTHER_OWNER)
    assert lock.release(B) is False
    assert lock.alive(B, 2.5) is False
    # B 의 갱신이 A 의 점유를 살려 두지 않는다 — A 가 끊기면 3 s 뒤 풀린다.
    assert lock.check(3.1, True, False) is not None
    assert not lock.active


def test_same_device_reclaim_refreshes():
    lock = ManualDriveLock()
    lock.claim(A, 0.0, True, False)
    assert lock.claim(A, 2.0, True, False)[0]
    assert lock.check(4.0, True, False) is None


def test_alive_keeps_lock_without_button_press():
    """버튼을 안 눌러도 화면에 있는 동안(1 Hz 갱신) 점유가 유지된다."""
    lock = ManualDriveLock()
    lock.claim(A, 0.0, True, False)
    for t in range(1, 30):
        lock.alive(A, float(t))
        assert lock.check(t + 0.2, True, False) is None
    assert lock.owner == A


def test_expires_after_3s_without_alive():
    lock = ManualDriveLock()
    lock.claim(A, 0.0, True, False)
    assert lock.check(2.9, True, False) is None
    assert lock.check(3.01, True, False) is not None
    assert not lock.active


def test_released_when_mission_leaves_idle_or_estop():
    lock = ManualDriveLock()
    lock.claim(A, 0.0, True, False)
    assert lock.check(0.5, idle=False, estop=False) is not None   # 음성 주행·호출 회전
    lock.claim(A, 1.0, True, False)
    assert lock.check(1.5, idle=True, estop=True) is not None


def test_release_twice_is_ok():
    lock = ManualDriveLock()
    lock.claim(A, 0.0, True, False)
    assert lock.release(A) and lock.release(A)


# ── 노드 배선 ────────────────────────────────────────────────────────────

mm = pytest.importorskip("vica_mission_manager.mission_manager_node")

from vica_mission_manager.mission_logic import MissionLogic, State  # noqa: E402


class _Logger:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(msg)

    warn = error = info


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(json.loads(msg.data)["owner"])


def _node(state=State.IDLE):
    node = mm.MissionManagerNode.__new__(mm.MissionManagerNode)
    node.logic = MissionLogic()
    node.logic.state = state
    node._dock = None
    node._estop_active = False
    node._manual = ManualDriveLock()
    node._manual_mutex = threading.Lock()
    node._pub_manual_state = _Pub()
    node._t = 100.0
    node._now = lambda: node._t
    log = _Logger()
    node.get_logger = lambda: log
    return node


def _cmd(owner):
    return SimpleNamespace(request_id=owner)


def _resp():
    return SimpleNamespace(accepted=None, message="")


def test_node_claim_publishes_owner_and_refuses_app_requests():
    node = _node()
    r = node._on_manual_claim(_cmd(A), _resp())
    assert r.accepted and node._pub_manual_state.sent[-1] == A
    resp = _resp()
    assert node._manual_refuse(resp, "홈 복귀") is True
    assert (resp.accepted, resp.message) == (False, MSG_MANUAL_BUSY)


def test_node_no_refuse_without_lock():
    node = _node()
    assert node._manual_refuse(_resp(), "홈 복귀") is False


def test_node_claim_refused_while_navigating():
    node = _node(State.NAVIGATING)
    assert node._on_manual_claim(_cmd(A), _resp()).accepted is False
    assert not node._manual.active


def test_node_tick_check_releases_on_voice_navigation_and_timeout():
    node = _node()
    node._on_manual_claim(_cmd(A), _resp())
    node.logic.state = State.NAVIGATING          # 음성으로 주행 시작
    node._manual_check()
    assert not node._manual.active and node._pub_manual_state.sent[-1] == ""

    node.logic.state = State.IDLE
    node._on_manual_claim(_cmd(A), _resp())
    node._on_manual_alive(SimpleNamespace(data=A))
    node._t += 2.5
    node._manual_check()
    assert node._manual.active
    node._t += 3.5
    node._manual_check()
    assert not node._manual.active


def test_node_release_only_by_owner():
    node = _node()
    node._on_manual_claim(_cmd(A), _resp())
    assert node._on_manual_release(_cmd(B), _resp()).accepted is False
    assert node._manual.active
    assert node._on_manual_release(_cmd(A), _resp()).accepted is True
    assert node._pub_manual_state.sent[-1] == ""


def test_node_claim_refused_while_docking_busy():
    node = _node()
    node._dock = SimpleNamespace(busy=lambda: True)
    assert node._on_manual_claim(_cmd(A), _resp()).accepted is False


def test_node_manual_check_on_bare_node_is_noop():
    node = mm.MissionManagerNode.__new__(mm.MissionManagerNode)
    node._manual_check()   # _tick 을 맨몸 노드로 부르는 기존 시험이 깨지지 않게

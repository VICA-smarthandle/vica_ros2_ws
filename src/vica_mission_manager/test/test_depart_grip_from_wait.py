"""대기에서 돌아온 사용자의 출발 직전 잡기 요청(2026-11-25 사용자).

접근 흐름은 로봇이 돌아선 직후 "손잡이가 진동하고 있습니다. 잡아주세요."로 잡기를 청한다(_start_grip_wait). 대기(WAITING)
에서 돌아온 사용자는 그 절차가 없어 확인 질문에 "그래" 하면 로봇이 바로 떠났다 — 대기 중 위치 진동도 첫 "비카야"에만
울려, 시연에서는 다른 사람(B)이 먼저 써 버린다. 목적지가 확정된 뒤·출발 직전에 같은 멘트·진동으로 청하고, 잡으면(또는
시간이 다 되면) 출발한다. 센서 메시지는 드라이버처럼 0.1 s 간격으로 넣는다.
"""
from vica_mission_manager.mission_logic import (
    DIALOG_GRIP_WAIT, GRIP_WAIT_TIMEOUT_SEC, HAPTIC_PATTERN_HANDLE_HINT, MSG_CONFIRM_TIMEOUT, MSG_HANDLE_HINT,
    MSG_START, Haptic, IntentData, MissionLogic, Navigate, NavStatus, Say, State, say_destination,
)
from test_wait_spot import BOUNDS, HOME, _dest, arrive, released, wait_minutes

STEP = 0.1
T0 = 20.0          # 대기 중 확인 질문에 "그래"가 온 시각


def waiting(**kw):
    logic, _ = arrive(**kw)
    released(logic, now=3.0)
    logic.on_tick(10.0, NavStatus.SUCCEEDED)
    assert logic.state == State.WAITING
    return logic


def said_kind(kind, **kw):
    return IntentData(intent=kind, matched_destination_id="", need_confirm=False, safety_flag="normal", **kw)


def nav(need_confirm):
    return IntentData(intent="navigate", matched_destination_id="d1", need_confirm=need_confirm, safety_flag="normal")


def voice(logic, intent, now):
    return logic.on_voice_intent(intent, now, lambda _id: _dest(), BOUNDS, True)


def touch(logic, now, contact=False, fresh=True):
    logic.on_handle_state(contact, fresh, now)


def run(logic, t0, t1, contact, until_nav=False):
    """[t0, t1) 동안 0.1 s 마다 센서 한 건(contact 가 None 이면 소식 없음) + tick 한 번. until_nav 면 출발하는 tick 에서 멈춘다."""
    out, t = [], t0
    while t < t1 - 1e-9:
        if contact is not None:
            logic.on_handle_state(contact, True, t)
        acts = logic.on_tick(t, NavStatus.NONE)
        out.extend(acts)
        if until_nav and navs(acts):
            break
        t = round(t + STEP, 6)
    return out


def says(actions):
    return [a.text for a in actions if isinstance(a, Say)]


def navs(actions):
    return [a for a in actions if isinstance(a, Navigate)]


def haptics(actions):
    return [a.pattern for a in actions if isinstance(a, Haptic)]


def confirmed(logic, now=T0, contact=False, sensor=True):
    """대기 중 목적지 제안 → 확인 질문 → "그래". "그래"에 나온 동작을 준다."""
    voice(logic, nav(True), now - 4.0)
    assert logic.state == State.CONFIRMING
    if sensor:
        touch(logic, now - 0.05, contact)
    return voice(logic, said_kind("affirm"), now)


START = say_destination(MSG_START, "화장실 입구")


def test_yes_after_waiting_asks_for_the_handle_before_leaving():
    logic = waiting()
    acts = confirmed(logic)
    assert says(acts) == [MSG_HANDLE_HINT] and haptics(acts) == [HAPTIC_PATTERN_HANDLE_HINT] and not navs(acts)
    assert logic.state == State.CONFIRMING and logic.dialog_state == DIALOG_GRIP_WAIT and logic.depart_grip_pending


def test_grip_starts_the_guidance():
    logic = waiting()
    confirmed(logic)
    acts = run(logic, T0, T0 + 5.0, contact=True, until_nav=True)
    assert says(acts) == [START] and len(navs(acts)) == 1
    assert logic.state == State.NAVIGATING and logic.dialog_state == "navigating" and not logic.depart_grip_pending


def test_no_grip_leaves_after_the_timeout():
    logic = waiting()
    confirmed(logic)
    early = run(logic, T0, T0 + GRIP_WAIT_TIMEOUT_SEC - 0.5, contact=False)
    assert says(early) == [] and not navs(early)                     # 확인 질문을 다시 묻지도 접지도 않는다
    assert haptics(early) and set(haptics(early)) == {HAPTIC_PATTERN_HANDLE_HINT}     # 진동은 되풀이한다
    late = run(logic, T0 + GRIP_WAIT_TIMEOUT_SEC - 0.5, T0 + GRIP_WAIT_TIMEOUT_SEC + 1.0, contact=False, until_nav=True)
    assert says(late) == [START] and len(navs(late)) == 1 and logic.state == State.NAVIGATING


def test_sensor_absent_leaves_at_once_as_before():
    logic = waiting()
    acts = confirmed(logic, sensor=False)                           # 손잡이 센서 소식이 없다(touch_enabled false 와 같다)
    assert len(navs(acts)) == 1 and MSG_HANDLE_HINT not in says(acts) and logic.state == State.NAVIGATING


def test_already_holding_leaves_at_once():
    logic = waiting()
    voice(logic, nav(True), T0 - 4.0)
    run(logic, T0 - 3.5, T0, contact=True)                          # 확인 질문을 듣는 동안 이미 쥐고 있다
    acts = voice(logic, said_kind("affirm"), T0)
    assert len(navs(acts)) == 1 and MSG_HANDLE_HINT not in says(acts)


def test_sensor_lost_while_waiting_for_the_grip_leaves():
    logic = waiting()
    confirmed(logic)
    run(logic, T0, T0 + 1.0, contact=False)
    acts = run(logic, T0 + 1.0, T0 + 4.0, contact=None, until_nav=True)   # 소식이 끊겼다 — 잡아도 알 길이 없다
    assert len(navs(acts)) == 1


def test_no_during_the_grip_wait_drops_the_departure():
    logic = waiting()
    confirmed(logic)
    acts = voice(logic, said_kind("deny"), T0 + 2.0)
    assert MSG_CONFIRM_TIMEOUT in says(acts) and logic.state == State.WAITING and not logic.depart_grip_pending
    assert not navs(run(logic, T0 + 2.0, T0 + GRIP_WAIT_TIMEOUT_SEC + 3.0, contact=True))


def test_wake_during_the_grip_wait_drops_the_departure():
    logic = waiting()
    confirmed(logic)
    logic.on_wake_call(T0 + 2.0)
    assert not logic.depart_grip_pending
    assert not navs(run(logic, T0 + 2.0, T0 + GRIP_WAIT_TIMEOUT_SEC + 3.0, contact=True))


def test_estop_during_the_grip_wait_drops_the_departure():
    logic = waiting()
    confirmed(logic)
    logic.on_estop(True, T0 + 1.0)
    assert logic.state == State.ESTOPPED
    assert not navs(run(logic, T0 + 1.0, T0 + GRIP_WAIT_TIMEOUT_SEC + 3.0, contact=True))


def test_new_confirm_question_is_not_answered_by_the_old_grip_wait():
    # 잡기를 기다리던 중 호출로 접고 같은 곳을 다시 제안했다 — 새 확인 질문에 답하기 전에는 손잡이를 잡아도 떠나지 않는다
    logic = waiting()
    confirmed(logic)
    logic._depart_grip = (*logic._depart_grip[:3], T0, State.CONFIRMING)   # 접히지 않고 남았다고 치고
    logic._arm_confirm(T0 + 1.0)                                            # 확인 질문이 다시 열렸다
    assert not navs(run(logic, T0 + 1.0, T0 + 6.0, contact=True)) and not logic.depart_grip_pending


def test_yes_again_during_the_grip_wait_leaves_now():
    logic = waiting()
    confirmed(logic)
    acts = voice(logic, said_kind("affirm"), T0 + 2.0)
    assert len(navs(acts)) == 1 and logic.state == State.NAVIGATING and not logic.depart_grip_pending


def test_question_keeps_waiting_and_unheard_talk_is_let_go():
    logic = waiting()
    confirmed(logic)
    assert voice(logic, said_kind("question"), T0 + 1.0) == [] and logic.depart_grip_pending
    assert voice(logic, said_kind("unknown"), T0 + 2.0) == [] and logic.depart_grip_pending   # 확인 질문을 다시 말하지 않는다
    assert len(navs(run(logic, T0 + 2.0, T0 + 7.0, contact=True, until_nav=True))) == 1


def test_confirmed_request_straight_from_waiting_also_asks_for_the_handle():
    logic = waiting()
    touch(logic, T0 - 0.05)
    acts = voice(logic, nav(False), T0)
    assert says(acts) == [MSG_HANDLE_HINT] and not navs(acts)
    assert logic.state == State.WAITING and logic.dialog_state == DIALOG_GRIP_WAIT
    mid = run(logic, T0, T0 + GRIP_WAIT_TIMEOUT_SEC - 0.5, contact=False)
    assert says(mid) == [] and not navs(mid)                         # 잡기를 기다리는 동안 대기 알림(M3)을 얹지 않는다
    acts = run(logic, T0 + GRIP_WAIT_TIMEOUT_SEC - 0.5, T0 + GRIP_WAIT_TIMEOUT_SEC + 5.0, contact=True, until_nav=True)
    assert says(acts) == [START] and len(navs(acts)) == 1 and logic.state == State.NAVIGATING


def test_cancel_during_the_grip_wait_in_waiting_drops_the_departure():
    logic = waiting()
    touch(logic, T0 - 0.05)
    voice(logic, nav(False), T0)
    voice(logic, said_kind("cancel"), T0 + 2.0)
    assert not logic.depart_grip_pending
    assert not navs(run(logic, T0 + 2.0, T0 + GRIP_WAIT_TIMEOUT_SEC + 3.0, contact=True))


def test_first_departure_without_a_wait_is_unchanged():
    logic = MissionLogic(return_destination=HOME, arrival_dialog=True)
    touch(logic, -0.05)                                              # 센서는 살아 있고 쥐지 않았다
    acts = logic.on_intent(nav(False), _dest(), BOUNDS, True, 0.0)
    assert len(navs(acts)) == 1 and MSG_HANDLE_HINT not in says(acts)


def test_release_wait_is_not_asked():
    # 손 놓기 기다림(WAITING_RELEASE) — 사용자가 아직 손잡이 곁이라 청하지 않는다
    logic, _ = arrive()
    wait_minutes(logic, 10, 3.0)
    assert logic.state == State.WAITING_RELEASE
    touch(logic, 3.95)
    acts = logic.on_intent(nav(False), _dest(), BOUNDS, True, 4.0)
    assert len(navs(acts)) == 1 and MSG_HANDLE_HINT not in says(acts)

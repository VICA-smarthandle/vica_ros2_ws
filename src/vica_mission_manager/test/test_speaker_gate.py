"""대기 중 본인 확인 문(2026-11-11 설계 speaker-follow 4.5·B1~B4) — 순수 판정만."""
from __future__ import annotations

from vica_mission_manager.mission_logic import IntentData
from vica_mission_manager.speaker_gate import CHOICE_ANSWER_SEC, GATED_KINDS, NOTE_CHOICE_ANSWER, WaitSpeakerGate


def it(kind: str, verdict: str = "", joined: float = -1.0, dest: str = "") -> IntentData:
    return IntentData(intent=kind, matched_destination_id=dest, need_confirm=kind == "navigate",
                      safety_flag="normal", speaker_verdict=verdict, speaker_joined=joined)


def decide(g, intent, now=0.0, grip=True, sensor=True, followup=False):
    return g.decide(intent, grip_recent=grip, sensor_ok=sensor, followup_open=followup, now=now)


def test_gated_kinds():
    assert GATED_KINDS == ("navigate", "cancel", "finish", "resume", "wait")


def test_not_gated_kind_passes():
    assert decide(WaitSpeakerGate(), it("question", "fail")).action == "pass"


def test_followup_open_passes():
    # 미션 자신의 대기 질문("안내가 필요 없으신가요?")에 대한 두 번째 취소 — 앞 명령의 판정을 물려받는다(B4).
    assert decide(WaitSpeakerGate(), it("cancel", "fail"), followup=True).action == "pass"


def test_no_grip_hint():
    assert decide(WaitSpeakerGate(), it("cancel", "pass"), grip=False).action == "hint"


def test_sensor_stale_skips_grip():
    assert decide(WaitSpeakerGate(), it("cancel", "pass"), grip=False, sensor=False).action == "pass"


def test_pass_verdict_passes():
    out = decide(WaitSpeakerGate(), it("cancel", "pass"))
    assert (out.action, out.skip_confirm) == ("pass", False)


def test_missing_verdict_goes_to_identity():
    g = WaitSpeakerGate()
    assert decide(g, it("cancel", "")).action == "identity"
    assert decide(WaitSpeakerGate(), it("cancel", "no_target")).action == "identity"


def test_fail_then_same_command_skips_confirm():
    g = WaitSpeakerGate()
    assert decide(g, it("cancel", "fail")).action == "reask"
    out = decide(g, it("cancel", "fail", joined=0.61), now=3.0)
    assert (out.action, out.intent.intent, out.skip_confirm) == ("pass", "cancel", True)


def test_fail_then_question_replays_stored():
    g = WaitSpeakerGate()
    decide(g, it("navigate", "fail", dest="restroom"))
    out = decide(g, it("question", "pass", joined=0.6), now=3.0)
    assert (out.action, out.intent.intent, out.intent.matched_destination_id, out.skip_confirm) \
        == ("pass", "navigate", "restroom", False)


def test_fail_then_other_command_keeps_confirm():
    g = WaitSpeakerGate()
    decide(g, it("cancel", "fail"))
    out = decide(g, it("navigate", "fail", joined=0.6, dest="office"), now=3.0)
    assert (out.action, out.intent.intent, out.skip_confirm) == ("pass", "navigate", False)


def test_reask_deny_drops():
    g = WaitSpeakerGate()
    decide(g, it("cancel", "fail"))
    assert decide(g, it("deny", "fail", joined=0.6), now=2.0).action == "drop"
    assert decide(g, it("question"), now=3.0).action == "pass"      # 단계가 지워졌다


def test_fail_twice_goes_identity():
    g = WaitSpeakerGate()
    decide(g, it("cancel", "fail"))
    assert decide(g, it("cancel", "fail", joined=0.3), now=3.0).action == "identity"


def test_identity_affirm_passes_with_note():
    g = WaitSpeakerGate()
    decide(g, it("cancel", "fail"))
    decide(g, it("cancel", "fail", joined=0.3), now=3.0)
    out = decide(g, it("affirm"), now=6.0)
    assert (out.action, out.intent.intent, out.skip_confirm, out.note) == ("pass", "cancel", True, "[본인질문] 출발")


def test_identity_affirm_after_different_commands_keeps_confirm():
    g = WaitSpeakerGate()
    decide(g, it("cancel", "fail"))
    decide(g, it("navigate", "fail", joined=0.3, dest="office"), now=3.0)
    out = decide(g, it("affirm"), now=6.0)
    assert (out.intent.intent, out.skip_confirm) == ("navigate", False)


def test_identity_deny_rejects():
    g = WaitSpeakerGate()
    decide(g, it("finish", ""))
    assert decide(g, it("deny"), now=2.0).action == "reject"


def test_identity_other_answer_drops():
    g = WaitSpeakerGate()
    decide(g, it("finish", ""))
    assert decide(g, it("question"), now=2.0).action == "drop"


def test_identity_silence_resets_on_tick():
    g = WaitSpeakerGate()
    decide(g, it("finish", ""))
    g.tick(16.0)
    assert g.stored is None
    assert decide(g, it("affirm"), now=17.0).action == "pass"          # 열린 단계 없음 — 묻지 않은 '네'


# --- 최종 검토 수정 I1 — '같은 명령' = 종류 + 목적지(navigate) + 대기 시간(wait) ------------------------------------

def test_navigate_to_other_destination_is_not_same_command():
    g = WaitSpeakerGate()
    decide(g, it("navigate", "fail", dest="restroom"))
    out = decide(g, it("navigate", "fail", joined=0.61, dest="office"), now=3.0)
    assert (out.action, out.intent.matched_destination_id, out.skip_confirm) == ("pass", "office", False)


def test_navigate_same_destination_skips_confirm():
    g = WaitSpeakerGate()
    decide(g, it("navigate", "fail", dest="restroom"))
    assert decide(g, it("navigate", "fail", joined=0.61, dest="restroom"), now=3.0).skip_confirm is True


def test_wait_with_other_minutes_is_not_same_command():
    g = WaitSpeakerGate()
    decide(g, IntentData(intent="wait", matched_destination_id="", need_confirm=False, safety_flag="normal",
                         wait_minutes=10, speaker_verdict="fail"))
    out = decide(g, IntentData(intent="wait", matched_destination_id="", need_confirm=False, safety_flag="normal",
                               wait_minutes=1, speaker_verdict="fail", speaker_joined=0.6), now=3.0)
    assert out.skip_confirm is False


def test_identity_after_two_different_destinations_keeps_confirm():
    g = WaitSpeakerGate()
    decide(g, it("navigate", "fail", dest="restroom"))
    decide(g, it("navigate", "fail", joined=0.3, dest="office"), now=3.0)
    out = decide(g, it("affirm"), now=6.0)
    assert (out.intent.matched_destination_id, out.skip_confirm) == ("office", False)


# --- 고르기 질문으로 이어지는 이동 요청도 확인한다(2026-11-25 사용자) -------------------------------------------------
# "나 배아파"(두 화장실에 걸린 별칭)는 음성이 clarify + ask_kind=choice 로 넘긴다. 예전엔 이 말을 확인 없이 넘겨 고르기 질문이
# 나가고, 1 s 안팎의 짧은 답 "남자화장실"에서야 확인했다. 첫 말에서 확인하고, 고르기 질문의 답은 그 판정을 물려받는다.

CHOICE = "여자화장실과 남자화장실 중 어디로 갈까요?"


def choice(verdict: str = "", joined: float = -1.0) -> IntentData:
    return IntentData(intent="clarify", matched_destination_id="", need_confirm=False, safety_flag="normal",
                      speaker_verdict=verdict, speaker_joined=joined,
                      ask_text=CHOICE, ask_kind="choice", ask_option_ids=("women", "men"))


def test_choice_request_is_gated():
    assert decide(WaitSpeakerGate(), choice("pass")).action == "pass"
    assert decide(WaitSpeakerGate(), choice("fail")).action == "reask"
    assert decide(WaitSpeakerGate(), choice("")).action == "identity"
    assert decide(WaitSpeakerGate(), choice("no_target")).action == "identity"


def test_other_clarify_is_not_gated():
    plain = IntentData(intent="clarify", matched_destination_id="", need_confirm=False, safety_flag="normal",
                       speaker_verdict="fail", ask_text="어디로 안내해드릴까요?", ask_kind="open")
    g = WaitSpeakerGate()
    assert decide(g, plain).action == "pass"
    assert decide(g, it("navigate", "fail", dest="men"), now=3.0).action == "reask"     # 물려받을 판정이 없다


def test_choice_answer_inherits_the_pass_once():
    g = WaitSpeakerGate()
    decide(g, choice("pass"))
    out = decide(g, it("navigate", "fail", dest="men"), now=8.0)
    assert (out.action, out.intent.matched_destination_id, out.skip_confirm, out.note) \
        == ("pass", "men", False, NOTE_CHOICE_ANSWER)
    assert decide(g, it("navigate", "fail", dest="men"), now=12.0).action == "reask"


def test_choice_answer_after_the_window_is_judged_again():
    g = WaitSpeakerGate()
    decide(g, choice("pass"))
    assert decide(g, it("navigate", "fail", dest="men"), now=CHOICE_ANSWER_SEC + 1.0).action == "reask"


def test_choice_asked_again_keeps_the_pass():
    # 고르기 질문에 "화장실"이라고만 답해 같은 질문이 다시 나갔다 — 그 답도 물려받는다.
    g = WaitSpeakerGate()
    decide(g, choice("pass"))
    assert decide(g, choice("fail"), now=8.0).action == "pass"
    assert decide(g, it("navigate", "fail", dest="men"), now=8.0 + CHOICE_ANSWER_SEC - 1.0).action == "pass"


def test_choice_fail_then_repeat_passes_by_joined_score():
    g = WaitSpeakerGate()
    assert decide(g, choice("fail")).action == "reask"
    out = decide(g, choice("fail", joined=0.61), now=4.0)
    assert (out.action, out.use, out.intent.ask_kind) == ("pass", "current", "choice")
    assert decide(g, it("navigate", "fail", dest="men"), now=10.0).action == "pass"


def test_choice_fail_twice_goes_identity_and_yes_replays_the_stored_question():
    g = WaitSpeakerGate()
    decide(g, choice("fail"))
    assert decide(g, choice("fail", joined=0.3), now=4.0).action == "identity"
    out = decide(g, it("affirm"), now=8.0)
    assert (out.action, out.use, out.intent.ask_text, out.note) == ("pass", "stored", CHOICE, "[본인질문] 출발")
    assert decide(g, it("navigate", "fail", dest="men"), now=14.0).action == "pass"


def test_choice_identity_deny_rejects_and_nothing_is_inherited():
    g = WaitSpeakerGate()
    decide(g, choice(""))
    assert decide(g, it("deny"), now=3.0).action == "reject"
    assert decide(g, it("navigate", "fail", dest="men"), now=6.0).action == "reask"


def test_reask_answered_with_other_talk_replays_the_stored_choice():
    # 되묻기에 고르기 질문이 안 실린 말(질문·글자 없는 clarify)이 왔다 — 보관한 고르기 질문으로 간다.
    for kind in ("question", "clarify"):
        g = WaitSpeakerGate()
        decide(g, choice("fail"))
        out = decide(g, it(kind, "fail", joined=0.6), now=4.0)
        assert (out.action, out.use, out.intent.ask_kind) == ("pass", "stored", "choice")


def test_reask_answered_with_a_choice_request_asks_that_choice():
    g = WaitSpeakerGate()
    decide(g, it("navigate", "fail", dest="food"))
    out = decide(g, choice("fail", joined=0.6), now=4.0)
    assert (out.action, out.use, out.intent.ask_kind) == ("pass", "current", "choice")


def test_reset_drops_the_inherited_pass():
    g = WaitSpeakerGate()
    decide(g, choice("pass"))
    g.reset()
    assert decide(g, it("navigate", "fail", dest="men"), now=5.0).action == "reask"

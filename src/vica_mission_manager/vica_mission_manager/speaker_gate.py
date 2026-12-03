"""대기 중 본인 확인 문 — 손잡이·목소리 판정으로 대기를 끝내는 명령을 받을지 정한다(순수 로직, ROS 모름).

설계: vica-voice-llm/docs/superpowers/specs/2026-11-11-speaker-follow-design.md 4.5·9절 B1~B4.
대기 중 A(안내받던 사람)가 화장실 등에 간 사이 다른 사람이 로봇을 데려가지 못하게 하되, A 는 늘 받아줄 길이
있다: 손잡이 안내 → 되묻기(두 말을 이어 붙인 점수) → 본인 질문("아까 {목적지}로 가자고 하신 사용자님이 맞으신가요?").
멘트는 미션 로직이 말한다 — 여기서는 동작 이름만 정한다.

2026-11-25 사용자: 고르기 질문으로 이어지는 이동 요청("나 배아파" — 두 화장실에 걸린 별칭, 음성이 clarify +
ask_kind=choice 로 넘긴다)도 확인한다. 예전엔 이 말을 그냥 넘겨 고르기 질문이 나가고, 1 s 안팎의 짧은 답
"남자화장실"에서야 확인했다. 첫 말에서 확인하고, 고르기 질문의 답은 그 판정을 물려받는다(CHOICE_ANSWER_SEC).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

GATED_KINDS = ("navigate", "cancel", "finish", "resume", "wait")   # 대기를 끝내는 쪽으로 이어지는 의도(B4)
GATE_WINDOW_SEC = 15.0      # 되묻기·본인 질문의 대답을 기다리는 시간
GRIP_RECENT_SEC = 10.0      # 손잡이 '잡힘' = 이만큼 안에 닿은 적 있음(TTP223 이 쥔 채 약 8 s 뒤 풀림, B2)
CHOICE_ANSWER_SEC = 30.0    # 고르기 질문의 답이 그 질문을 낳은 말의 판정을 물려받는 시간(미션 WAIT_FINISH_REPEAT_SEC 와 같은 값)
NOTE_IDENTITY = "[본인질문] 출발"
NOTE_CHOICE_ANSWER = "[화자] 고르기 질문의 답 — 앞 말의 판정을 물려받음"


def is_choice_ask(intent) -> bool:  # noqa: ANN001
    """음성이 넘긴 목적지 고르기 질문("A와 B 중 어디로 갈까요?")이 실린 말인가 — 여러 곳에 걸린 이동 요청이다."""
    return (intent is not None and intent.intent == "clarify"
            and getattr(intent, "ask_kind", "") == "choice" and bool(getattr(intent, "ask_text", "")))


def gated(intent) -> bool:  # noqa: ANN001
    """확인 대상인가 — 대기를 끝내는 의도(B4)와 고르기 질문으로 이어지는 이동 요청."""
    return intent.intent in GATED_KINDS or is_choice_ask(intent)


@dataclass(frozen=True)
class GateOut:
    action: str                       # pass · hint · reask · identity · reject · drop
    intent: Optional[object] = None   # pass 일 때 이어서 처리할 의도
    use: str = "current"              # current · stored (기록용)
    skip_confirm: bool = False        # 같은 명령을 두 번 들었다 — 확인 질문 생략(D6)
    note: str = ""


def same_command(a, b) -> bool:  # noqa: ANN001
    """확인 질문을 건너뛸 '같은 명령'(D6) — 종류가 같고, navigate 면 목적지, wait 면 대기 시간까지 같다(검토 I1).

    되묻기 답을 잘못 알아들어 다른 곳으로 확인 없이 출발하는 일을 막는다. 건너뛸 확인 질문이 없는 말(고르기 질문 등)은
    같은 명령으로 세지 않는다.
    """
    if a is None or b is None or a.intent != b.intent or a.intent not in GATED_KINDS:
        return False
    if a.intent == "navigate":
        return bool(a.matched_destination_id) and a.matched_destination_id == b.matched_destination_id
    if a.intent == "wait":
        return a.wait_minutes == b.wait_minutes
    return True


class WaitSpeakerGate:
    def __init__(self, joined_threshold: float = 0.50):
        self.joined_threshold = joined_threshold
        self._stage: Optional[str] = None     # None · "reask" · "identity"
        self._stored = None
        self._twice = False
        self._at = 0.0
        self._choice_at: Optional[float] = None   # 확인을 통과한 고르기 질문이 나간 시각 — 그 답이 판정을 물려받는다

    @property
    def stored(self):
        return self._stored

    def reset(self) -> None:
        self._stage, self._stored, self._twice, self._choice_at = None, None, False, None

    def tick(self, now: float) -> None:
        if self._stage is not None and now - self._at > GATE_WINDOW_SEC:
            self.reset()

    def _open(self, stage: str, intent, now: float, twice: bool = False) -> GateOut:
        self._stage, self._stored, self._twice, self._at = stage, intent, twice, now
        return GateOut(stage)

    def _passed(self, out: GateOut, now: float) -> GateOut:
        """통과한 말이 고르기 질문이면 나간 시각을 적는다(reset 뒤에 부른다 — reset 이 이 시각도 지운다)."""
        if is_choice_ask(out.intent):
            self._choice_at = now
        return out

    def decide(self, intent, grip_recent: bool, sensor_ok: bool, followup_open: bool, now: float) -> GateOut:
        self.tick(now)
        kind = intent.intent
        if self._stage == "reask":
            stored = self._stored
            if kind == "deny":
                self.reset()
                return GateOut("drop")
            if intent.speaker_joined >= self.joined_threshold:
                self.reset()
                if same_command(intent, stored):
                    return GateOut("pass", intent, "current", skip_confirm=True)
                if not gated(intent):
                    return self._passed(GateOut("pass", stored, "stored"), now)
                return self._passed(GateOut("pass", intent, "current"), now)
            keep = intent if gated(intent) else stored
            return self._open("identity", keep, now, twice=same_command(intent, stored))
        if self._stage == "identity":
            stored, twice = self._stored, self._twice
            self.reset()
            if kind == "affirm":
                return self._passed(GateOut("pass", stored, "stored", skip_confirm=twice, note=NOTE_IDENTITY), now)
            if kind in ("deny", "cancel"):
                return GateOut("reject")
            return GateOut("drop")
        inherit = self._choice_at is not None and now - self._choice_at <= CHOICE_ANSWER_SEC
        if inherit and kind in GATED_KINDS:
            self._choice_at = None                # 고르기 질문의 답 — 한 번만 물려받는다
            return GateOut("pass", intent, note=NOTE_CHOICE_ANSWER)
        if not gated(intent) or followup_open or inherit:
            return self._passed(GateOut("pass", intent), now)
        if sensor_ok and not grip_recent:
            return GateOut("hint")
        if intent.speaker_verdict == "pass":
            return self._passed(GateOut("pass", intent), now)
        if intent.speaker_verdict in ("", "no_target"):
            return self._open("identity", intent, now)
        return self._open("reask", intent, now)

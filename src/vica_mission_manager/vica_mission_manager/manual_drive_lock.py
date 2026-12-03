"""앱 수동 주행 점유(2026-12-03 사용자 승인 설계).

앱 수동 주행은 /cmd_vel_req 에 바로 쓰므로 미션은 그 사실을 모른다. 그래서 관리자가 수동으로
조종하는 동안 다른 기기에서 목적지·배송·홈 복귀·경비·도킹을 보내거나 지팡이 감지가 접근을 걸면
Nav2 명령과 수동 명령이 /cmd_vel_req 에서 섞였다. 점유한 기기가 있으면 그 요청들을 거절한다.

- 점유: 앱이 첫 버튼을 누를 때 claim(기기 식별값). 쉬는 상태(IDLE·ARRIVED·FAILED)에서만 받는다.
- 유지: 앱이 수동 주행 화면에 있는 동안 1 Hz 로 alive(같은 식별값). 3 s 끊기면 풀린다.
- 해제: 앱의 release, 또는 미션이 쉬는 상태를 벗어날 때(음성 주행·호출 회전 — 음성은 막지 않는다,
  관리자가 눈으로 보고 있다는 사용자 판단), 비상정지.

시간은 호출하는 쪽이 넘긴다(시험에서 시계를 흉내 내지 않게).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

ALIVE_TIMEOUT_SEC = 3.0

MSG_MANUAL_BUSY = "관리자가 수동 주행 중입니다."
MSG_OTHER_OWNER = "다른 기기에서 수동 주행 중입니다."
MSG_NOT_IDLE = "로봇이 다른 일을 하는 중이라 수동 주행을 할 수 없습니다."
MSG_ESTOP = "비상정지 중이라 수동 주행을 할 수 없습니다."
MSG_BAD_OWNER = "기기 식별값이 비어 있습니다."


@dataclass
class ManualDriveLock:
    owner: str = ""
    alive_at: float = 0.0
    timeout_sec: float = ALIVE_TIMEOUT_SEC

    @property
    def active(self) -> bool:
        return bool(self.owner)

    def claim(self, owner: str, now: float, idle: bool, estop: bool) -> tuple[bool, str]:
        """점유 요청. (승인 여부, 응답 문구). 같은 기기가 다시 부르면 갱신으로 본다."""
        owner = owner.strip()
        if not owner:
            return False, MSG_BAD_OWNER
        if estop:
            return False, MSG_ESTOP
        if not idle:
            return False, MSG_NOT_IDLE
        if self.active and self.owner != owner:
            return False, MSG_OTHER_OWNER
        self.owner = owner
        self.alive_at = now
        return True, "수동 주행을 시작합니다."

    def alive(self, owner: str, now: float) -> bool:
        """갱신. 점유한 기기의 것만 받는다(다른 기기의 갱신이 남의 점유를 살려 두지 않게)."""
        if self.active and owner.strip() == self.owner:
            self.alive_at = now
            return True
        return False

    def release(self, owner: str) -> bool:
        """해제. 점유한 기기만 풀 수 있다. 이미 풀렸으면 True(앱이 두 번 불러도 같은 결과)."""
        if not self.active:
            return True
        if owner.strip() != self.owner:
            return False
        self.owner = ""
        return True

    def check(self, now: float, idle: bool, estop: bool) -> Optional[str]:
        """주기 검사. 풀었으면 그 이유, 아니면 None."""
        if not self.active:
            return None
        if estop:
            why = "비상정지"
        elif not idle:
            why = "미션이 쉬는 상태를 벗어남"
        elif now - self.alive_at > self.timeout_sec:
            why = f"갱신 {self.timeout_sec:.0f}초 끊김"
        else:
            return None
        self.owner = ""
        return why

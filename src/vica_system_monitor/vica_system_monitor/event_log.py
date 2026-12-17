"""Append fault transitions to one JSON-lines file per day.

`/robot/events` 는 지나가면 사라진다. 녹화를 켜지 않은 날은 "그때 무슨 고장이 있었나"를
되짚을 수 없었다(2026-12-15 진단). 이 모듈이 발생·악화·해소만 파일로 남긴다.

- 새 노드를 띄우지 않는다. 감시 노드가 발행하는 자리에서 바로 적는다(CPU 를 늘리지 않는다).
- 재알림(REMINDER)은 적지 않는다. 래치 결함은 10초마다 재알림이라 파일이 그것으로 찬다.
- 파일에 못 적어도 감시는 계속된다. 실패는 예외가 아니라 돌려주는 글자로 알린다.
- ROS 에 기대지 않는다. 시각은 벽시계 초로 받는다.

보기: ros2 run vica_system_monitor vica_faults
"""

from datetime import datetime
import json
import os
from typing import Optional

from .event_deduplicator import (
    Event,
    TRANSITION_CLEARED,
    TRANSITION_ESCALATED,
    TRANSITION_RAISED,
)


# 파일에 적는 이름. 여기 없는 전이(REMINDER)는 적지 않는다.
LOGGED = {
    TRANSITION_RAISED: 'raised',
    TRANSITION_ESCALATED: 'escalated',
    TRANSITION_CLEARED: 'cleared',
}

# 하루 파일의 상한. 정상이면 하루 수십 KB 다. 넘으면 어딘가가 계속 오르내리는 것이므로
# 디스크를 지키려고 그날은 멈춘다.
MAX_BYTES = 20 * 1024 * 1024


def event_record(event: Event) -> Optional[dict]:
    """Turn one deduplicator event into a plain dict, or None if not logged."""
    kind = LOGGED.get(event.transition)
    if kind is None:
        return None
    fault = event.fault
    record = {
        'event': kind,
        'component': fault.component,
        'code': fault.fault_code,
        'severity': int(fault.severity),
        'detail': fault.detail,
        'action': fault.suggested_action,
    }
    if kind == 'cleared':
        record['lasted_sec'] = round(
            max(0.0, fault.last_seen_sec - fault.first_seen_sec), 1
        )
    return record


class EventLog:
    """Write records to <directory>/faults_YYYY-MM-DD.jsonl."""

    def __init__(self, directory: str, max_bytes: int = MAX_BYTES) -> None:
        """Remember the folder. 빈 글자면 저장을 끈다."""
        self.directory = os.path.expanduser(directory) if directory else ''
        self.max_bytes = max_bytes
        self._failed = False

    def path_for(self, wall_sec: float) -> str:
        """Return the file that holds the given wall-clock time."""
        day = datetime.fromtimestamp(wall_sec).strftime('%Y-%m-%d')
        return os.path.join(self.directory, f'faults_{day}.jsonl')

    def start(self, wall_sec: float) -> Optional[str]:
        """Mark that monitoring (re)started, so gaps are visible later."""
        return self._append({'event': 'start'}, wall_sec)

    def write(self, event: Event, wall_sec: float) -> Optional[str]:
        """Append one event. 처음 실패했을 때만 이유를 돌려준다."""
        record = event_record(event)
        if record is None:
            return None
        return self._append(record, wall_sec)

    def _append(self, record: dict, wall_sec: float) -> Optional[str]:
        if not self.directory:
            return None
        stamp = datetime.fromtimestamp(wall_sec).isoformat(timespec='milliseconds')
        line = json.dumps({'t': stamp, **record}, ensure_ascii=False) + '\n'
        path = self.path_for(wall_sec)
        try:
            os.makedirs(self.directory, exist_ok=True)
            if os.path.exists(path) and os.path.getsize(path) >= self.max_bytes:
                return self._fail(f'{path} 가 {self.max_bytes} 바이트를 넘어 오늘은 멈춘다')
            with open(path, 'a', encoding='utf-8') as handle:
                handle.write(line)
        except OSError as exc:
            return self._fail(f'{path}: {exc}')
        self._failed = False
        return None

    def _fail(self, reason: str) -> Optional[str]:
        if self._failed:
            return None
        self._failed = True
        return reason

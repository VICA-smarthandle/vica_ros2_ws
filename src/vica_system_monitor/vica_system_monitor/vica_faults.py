"""Show the faults saved by the health monitor, in plain Korean.

    ros2 run vica_system_monitor vica_faults              오늘
    ros2 run vica_system_monitor vica_faults 어제
    ros2 run vica_system_monitor vica_faults 2026-12-15
    ros2 run vica_system_monitor vica_faults --time       시간 순서대로

ROS 없이도 돈다(python3 vica_faults.py). 파일을 읽기만 한다.
"""

import argparse
from datetime import date, timedelta
import json
import os
import sys


DEFAULT_DIR = '~/vica_data/fault_log'
SEVERITY = {0: '정상', 1: '주의', 2: '일부 기능 안 됨', 3: '주행 멈춤', 4: '고장'}
PART = {
    'motor': '모터', 'safety': '안전', 'localization': '위치 추정', 'navigation': '주행',
    'lidar': '라이다', 'perception': '카메라', 'guidance': '손잡이', 'voice': '음성',
    'app': '앱', 'computer': '컴퓨터', 'monitor': '감시',
}
KIND = {'raised': '발생', 'escalated': '더 나빠짐', 'cleared': '풀림'}


def parse_day(text: str, today: date) -> str:
    """Turn 오늘/어제/2026-12-15 into an ISO day."""
    if text in ('', '오늘'):
        return today.isoformat()
    if text == '어제':
        return (today - timedelta(days=1)).isoformat()
    return date.fromisoformat(text).isoformat()


def read_records(path: str) -> list:
    """Read one day. 전원이 꺼지며 잘린 줄은 건너뛴다."""
    records = []
    with open(path, encoding='utf-8', errors='replace') as handle:
        for line in handle:
            try:
                record = json.loads(line)
            except ValueError:
                continue
            if isinstance(record, dict) and 't' in record and 'event' in record:
                records.append(record)
    return records


def summarize(records: list) -> list:
    """Group records by fault. 처음 난 순서대로 돌려준다."""
    faults = {}
    for record in records:
        if record['event'] == 'start':
            # 감시가 다시 켜졌다. 그때까지 안 풀린 것은 끝을 알 수 없다.
            for fault in faults.values():
                if fault['open']:
                    fault['open'], fault['unknown_end'] = False, True
            continue
        key = (record.get('component', '?'), record.get('code', '?'))
        fault = faults.setdefault(key, {
            'component': key[0], 'code': key[1], 'count': 0, 'total_sec': 0.0,
            'first': record['t'], 'open': False, 'unknown_end': False, 'severity': 0,
        })
        fault['last'] = record['t']
        fault['severity'] = max(fault['severity'], int(record.get('severity', 0)))
        if record['event'] == 'raised':
            fault['count'] += 1
            fault['open'] = True
            fault['detail'] = record.get('detail', '')
            fault['action'] = record.get('action', '')
        elif record['event'] == 'cleared':
            fault['open'] = False
            fault['total_sec'] += float(record.get('lasted_sec', 0.0))
            # 자정 전에 발생한 것은 이 파일에 '발생' 줄이 없다.
            fault['count'] = max(fault['count'], 1)
        fault.setdefault('detail', record.get('detail', ''))
        fault.setdefault('action', record.get('action', ''))
    return list(faults.values())


def render(day: str, records: list, by_time: bool) -> str:
    """Build the text to print."""
    lines = [f'{day} 고장 기록']
    if by_time:
        for record in records:
            clock = record['t'][11:19]
            if record['event'] == 'start':
                lines.append(f'{clock}  ── 감시 시작 ──')
                continue
            kind = KIND.get(record['event'], record['event'])
            part = PART.get(record.get('component'), record.get('component', '?'))
            text = f"{clock}  {kind}  [{part}] {record.get('detail', '')}"
            if record['event'] == 'cleared':
                text += f"  ({record.get('lasted_sec', 0)}초 동안)"
            lines.append(text)
        return '\n'.join(lines)
    faults = summarize(records)
    starts = sum(1 for record in records if record['event'] == 'start')
    lines[0] += f' — {len(faults)}가지 (감시를 켠 횟수 {starts})'
    if not faults:
        lines.append('고장이 없었습니다.')
    for fault in faults:
        state = '아직 안 풀림' if fault['open'] else (
            '끝난 때 모름(감시가 꺼짐)' if fault['unknown_end'] else '풀림')
        lines += [
            '',
            f"[{PART.get(fault['component'], fault['component'])}] {fault['detail']}"
            f"  ({SEVERITY.get(fault['severity'], '?')})",
            f"   {fault['count']}번, 처음 {fault['first'][11:19]} · 마지막 {fault['last'][11:19]}, "
            f"합쳐서 {fault['total_sec']:.0f}초, 지금: {state}",
            f"   할 일: {fault['action']}",
            f"   코드: {fault['component']} / {fault['code']}",
        ]
    return '\n'.join(lines)


def main() -> int:
    """Print one day's faults."""
    parser = argparse.ArgumentParser(description='저장된 고장 기록 보기')
    parser.add_argument('day', nargs='?', default='오늘', help='오늘, 어제 또는 2026-12-15')
    parser.add_argument('--time', action='store_true', help='시간 순서대로 모두')
    parser.add_argument('--dir', default=os.environ.get('VICA_FAULT_LOG_DIR', DEFAULT_DIR))
    args = parser.parse_args()
    try:
        day = parse_day(args.day, date.today())
    except ValueError:
        print(f'날짜를 못 알아들었습니다: {args.day} (예: 오늘, 어제, 2026-12-15)')
        return 2
    path = os.path.join(os.path.expanduser(args.dir), f'faults_{day}.jsonl')
    if not os.path.exists(path):
        print(f'{day} 기록이 없습니다: {path}\n(그날 주행 프로그램을 안 켰거나, 저장 기능을 넣기 전입니다)')
        return 1
    print(render(day, read_records(path), args.time))
    return 0


if __name__ == '__main__':
    sys.exit(main())

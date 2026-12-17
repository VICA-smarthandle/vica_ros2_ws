"""고장 이력 저장과 보기(vica_faults)를 ROS 없이 시험한다."""

from datetime import date, datetime
import json

from vica_system_monitor.event_deduplicator import (
    EventDeduplicator,
    Observation,
)
from vica_system_monitor.event_log import EventLog
from vica_system_monitor.vica_faults import parse_day, read_records, render, summarize

SEC = 1_000_000_000
NOON = datetime(2026, 12, 16, 12, 0, 0).timestamp()
LIDAR = Observation('lidar', 'LIDAR_SCAN_STALE', 3, '라이다가 조용합니다.', '선을 봐 주세요.')
ESTOP = Observation('safety', 'SAFETY_ESTOP_LATCHED', 3, '비상정지', '버튼을 푸세요.', latched=True)


def run(log, ticks):
    """Feed one observation list per second through the real deduplicator."""
    dedup = EventDeduplicator(300 * SEC, 10 * SEC, clear_confirm_ticks=2, raise_confirm_ticks=3)
    log.start(NOON)
    for i, observations in enumerate(ticks):
        for event in dedup.update(observations, i * SEC, NOON + i)[0]:
            log.write(event, NOON + i)


def test_raise_and_clear_are_saved_with_duration(tmp_path):
    log = EventLog(str(tmp_path / 'new' / 'folder'))
    run(log, [[]] * 2 + [[LIDAR]] * 8 + [[]] * 5)
    records = read_records(log.path_for(NOON))
    assert [r['event'] for r in records] == ['start', 'raised', 'cleared']
    assert records[1]['code'] == 'LIDAR_SCAN_STALE'
    assert records[1]['detail'] == '라이다가 조용합니다.'
    # 7초 이어진 뒤, 풀렸다고 확정하는 2초(clear_confirm_ticks)가 더해진다.
    assert records[2]['lasted_sec'] == 9.0


def test_latched_reminders_do_not_fill_the_file(tmp_path):
    log = EventLog(str(tmp_path))
    run(log, [[ESTOP]] * 600)
    assert len(read_records(log.path_for(NOON))) == 2      # 시작 + 발생


def test_empty_folder_name_turns_saving_off(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    log = EventLog('')
    run(log, [[LIDAR]] * 5)
    assert list(tmp_path.iterdir()) == []


def test_write_failure_is_reported_once_and_never_raises(tmp_path):
    blocker = tmp_path / 'file'
    blocker.write_text('폴더가 아니라 파일')
    log = EventLog(str(blocker))
    reasons = [log.start(NOON) for _ in range(5)]
    assert reasons[0] and reasons[1:] == [None] * 4


def test_day_file_stops_at_the_limit(tmp_path):
    log = EventLog(str(tmp_path), max_bytes=200)
    reasons = [log.start(NOON) for _ in range(50)]
    assert sum(1 for r in reasons if r) == 1
    assert (tmp_path / 'faults_2026-12-16.jsonl').stat().st_size < 300


def test_new_day_new_file(tmp_path):
    log = EventLog(str(tmp_path))
    log.start(NOON)
    log.start(NOON + 86400)
    assert sorted(p.name for p in tmp_path.iterdir()) == [
        'faults_2026-12-16.jsonl', 'faults_2026-12-17.jsonl']


def test_reader_skips_a_line_cut_by_power_off(tmp_path):
    path = tmp_path / 'faults_2026-12-16.jsonl'
    good = json.dumps({'t': '2026-12-16T12:00:00.000', 'event': 'start'})
    path.write_text(good + '\n{"t": "2026-12-16T12:0')
    assert len(read_records(str(path))) == 1


def test_summary_counts_and_open_state(tmp_path):
    log = EventLog(str(tmp_path))
    run(log, [[LIDAR]] * 5 + [[]] * 5 + [[LIDAR]] * 5)
    fault = summarize(read_records(log.path_for(NOON)))[0]
    assert (fault['count'], fault['open']) == (2, True)
    text = render('2026-12-16', read_records(log.path_for(NOON)), by_time=False)
    assert '2번' in text and '아직 안 풀림' in text and '선을 봐 주세요.' in text
    assert '[라이다] 라이다가 조용합니다.' in text
    assert '[라이다]' in render('2026-12-16', read_records(log.path_for(NOON)), by_time=True)


def test_restart_leaves_the_end_unknown(tmp_path):
    log = EventLog(str(tmp_path))
    run(log, [[LIDAR]] * 5)
    log.start(NOON + 60)
    fault = summarize(read_records(log.path_for(NOON)))[0]
    assert (fault['open'], fault['unknown_end']) == (False, True)


def test_day_words():
    today = date(2026, 12, 16)
    assert parse_day('오늘', today) == '2026-12-16'
    assert parse_day('어제', today) == '2026-12-15'
    assert parse_day('2026-12-01', today) == '2026-12-01'

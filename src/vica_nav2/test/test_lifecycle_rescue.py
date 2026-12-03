"""lifecycle_rescue 판정과 launch 배선(2026-12-03 collision_monitor 활성화 멈춤)."""
from pathlib import Path

from vica_nav2.lifecycle_rescue import FAIL_MARK, next_action

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'nav2_map_test.launch.py'


def test_active_is_done():
    assert next_action('active', None) == 'done'
    assert next_action('active', 'inactive') == 'done'


def test_acts_only_when_same_idle_state_seen_twice():
    # 한 번 본 것으로는 손대지 않는다 — 정상 기동 중인 관리자와 겹치지 않게
    assert next_action('inactive', None) == 'wait'
    assert next_action('inactive', 'unconfigured') == 'wait'
    assert next_action('inactive', 'inactive') == 'activate'
    assert next_action('unconfigured', 'unconfigured') == 'configure'


def test_transitional_or_unreadable_waits():
    assert next_action('configuring', 'configuring') == 'wait'
    assert next_action('activating', 'activating') == 'wait'
    assert next_action(None, None) == 'wait'
    assert next_action('finalized', 'finalized') == 'wait'


def test_fail_mark_matches_mode_node_grep():
    # 모드 노드(scripts/autostart/mode_logic.py)가 이 글자로 Nav2 기동 중단을 본다
    assert FAIL_MARK == '[lifecycle 확인] 실패'


def test_launch_runs_rescue_for_collision_monitor():
    src = LAUNCH.read_text(encoding='utf-8')
    assert '"vica_nav2.lifecycle_rescue"' in src
    assert '"--node", "collision_monitor"' in src
    # 관리자가 멈추면 응답이 없는 manage_nodes 재시도는 쓰지 않는다
    assert 'lifecycle_manager_collision_monitor/manage_nodes' not in src

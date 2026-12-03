"""lifecycle 노드를 관리자 없이 직접 active 로 올린다(2026-12-03, collision_monitor).

12-03 20:03 실기: lifecycle_manager_collision_monitor 가 configure 응답을 잃고
(`failed to send response to /collision_monitor/change_state`) 그 자리에서 멈췄다.
nav2_util change_state(transition) 은 시간제한이 없어(service_client.hpp invoke 기본 -1)
관리자는 영원히 기다리고, 같은 스레드의 manage_nodes 도 못 받는다 — 12 s 재시도 호출이
13분 넘게 응답 없이 걸려 있었다. collision_monitor 가 inactive 로 남아 /cmd_vel_req 가 0 →
도킹 복귀·원격 주행이 'Failed to make progress' 만 되풀이했다(bag_moved_200242).

그래서 관리자를 거치지 않고 노드에 직접 묻고 필요한 전이만 시킨다. keepout 구조(ed0883c)와
같은 처방이지만 ros2 CLI 대신 rclpy 한 프로세스로 한다 — CLI 를 여러 번 띄우지 않고,
매달린 CLI 를 죽일 일도 없다. 모든 호출에 시간제한을 둔다. active 를 확인하면 바로 끝난다.

정상 기동 중인 관리자와 겹치지 않게, unconfigured·inactive 가 두 번 연속(간격 interval)
같을 때만 전이를 시킨다. 전이 중 상태(configuring 등)나 못 읽음은 기다린다.
끝내 active 가 안 되면 '[lifecycle 확인] 실패' 줄을 남기고 1 로 끝난다 — 모드 노드가 이 줄을
Nav2 기동 중단으로 보고 한 번 다시 띄운다.
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from typing import Optional

TAG = "[lifecycle 확인]"
FAIL_MARK = f"{TAG} 실패"

# lifecycle_msgs/msg/State 의 primary state 이름(전이 중 상태는 configuring 등).
TRANSITION_CONFIGURE = 1
TRANSITION_ACTIVATE = 3


def next_action(label: Optional[str], prev: Optional[str]) -> str:
    """이번 확인에서 할 일: done · wait · configure · activate.

    label = 지금 읽은 상태 이름(못 읽으면 None), prev = 직전에 읽은 이름.
    """
    if label == "active":
        return "done"
    if label in ("unconfigured", "inactive") and label == prev:
        return "configure" if label == "unconfigured" else "activate"
    return "wait"


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--node", required=True)
    ap.add_argument("--deadline", type=float, default=60.0, help="이만큼(초) 안에 active 가 안 되면 실패")
    ap.add_argument("--interval", type=float, default=3.0)
    args = ap.parse_args(argv)

    import rclpy
    from lifecycle_msgs.srv import ChangeState, GetState

    rclpy.init()
    node = rclpy.create_node(f"lifecycle_rescue_{args.node}")
    log = node.get_logger()
    get_cli = node.create_client(GetState, f"/{args.node}/get_state")
    set_cli = node.create_client(ChangeState, f"/{args.node}/change_state")

    def call(cli, req, timeout):
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
        return fut.result() if fut.done() else None

    end = time.monotonic() + args.deadline
    prev: Optional[str] = None
    acted = False
    rc = 1
    try:
        while time.monotonic() < end:
            res = call(get_cli, GetState.Request(), 2.0)
            label = res.current_state.label if res is not None else None
            act = next_action(label, prev)
            if act == "done":
                if acted:
                    log.warn(f"{TAG} {args.node}: 관리자 없이 직접 active 로 올렸다")
                else:
                    log.info(f"{TAG} {args.node}: 이미 active, 할 일 없음")
                rc = 0
                break
            if act in ("configure", "activate"):
                log.warn(f"{TAG} {args.node}: {label} 가 이어진다 — {act} 를 직접 시킨다")
                acted = True
                req = ChangeState.Request()
                req.transition.id = TRANSITION_CONFIGURE if act == "configure" else TRANSITION_ACTIVATE
                if call(set_cli, req, 5.0) is None:
                    log.warn(f"{TAG} {args.node}: {act} 응답 없음 — 상태를 다시 읽는다")
                prev = None     # 전이 뒤에는 새로 두 번 확인
                continue
            prev = label
            time.sleep(args.interval)
        else:
            log.error(f"{FAIL_MARK}: {args.node} 가 {args.deadline:.0f} s 안에 active 가 안 됨"
                      f"(마지막 상태 {prev or '못 읽음'})")
    finally:
        # destroy_node·rclpy.shutdown 은 쓰지 않는다 — 12-03 20:31 실기에서 판정·로그를 다 마친 뒤
        # DDS 정리에서 futex 대기로 2분 넘게 안 끝났다(47 MB 가 Nav2 가 내려갈 때까지 남음).
        # 할 일은 끝났으니 출력만 비우고 바로 나간다.
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(rc)


if __name__ == "__main__":
    main()

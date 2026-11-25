"""vica_mission_manager launch.

목적지/지도 파일 경로는 ROS parameter 로 절대경로를 넘긴다
(env var·상대경로는 배포/권한 취약 — 계획 결정 자동⑥).

사용 예:
    ros2 launch vica_mission_manager mission_manager.launch.py
    ros2 launch vica_mission_manager mission_manager.launch.py \
        destinations_yaml:=/path/to/destinations.yaml map_yaml:=/path/to/map.yaml
"""
import os
from typing import List

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _docking_nodes(map_id) -> List[Node]:
    """도킹 노드(2026-11-18) — 미션이 유일한 지휘자라 미션과 같이 뜨고 같이 내린다.

    같은 목적지 파일 경로·지도 이름을 받아 같은 폴더의 dock.yaml 을 쓴다. 평소 구독 0개.
    vica_docking 이 빌드되지 않은 설치본이면 조용히 뺀다(미션은 도킹 없이 그대로 돈다).
    """
    try:
        share = get_package_share_directory("vica_docking")
    except PackageNotFoundError:
        return []
    return [
        Node(
            package="vica_docking",
            executable="vica_docking_node",
            name="vica_docking",
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_docking")),
            parameters=[
                os.path.join(share, "config", "docking.yaml"),
                {
                    "destinations_path": ParameterValue(
                        LaunchConfiguration("destinations_yaml"), value_type=str),
                    "map_id": ParameterValue(map_id, value_type=str),
                    "trace_dir": ParameterValue(
                        LaunchConfiguration("docking_trace_dir"), value_type=str),
                },
            ],
        )
    ]


def generate_launch_description() -> LaunchDescription:
    map_id = LaunchConfiguration("map_id")
    storage_root = LaunchConfiguration("destination_storage_root")
    default_storage_root = PathJoinSubstitution(
        [EnvironmentVariable("HOME"), "vica_data", "destinations"]
    )
    default_destinations = PathJoinSubstitution(
        [storage_root, map_id, "destinations.yaml"]
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("map_id", default_value="vica_map_0630"),
            DeclareLaunchArgument(
                "destination_storage_root",
                default_value=default_storage_root,
            ),
            DeclareLaunchArgument(
                "destinations_yaml",
                default_value=default_destinations,
            ),
            DeclareLaunchArgument("map_yaml", default_value=""),
            # 도킹(2026-11-18). false 면 도킹 노드를 띄우지 않는다. 시험 기록 폴더는 비우면 남기지 않는다.
            DeclareLaunchArgument("use_docking", default_value="true"),
            DeclareLaunchArgument("docking_trace_dir", default_value=""),
            DeclareLaunchArgument("confirm_timeout_sec", default_value="30.0"),
            DeclareLaunchArgument("estop_release_grace_sec", default_value="1.0"),
            # 사람에게 다가가는 구간의 최대속도(주행 상한의 %). 기본 100 % = 0.5 m/s.
            # 등록 목적지와 달리 감속 사다리 없이 처음부터 끝까지 이 값이다.
            # 2026-09-09 실기: 60 % 일 때 접근 19.6 초 -> 100 % 에서 7.9 초.
            DeclareLaunchArgument(
                "person_approach_speed_percent", default_value="100.0"),
            # 접근 감속 단계. 두 배열은 순번끼리 짝이며 개수가 같아야 한다.
            # 잔여거리가 1.0 m 이하면 80 %, 0.5 m 이하면 60 %로 최대속도 상한을
            # 내린다. 한 번 내려간 제한은 그 Goal 동안 풀리지 않는다.
            # 2026-08-01 실주행 뒤 (1.5,70)(1.0,55)(0.5,40)에서 조정했다 —
            # 제한이 회전에도 걸려 도착 직전 제자리 회전이 9도/초로 느려졌다.
            # 값의 근거와 위험(마지막 구간 회전 지연)은 approach_speed.py 참조.
            #
            # 2026-08-30: 거리만 [1.0, 0.5] -> [0.8, 0.4] 로 당긴다. 비율은 그대로다.
            # (approach_speed.py 의 DEFAULT_APPROACH_STAGES 는 설계 기본값이므로
            #  건드리지 않는다. 실기 값은 여기서 정한다 — 그 파일 주석의 원칙이다.)
            #
            # 왜: max_vel_x 를 0.26 -> 0.5 로 올린 뒤 이 사다리가 재검토되지 않았다.
            # 같은 60 % 라도 속도가 두 배라 도착 직전 상황이 달라졌다.
            #
            #                    설계(0.26/0.4)   지금(0.50/0.5)
            #   0.5 m 이내 60 %   직진 0.156 m/s   직진 0.300 m/s
            #                     정지거리 5.2 cm  정지거리 10.8 cm  <- 두 배
            #                     회전 13.8 도/초  회전 17.2 도/초   <- 오히려 빠름
            #
            # 즉 **회전은 설계보다 빨라졌고 정지 낙차만 두 배가 됐다.** 사용자가
            # 느낀 "도착 직전이 답답하다"는 무제한 구간(28.6 도/초)과의 대비였다.
            #
            # 두 요구가 부딪힌다 — 부드럽게 멈추려면 비율을 낮춰야 하는데
            # /speed_limit 은 비율 하나로 max_vel_x 와 max_vel_theta 를 **같이**
            # 줄이므로 회전이 함께 느려진다. 그래서 이번에는 비율을 건드리지 않고
            # **감속 구간을 짧게** 하는 쪽을 택했다(사용자 판정).
            #
            #   60 % 구간 길이   25 cm -> 15 cm   (도착 판정 0.25 m 기준)
            #   0.5 -> 0.3 m/s 감속에 필요한 거리는 3.2 cm 라 여유가 남는다
            #
            # 정지 낙차(10.8 cm)는 그대로다. 그것까지 잡으려면 비율을 낮추거나,
            # /speed_limit 대신 max_vel_x 만 직접 낮추는 길을 열어야 한다
            # (후자는 표준 통로를 벗어나므로 필요가 확실해질 때 연다).
            DeclareLaunchArgument(
                "approach_slowdown_distances_m",
                default_value="[0.8, 0.4]",
            ),
            DeclareLaunchArgument(
                "approach_speed_limit_percents",
                default_value="[80.0, 60.0]",
            ),
            # 사람 접근 goal 에만 쓰는 레일 없는 트리(2026-10-02 run60). "auto" 는 vica_nav2 의
            # behavior_trees/vica_navigate_to_pose_approach.xml, 빈 문자열은 끔(접근도 레일).
            DeclareLaunchArgument("approach_bt_xml", default_value="auto"),
            # 대기 장소(2026-10-07). 사용자 안내 goal 은 위치만 판정하는 트리(도착 회전 없음),
            # 대기 장소로 혼자 가는 길은 레일 없는 트리. 빈 문자열은 끔(둘 다 기본 레일 트리 —
            # 안내 도착에서 다시 방향을 맞추고, 대기 장소도 레일로 간다).
            DeclareLaunchArgument("guided_bt_xml", default_value="auto"),
            DeclareLaunchArgument("guided_no_rail_bt_xml", default_value="auto"),
            DeclareLaunchArgument("wait_spot_bt_xml", default_value="auto"),
            DeclareLaunchArgument("current_floor", default_value="-1"),
            DeclareLaunchArgument("current_building", default_value=""),
            DeclareLaunchArgument("estop_pulse_sec", default_value="3.0"),
            # 접근(거절·무응답) 뒤 홈 복귀. 2026-09-04 사용자 결정으로 기본 켬 —
            # 촬영에서 "물러납니다" 하고 제자리에 서 있는 것이 어색했다.
            # 끄려면 auto_return_home:=false. 켜면 사람이 부르지 않아도 로봇이
            # 홈까지 달리므로, 통행이 잦은 곳에서는 끄는 편이 안전하다.
            DeclareLaunchArgument("auto_return_home", default_value="true"),
            # 마이크 각도 증가 방향(+1 반시계 / -1 시계, 호출 접근 설계 §5).
            # 실측값 +1.0 확정(2026-09-10, 컨트롤러가 사용자와 2회 걷기 측정) —
            # 로봇을 마주 보고 사용자 기준 오른쪽으로 이동 -> 마이크 각도 0°에서
            # 119°로 증가 -> 반시계 증가 -> Nav2 규약과 같은 부호. 틀리면
            # 로봇이 호출 방향의 정반대로 돈다.
            DeclareLaunchArgument("wake_doa_sign", default_value="1.0"),
            # 고개를 돌린 뒤 사람을 찾는 시간(초). 회전 완료 갱신(1 Hz, 최대
            # 1.0 s)과 detection_gate 의 stable 1.0 s + still window 3.0 s 를
            # 더한 바닥값이 4.2~4.5 s 라 여유가 1.5 s 뿐이었다 — 8.0 으로 올린다
            # (2026-09-10 재검토. 근거는 mission_logic.SEEK_LOOK_SEC 주석).
            DeclareLaunchArgument("seek_look_sec", default_value="6.0"),
            # 근접 호출(2026-09-10 확장). 부른 사람이 이보다 가까우면 접근 goal
            # (1.1 m)이 이미 지나간 자리라 걸어가지 않고 그 자리에서 바로
            # 질문한다. vica_perception detection_gate 의 min_distance_m 과 값은
            # 같지만(1.5) 별개 파라미터다 — Mission 은 그 감지기 상수를 모른다.
            DeclareLaunchArgument("near_call_max_m", default_value="1.5"),
            # 이보다 가까우면 수락해도 회전하지 않는다 — 손잡이가 뒤로 길게 나와
            # 있어 이 거리의 180도 회전은 손잡이가 사람을 칠 수 있다
            # (mission_logic.NEAR_CALL_NO_SPIN_M 주석, 2026-09-10 사용자 결정).
            DeclareLaunchArgument("near_call_no_spin_m", default_value="1.0"),
            # 핸들 쪽(로봇 뒤) 호출 사각지대(도) — 정면 사각지대(10°)의
            # 거울쌍이다. 회전량이 이보다 크면(부채꼴 180°±55°, 11-25 XVF3800) 소리가 핸들
            # 옆에서 왔다는 뜻이라 카메라 확인 없이 곧바로 접근 질문을 낸다
            # (mission_logic.HANDLE_SIDE_MIN_YAW_RAD 주석, 2026-09-10 사용자
            # 결정). 실기에서 뒤쪽 호출의 DOA 가 163°~185° 안에 들어와 ±45°는
            # 넉넉한 여유다 — 실기에서 폭을 조정한다.
            DeclareLaunchArgument("handle_side_min_yaw_deg", default_value="125.0"),  # 11-25 XVF3800 (전 135)
            # 홈 복귀 중 호출로 브레이크가 걸린 뒤 이만큼 침묵하면 떠나기
            # 예고를 내고(MSG_LEAVING_NOTICE 재사용) LEAVING_GRACE_SEC(3초)
            # 뒤 복귀를 재개한다(2026-09-10 사용자 승인 흐름). 기준은
            # 브레이크가 걸린 시각 — 청취 창(음성 쪽) 길이와는 무관하다.
            DeclareLaunchArgument("return_resume_sec", default_value="15.0"),
            # 온보딩("이제 어디로 가고 싶으신가요?") 뒤 STT 가 빈손으로
            # 닫히면 한 번 되묻고, 그래도 빈손이면 이만큼 더 기다렸다 떠남을
            # 예고한다(실기 2026-09-11). return_resume_sec 과 값·뜻이 같다 —
            # 근거는 mission_logic.DEST_RETRY_RETURN_SEC 주석.
            DeclareLaunchArgument("dest_retry_return_sec", default_value="0.0"),
            # 손잡이 터치 × 진동 (2026-09-30). 실기에서 조정할 값만 인자로 연다
            # — 나머지(80 %·반복 15 s·포기 180 s)는 노드 기본값이다. 2026-10-21 잡음 창도 연다.
            # grip_release_grace_sec: 이만큼 계속 놓으면 선다. **고쳐 잡기 공백을
            # bag 으로 잰 뒤 확정할 값**(설계 7절 4번) — 실측 전 활성 주행 금지.
            # 2026-10-21 사용자 "놓침을 느끼면 바로 중지" → 0.5 → 0.1. 이 값 앞에 펌웨어 TOUCH_HOLD_MS 200 ms(뗀 뒤
            # '잡음' 유지)·프레임 ≤50 ms·드라이버 읽기 ≤50 ms 가 있고, 뒤에 미션 판정 주기(tick_hz 5 = 0.2 s)가 있어
            # 손을 뗀 뒤 주행 취소까지 약 0.35~0.6 s. 0.2 s 보다 짧은 값은 판정 주기에 묶여 "다음 판정"과 같다.
            # 걸으며 고쳐 잡다 헛정지가 잦으면 다시 올린다.
            DeclareLaunchArgument("grip_release_grace_sec", default_value="0.1"),
            # grip_enter_window_sec: 최근 이만큼 중 80 % 를 잡고 있으면 '잡음'으로 본다(잡기 대기·다시 잡기 출발 앞 단계).
            # 2026-10-21 사용자 "잡음이 인식되면 바로 높낮이 멘트" → 노드 기본 2.0 → 1.0.
            DeclareLaunchArgument("grip_enter_window_sec", default_value="1.0"),
            # grip_wait_timeout_sec: 손잡이 안내 뒤 이만큼 못 잡으면 비활성으로 온보딩.
            # [시연 2026-10-06] 15.0 → 5.0. 터치 모듈 고장(손 안 대도 "잡음") 중 시연을
            # 위해 진동 안내를 5초만 하고 넘어간다. 모듈을 고치면 15.0 으로 되돌린다.
            # 2026-10-20 사용자: 터치를 다시 켜도 5.0 그대로 둔다.
            # 2026-10-21 5.0 → 10.0: 시계는 힌트 시작부터 도는데 힌트 말이 약 3.3 s 라, 5 s 면 말이 끝난 뒤
            # 잡을 틈이 1.7 s 뿐이다 — 10-21 07:47 실기에서 잡기를 인식 못 하고 비활성으로 넘어갔다.
            DeclareLaunchArgument("grip_wait_timeout_sec", default_value="10.0"),
            # grip_assume_held: 켜면 대기 시간이 다 되면 잡은 것으로 넘어가고(확인 진동 +
            # 온보딩), 주행 중 손 놓침 정지를 쓰지 않는다. [시연 2026-10-06] true —
            # 터치 OUT 선을 빼고 시연한다. 모듈을 고치면 false 로 되돌린다.
            # 2026-10-20 false 로 되돌림(사용자) — 터치센서 장착·연동 뒤. 손 놓침 정지가 다시 걸린다.
            DeclareLaunchArgument("grip_assume_held", default_value="false"),
            # grip_release_stop: 주행 중 손 놓침 정지. 2026-10-21 사용자 결정으로 끔 — 터치는 처음 잡기에만 쓴다
            # (손잡이 터치 칩이 8.4 s 넘게 쥐면 혼자 '놓음'이 됨, 10-21 실측). 켜면 위 grip_release_grace_sec 가 쓰인다.
            DeclareLaunchArgument("grip_release_stop", default_value="false"),
            # speaker_gate: 대기 중 주행·종료·취소를 손잡이 + 목소리 판정(되묻기·본인 질문)으로만 받는다
            # (2026-11-11 설계 speaker-follow). 음성 쪽 VICA_SPK_FOLLOW=on 과 함께 켠다. 기본 꺼짐 = 지금 그대로.
            DeclareLaunchArgument("speaker_gate", default_value="false"),
            DeclareLaunchArgument("spk_joined_threshold", default_value="0.50"),
            # speaker_gate_grip: 대기 중 명령에 손잡이 접촉(최근 10 s)도 요구. 2026-11-14 실기에서 불편해 기본 꺼짐.
            DeclareLaunchArgument("speaker_gate_grip", default_value="false"),
            # 아래 셋(reask_ladder·wake_revive·answer_field) — 다섯 개(음성 .env 의 VICA_RECUT·VICA_ANSWER + 이 셋)는 한 묶음으로
            # 켜고 끈다(전체 검토 I3 · I4 · I5, 어긋나면 미션 노드가 기동 때 경고 한 줄). 설치본은 복사본이라 기본값을 바꾸면
            # colcon build --packages-select vica_mission_manager 뒤 미션을 다시 켜야 한다(소스만 되돌리면 켜진 채 남는다).
            # reask_ladder: 세 단계 되묻기(원칙 8 · 31, 2026-11-21) — 못 알아들으면 다시 말씀 → 더 크게 또박또박 → (안내 주행
            # 중만) 직원 도움. 대답이 없으면 꺼진 상태와 같이 원래 질문을 다시 말한다(2026-11-23). 질문이 없을 때의 못 알아들은
            # 말도 되묻는다. 음성 VICA_RECUT=on 과 함께
            # (없으면 옆 사람 말에도 되묻는다). 기본 꺼짐 = 지금 그대로.
            DeclareLaunchArgument("reask_ladder", default_value="false"),
            # wake_revive: "비카야" 뒤 처리(원칙 13 · 3, 2026-11-21) — 호출(듣기 창 안의 "비카야" 포함)이 확인 질문·"안내를
            # 취소할까요?"·"직원의 도움이 필요하신가요?"·"다시 출발할까요?"를 조용히 접고, 40초 안의 "응"에는 실행하지 않고 그
            # 질문을 다시 한다. 호출어만 들린 말은 되묻기 횟수에 세지 않는다. 기본 꺼짐 = 지금 그대로.
            DeclareLaunchArgument("wake_revive", default_value="false"),
            # answer_field: 대답 칸으로 처리(원칙 6 · 3, 2026-11-21) — 음성이 열린 질문의 대답 칸(yes·no·목적지·분·못 알아들음)을
            # 실어 오면 의도보다 먼저 본다. 일시정지 중 "다시 출발할까요?"를 미션이 묻는다 · 확인 질문 중 같은 곳을 다시 말하면
            # 다시 묻는다 · 음성 VICA_ANSWER=on 과 함께. 기본 꺼짐 = 지금 그대로.
            DeclareLaunchArgument("answer_field", default_value="false"),
            # obstacle_narration: 주행 중 장애물 안내(2026-10-09, 설계서 5절 2단계). false 면 구독도 안 한다.
            DeclareLaunchArgument("obstacle_narration", default_value="true"),
            # 경비(순찰) 모드(2026-11-14, ~/vica_data/patrol_plan/SPEC.md 4.A). 값은 사용자 결정·11-10·11 실기 근거.
            # patrol_dwell_sec: 지점마다 서 있는 시간(그동안 소리를 민감하게 듣고 불 켜짐을 본다).
            DeclareLaunchArgument("patrol_dwell_sec", default_value="3.0"),
            # 확인 전까지 문장을 되풀이하는 간격 — "침입자 발생" 3초, "불 켜짐 감지" 10초.
            DeclareLaunchArgument("patrol_intruder_repeat_sec", default_value="3.0"),
            DeclareLaunchArgument("patrol_light_repeat_sec", default_value="10.0"),
            # 확인 전까지 경보 이벤트를 앱에 다시 보내는 간격.
            DeclareLaunchArgument("patrol_alarm_resend_sec", default_value="10.0"),
            # 감지 노드 정상 신호(1 Hz)가 이만큼 없으면 카메라 끊김 경보.
            DeclareLaunchArgument("patrol_detector_timeout_sec", default_value="3.0"),
            # 시작 뒤 감지 노드 준비를 기다리는 상한. 넘으면 순찰을 끝낸다(detector_not_ready).
            DeclareLaunchArgument("patrol_arming_timeout_sec", default_value="15.0"),
            # 순찰 구간 속도 상한(m/s). /speed_limit 절대값으로 낸다. 0 이면 상한 없음.
            DeclareLaunchArgument("patrol_speed_mps", default_value="0.6"),
            # 구간이 연속으로 이만큼 실패하면 순찰을 끝낸다(nav_failed).
            DeclareLaunchArgument("patrol_max_leg_failures", default_value="3"),
            # 경보 기록(events.jsonl) 폴더 — 감지 노드의 영상·사진과 같은 폴더.
            DeclareLaunchArgument(
                "patrol_media_dir",
                default_value=PathJoinSubstitution(
                    [EnvironmentVariable("HOME"), "workspaces", "isaac_ros-dev", "vica_patrol"]),
            ),
            # name= 을 지정하지 않는다: launch 의 name 리매핑은 프로세스 안의
            # 모든 노드(BasicNavigator 포함)에 적용되어 이름 충돌을 일으킨다.
            Node(
                package="vica_mission_manager",
                executable="mission_manager",
                output="screen",
                parameters=[
                    {
                        "destinations_yaml": LaunchConfiguration("destinations_yaml"),
                        "map_id": map_id,
                        "map_yaml": LaunchConfiguration("map_yaml"),
                        "confirm_timeout_sec": LaunchConfiguration("confirm_timeout_sec"),
                        "estop_release_grace_sec": LaunchConfiguration(
                            "estop_release_grace_sec"
                        ),
                        "person_approach_speed_percent": ParameterValue(
                            LaunchConfiguration("person_approach_speed_percent"),
                            value_type=float,
                        ),
                        # 노드는 double 배열로 선언한다. launch 인자는 문자열이라
                        # value_type 을 지정해야 "[1.5, 1.0, 0.5]" 가 배열로 해석된다.
                        "approach_slowdown_distances_m": ParameterValue(
                            LaunchConfiguration("approach_slowdown_distances_m"),
                            value_type=List[float],
                        ),
                        "approach_speed_limit_percents": ParameterValue(
                            LaunchConfiguration("approach_speed_limit_percents"),
                            value_type=List[float],
                        ),
                        "approach_bt_xml": ParameterValue(
                            LaunchConfiguration("approach_bt_xml"), value_type=str),
                        "guided_bt_xml": ParameterValue(
                            LaunchConfiguration("guided_bt_xml"), value_type=str),
                        "guided_no_rail_bt_xml": ParameterValue(
                            LaunchConfiguration("guided_no_rail_bt_xml"), value_type=str),
                        "wait_spot_bt_xml": ParameterValue(
                            LaunchConfiguration("wait_spot_bt_xml"), value_type=str),
                        "current_floor": LaunchConfiguration("current_floor"),
                        "current_building": LaunchConfiguration("current_building"),
                        "auto_return_home": ParameterValue(
                            LaunchConfiguration("auto_return_home"),
                            value_type=bool,
                        ),
                        "wake_doa_sign": ParameterValue(
                            LaunchConfiguration("wake_doa_sign"),
                            value_type=float,
                        ),
                        "seek_look_sec": ParameterValue(
                            LaunchConfiguration("seek_look_sec"),
                            value_type=float,
                        ),
                        "near_call_max_m": ParameterValue(
                            LaunchConfiguration("near_call_max_m"),
                            value_type=float,
                        ),
                        "near_call_no_spin_m": ParameterValue(
                            LaunchConfiguration("near_call_no_spin_m"),
                            value_type=float,
                        ),
                        "handle_side_min_yaw_deg": ParameterValue(
                            LaunchConfiguration("handle_side_min_yaw_deg"),
                            value_type=float,
                        ),
                        "return_resume_sec": ParameterValue(
                            LaunchConfiguration("return_resume_sec"),
                            value_type=float,
                        ),
                        "dest_retry_return_sec": ParameterValue(
                            LaunchConfiguration("dest_retry_return_sec"),
                            value_type=float,
                        ),
                        "grip_release_grace_sec": ParameterValue(
                            LaunchConfiguration("grip_release_grace_sec"),
                            value_type=float,
                        ),
                        "grip_wait_timeout_sec": ParameterValue(
                            LaunchConfiguration("grip_wait_timeout_sec"),
                            value_type=float,
                        ),
                        "grip_enter_window_sec": ParameterValue(
                            LaunchConfiguration("grip_enter_window_sec"),
                            value_type=float,
                        ),
                        "grip_assume_held": ParameterValue(
                            LaunchConfiguration("grip_assume_held"),
                            value_type=bool,
                        ),
                        "grip_release_stop": ParameterValue(
                            LaunchConfiguration("grip_release_stop"),
                            value_type=bool,
                        ),
                        "speaker_gate": ParameterValue(
                            LaunchConfiguration("speaker_gate"),
                            value_type=bool,
                        ),
                        "spk_joined_threshold": ParameterValue(
                            LaunchConfiguration("spk_joined_threshold"),
                            value_type=float,
                        ),
                        "speaker_gate_grip": ParameterValue(
                            LaunchConfiguration("speaker_gate_grip"),
                            value_type=bool,
                        ),
                        "reask_ladder": ParameterValue(
                            LaunchConfiguration("reask_ladder"),
                            value_type=bool,
                        ),
                        "wake_revive": ParameterValue(
                            LaunchConfiguration("wake_revive"),
                            value_type=bool,
                        ),
                        "answer_field": ParameterValue(
                            LaunchConfiguration("answer_field"),
                            value_type=bool,
                        ),
                        "obstacle_narration": ParameterValue(
                            LaunchConfiguration("obstacle_narration"),
                            value_type=bool,
                        ),
                        **{
                            name: ParameterValue(
                                LaunchConfiguration(name), value_type=float)
                            for name in (
                                "patrol_dwell_sec", "patrol_intruder_repeat_sec",
                                "patrol_light_repeat_sec", "patrol_alarm_resend_sec",
                                "patrol_detector_timeout_sec", "patrol_arming_timeout_sec",
                                "patrol_speed_mps")
                        },
                        "patrol_max_leg_failures": ParameterValue(
                            LaunchConfiguration("patrol_max_leg_failures"),
                            value_type=int,
                        ),
                        "patrol_media_dir": ParameterValue(
                            LaunchConfiguration("patrol_media_dir"), value_type=str),
                    }
                ],
            ),
            # 진행순서 ③: 긴급어 → E-stop 래치 체인 배선.
            # 정지의 권위는 vica_safety/emergency_stop_node 중앙 래치이고
            # (vica_safety safety_bringup으로 별도 기동), 이 브리지는 방아쇠만 당긴다.
            Node(
                package="vica_mission_manager",
                executable="emergency_estop_bridge",
                output="screen",
                parameters=[{"pulse_sec": LaunchConfiguration("estop_pulse_sec")}],
            ),
            *_docking_nodes(map_id),
        ]
    )

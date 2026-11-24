#!/usr/bin/env python3
"""Let the operator place Nav2's initial pose from the app, and check it first.

**왜 필요한가.** Nav2 를 켜면 AMCL 은 자기가 어디 있는지 모른다. 지금까지는 젯슨
화면의 RViz 에서 2D Pose Estimate 로 찍어 줬다. 관리자 앱만 들고 현장에 나가면
그 일을 할 방법이 없다.

**왜 그냥 /initialpose 를 발행하지 않는가.** 발행하는 순간 되돌릴 수 없다.
잘못 찍으면 로봇이 엉뚱한 곳에 있다고 믿고 주행을 시작한다. 그래서 확인과 확정을
나눴다. 확인(/vica/pose_check)은 AMCL 을 건드리지 않고 점수만 계산하고,
확정(/vica/pose_commit)에서만 반영한다.

**왜 앱이 아니라 노드가 /scan 을 받는가.** /scan 은 10 Hz x 721 점이다. rosbridge
로 앱까지 끌고 오면 대역폭도 낭비지만, 더 큰 문제는 앱에 지도 PNG 그림만 있고
원본 격자값이 없다는 것이다. 그림에서 회색 픽셀을 세는 것은 정확한 계산이 아니다.
앱은 숫자 셋(x, y, yaw)을 보내고 % 하나를 받는다. 오가는 데이터가 200 B 남짓이다.
지도 미리보기에서 JSON 703 KB 대신 PNG 4.5 KB 를 고른 것과 같은 판단이다.

채점 방식과 근거는 pose_score.py 에 적었다.
"""

import math
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
import tf2_ros
from vica_interfaces.srv import PoseCheck, PoseCommit

from .pose_score import (
    build_likelihood_field,
    beam_hits,
    filter_beams,
    map_fingerprint,
    MapGrid,
    MIN_BEAMS,
    MIN_MARGIN,
    MIN_SCORE,
    score_pose,
    search_pose,
)

# 앱이 그대로 띄우는 문구다. 숫자가 아니라 **다음에 할 행동**으로 쓴다.
# 관리자는 % 의 의미를 모른다.
MESSAGES = {
    '': '이 위치로 확정할 수 있습니다.',
    'no_map': '지도가 없습니다. 주행(Nav2)을 먼저 시작하세요.',
    'no_scan': '라이다 값이 안 들어옵니다. 라이다가 켜져 있는지 확인하세요.',
    'no_tf': '로봇과 라이다의 위치 관계를 못 읽었습니다. 잠시 뒤 다시 시도하세요.',
    'few_beams': '라이다가 보는 것이 너무 적습니다. 벽이 보이는 곳으로 옮기세요.',
    # 앱 화면에 그대로 뜨는 문장이다. 짧고 지시가 분명한 말로(2026-09-15 사용자 수정).
    'low_score': '다른 위치입니다. 다시 선택해 주세요.',
    # 대칭 복도는 움직여도 대칭이다. 대칭을 깨는 것은 거리가 아니라 비대칭한 물건이다.
    'ambiguous': '앞뒤가 비슷해 구분이 안 됩니다. 문이나 교차로가 보이는 곳에서 다시 잡으세요.',
}
YAW_EDGE_NOTE = ' 고른 방향의 끝자락입니다. 옆 방향으로도 확인해 보세요.'
# 대칭 복도에서 방향 힌트를 주면 뒤집힌 자세도 비슷하게 맞는다. 확정은 사람이
# 하되(설계 계약), 그 사실은 알려야 한다 — 2026-08-25 실기에서 반대 방향이
# 조용히 통과한 것이 이 문구의 이유다.
FLIP_NOTE = ' 반대 방향도 비슷하게 맞는 자리입니다. 로봇이 보는 쪽이 맞는지 다시 확인하세요.'


class PoseBootstrapNode(Node):
    """Score initial-pose candidates and, on request, hand one to AMCL."""

    def __init__(self) -> None:
        """Wire the map/scan inputs, TF, and the two services."""
        super().__init__('pose_bootstrap_node')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('min_score', MIN_SCORE)
        self.declare_parameter('min_beams', MIN_BEAMS)
        self.declare_parameter('min_margin', MIN_MARGIN)
        # /initialpose 에 실어 보낼 신뢰도. AMCL 은 이 값으로 입자를 뿌리고,
        # 로봇이 움직이면 라이다와 맞는 입자만 살려 진짜 자리를 찾아간다.
        #
        # **좁게 잡으면 AMCL 이 고칠 여지를 뺏는다** (2026-08-31 수정). 종전
        # 0.1 m 는 RViz 기본값(0.5 m)의 5분의 1 이었다. 그 근거는 "우리는 채점을
        # 하니 정확하다" 였는데 실기가 그 전제를 반증했다 - 8/25 에 복도 방향으로
        # 1.5~2.9 m 를 틀리고도 73~82 점으로 통과했다. 양옆 벽은 앞뒤에 대해
        # 아무 말도 하지 않아서 채점으로는 잡을 수 없는 축이다.
        #
        # 0.1 m 로 신고하면 입자가 그 안에만 뿌려져, 진짜 자리가 밖에 있으면
        # **입자가 하나도 닿지 않아 영영 못 찾는다.** 주행 중 라이다 보정에
        # 기대려 해도 보정할 후보 자체가 없다. recovery_alpha_fast/slow 가 0.0
        # 이라 전역 재초기화도 없다.
        #
        # 그래서 RViz 와 같은 0.25 m 로 넓힌다. 3단계 탐색이 격자 오차를 mm 로
        # 줄인 뒤라도(pose_score 3단계 주석) 이 값은 "채점이 못 보는 축까지
        # 포함한 불확실성"이라 따로 넓게 잡는다. 각도도 같은 이유로 10도다.
        self.declare_parameter('position_sigma_m', 0.25)
        self.declare_parameter('yaw_sigma_deg', 10.0)
        # update_min_d 가 0.10 이라 로봇이 10 cm 움직이기 전에는 AMCL 이 갱신하지
        # 않는다. 서 있는 채로 확정하면 아무 일도 안 일어난 것처럼 보인다.
        self.declare_parameter('nomotion_delay_sec', 0.5)
        self.declare_parameter('settle_sec', 2.0)
        # 세션 게이트(2026-09-01). scan 상시 수신 + TF 청취기가 이 노드 CPU의
        # 사실상 전부(코어의 ~16%)였는데, 정작 쓰이는 건 초기위치를 잡는 몇
        # 분뿐이다. 그래서 서비스가 불릴 때만 귀를 열고, 마지막 요청 후 이
        # 시간이 지나면 닫는다. 닫혀 있어도 서비스가 오면 스스로 열고 첫
        # 스캔을 잠깐 기다리므로(MultiThreadedExecutor 라 구독은 계속 돈다)
        # 앱 쪽 변경은 필요 없다.
        self.declare_parameter('session_idle_timeout_sec', 300.0)

        self.base_frame = str(self.get_parameter('base_frame').value)
        self.min_score = float(self.get_parameter('min_score').value)
        self.min_beams = int(self.get_parameter('min_beams').value)
        self.min_margin = float(self.get_parameter('min_margin').value)
        self.position_sigma = float(self.get_parameter('position_sigma_m').value)
        self.yaw_sigma = math.radians(float(self.get_parameter('yaw_sigma_deg').value))
        self.nomotion_delay_sec = float(self.get_parameter('nomotion_delay_sec').value)
        self.settle_sec = float(self.get_parameter('settle_sec').value)

        self._lock = threading.Lock()
        self._grid = None
        self._field = None
        self._map_key = None
        self._scan = None
        self._amcl_pose = None

        # scan·TF 는 세션 게이트가 열고 닫는다(_arm/_disarm). 여기서는 자리만.
        self.tf_buffer = None
        self.tf_listener = None
        self._scan_sub = None
        self._last_session_at = None

        map_topic = str(self.get_parameter('map_topic').value)
        # QoS 함정. map_server 는 TRANSIENT_LOCAL 로 지도를 한 번만 걸어 두고,
        # cartographer 의 occupancy_grid_node 는 VOLATILE 로 계속 흘린다.
        # 한쪽만 구독하면 다른 쪽에서는 **에러 없이 조용히** 한 건도 못 받는다.
        # 이 프로젝트에 같은 사고가 두 번 있었다(map_preview_node 주석 참고).
        # 그래서 양쪽을 다 건다. 지도는 자주 바뀌지 않아 비용이 없다.
        for durability in (DurabilityPolicy.TRANSIENT_LOCAL, DurabilityPolicy.VOLATILE):
            self.create_subscription(
                OccupancyGrid, map_topic, self._on_map,
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=durability,
                    history=HistoryPolicy.KEEP_LAST,
                ),
            )

        # 라이다 드라이버는 BEST_EFFORT 다. RELIABLE 로 구독하면 매칭이 안 된다.
        # 구독 자체는 _arm 이 세션 시작 때 만든다 — QoS 만 여기 적어 둔다.
        self._scan_topic = str(self.get_parameter('scan_topic').value)
        self._scan_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        # /amcl_pose 도 세션 때만 연다(_arm/_disarm). 예전에는 항상 열려 있었는데,
        # 콜백은 값 저장뿐이라도 주행 내내 깨우는 비용이 실행기 스레드 수만큼 붙었다.
        self._amcl_sub = None

        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10,
        )

        # 확인은 0.1초 안에 끝나지만 확정은 2.5초 넘게 기다린다. 그동안 지도·스캔
        # 구독이 멈추면 안 되므로 서비스만 따로 묶고 MultiThreadedExecutor 로 돈다.
        service_group = MutuallyExclusiveCallbackGroup()
        self.create_service(
            PoseCheck, '/vica/pose_check', self._on_check, callback_group=service_group,
        )
        self.create_service(
            PoseCommit, '/vica/pose_commit', self._on_commit, callback_group=service_group,
        )
        self.nomotion_client = self.create_client(
            Empty, '/request_nomotion_update', callback_group=ReentrantCallbackGroup(),
        )

        # 세션이 끝난 뒤 귀를 닫는 청소 타이머. 30초마다 들여다보기만 한다.
        self.create_timer(30.0, self._maybe_disarm)

        self.get_logger().info(
            'pose_bootstrap_node 준비(대기 모드 — 첫 요청 때 scan·TF 를 연다). '
            '합격선 점수 %.0f · 빔 %d · 격차 %.0f'
            % (self.min_score, self.min_beams, self.min_margin)
        )

    # --- 세션 게이트 -------------------------------------------------------

    def _ensure_ready(self) -> None:
        """서비스 진입점. 귀가 닫혀 있으면 열고, 첫 스캔을 잠깐 기다린다.

        서비스는 전용 callback group + MultiThreadedExecutor 라 여기서 기다려도
        구독 콜백은 다른 스레드에서 계속 돈다. 1.5초 안에 스캔이 안 오면 그냥
        진행한다 — _inputs 가 no_scan 사유로 우아하게 거절한다.
        """
        self._last_session_at = time.monotonic()
        if self._scan_sub is None:
            self._arm()
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                with self._lock:
                    if self._scan is not None:
                        break
                time.sleep(0.05)

    def _arm(self) -> None:
        """scan 구독과 TF 청취기를 연다. TF 의 라이다 오프셋은 /tf_static
        (보관 방송)이라 청취기를 연 직후에도 바로 조회된다."""
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._scan_sub = self.create_subscription(
            LaserScan, self._scan_topic, self._on_scan, self._scan_qos,
        )
        self._amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl_pose, 10,
        )
        self.get_logger().info('세션 시작 — scan·TF·amcl_pose 수신을 연다.')

    def _maybe_disarm(self) -> None:
        if self._scan_sub is None or self._last_session_at is None:
            return
        idle = time.monotonic() - self._last_session_at
        if idle < float(self.get_parameter('session_idle_timeout_sec').value):
            return
        self.destroy_subscription(self._scan_sub)
        self._scan_sub = None
        if self._amcl_sub is not None:
            self.destroy_subscription(self._amcl_sub)
            self._amcl_sub = None
        try:
            self.tf_listener.unregister()
        except AttributeError:
            pass  # tf2_ros 버전에 unregister 가 없으면 참조 해제로 충분하다
        self.tf_listener = None
        self.tf_buffer = None
        with self._lock:
            # 닫힌 사이 로봇이 움직였을 수 있다. 옛 스캔·옛 위치로 채점하면 안 된다.
            self._scan = None
            self._amcl_pose = None
        self.get_logger().info(
            '세션 종료(%.0f초 무사용) — scan·TF 수신을 닫는다.' % idle
        )

    # --- 입력 --------------------------------------------------------------

    def _on_map(self, msg: OccupancyGrid) -> None:
        info = msg.info
        cells = np.asarray(msg.data, dtype=np.int8)
        # 크기·원점이 같아도 칸 내용이 바뀌면 다른 지도다(앱 지도 수정이 load_map 으로 다시 읽힌다).
        key = map_fingerprint(info.width, info.height, info.resolution,
                              info.origin.position.x, info.origin.position.y, cells)
        with self._lock:
            if key == self._map_key and self._field is not None:
                return
        data = cells.reshape(info.height, info.width)
        grid = MapGrid(data, info.resolution, info.origin.position.x, info.origin.position.y)
        # 거리표는 여기서 한 번만 만든다. 이후 채점은 배열 인덱싱이라 사실상 공짜다.
        field = build_likelihood_field(grid)
        with self._lock:
            self._grid, self._field, self._map_key = grid, field, key
        self.get_logger().info('지도 %dx%d 를 받아 거리표를 만들었다.' % (info.width, info.height))

    def _on_scan(self, msg: LaserScan) -> None:
        with self._lock:
            self._scan = msg

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        with self._lock:
            self._amcl_pose = msg

    # --- 센서 위치 ---------------------------------------------------------

    def _sensor_offset(self, frame_id: str):
        """base_footprint 에서 본 라이다 위치. 빼먹으면 그만큼 밀린다.

        값은 TF 에서 읽으므로 URDF 를 따라간다. 2026-09-15 원점 이동 뒤로는
        18.5 cm 가 아니라 3.1 cm 다(구동륜 축 기준).
        """
        if self.tf_buffer is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(
                self.base_frame, frame_id, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.5),
            )
        except tf2_ros.TransformException as exc:
            self.get_logger().warning('TF %s -> %s 실패: %s' % (self.base_frame, frame_id, exc))
            return None
        t = tf.transform.translation
        return (t.x, t.y, _yaw_of(tf.transform.rotation))

    def _inputs(self):
        """Return (grid, field, beams, sensor) or (reason, None)."""
        with self._lock:
            grid, field, scan = self._grid, self._field, self._scan
        if grid is None or field is None:
            return None, 'no_map'
        if scan is None:
            return None, 'no_scan'
        sensor = self._sensor_offset(scan.header.frame_id)
        if sensor is None:
            return None, 'no_tf'
        beams = filter_beams(scan.ranges, scan.angle_min, scan.angle_increment)
        return (grid, field, beams, sensor), ''

    # --- 확인 --------------------------------------------------------------

    def _on_check(self, request, response):
        self._ensure_ready()
        bundle, reason = self._inputs()
        if bundle is None:
            response.ok = False
            response.reason = reason
            response.message = MESSAGES[reason]
            return response

        grid, field, beams, sensor = bundle
        hint = float(request.yaw_hint) if request.has_yaw_hint else None
        started = time.monotonic()
        got = search_pose(
            field, grid, beams, float(request.x), float(request.y),
            yaw_hint=hint, sensor=sensor,
            min_score=self.min_score, min_beams=self.min_beams, min_margin=self.min_margin,
        )
        elapsed = time.monotonic() - started

        response.ok = got.ok
        response.reason = got.reason
        response.message = MESSAGES.get(got.reason, got.reason)
        if got.at_yaw_edge:
            response.message += YAW_EDGE_NOTE
        if got.ok and got.margin < self.min_margin:
            response.message += FLIP_NOTE
        response.score = got.score
        response.x, response.y, response.yaw = got.x, got.y, got.yaw
        response.used_beams = int(got.used_beams)
        response.total_beams = int(got.total_beams)
        response.runner_up_score = got.runner_up_score
        response.margin = got.margin
        response.moved_m = got.moved_m
        response.moved_deg = got.moved_deg
        # 찾아낸 자세에서 본 라이다 점. 앱이 지도에 겹쳐 그린다 - RViz 가
        # 초기 위치를 잡은 뒤 보여주는 그 그림이다. 채점하면서 이미 만든
        # 좌표라 추가 계산이 없다.
        hit_x, hit_y = beam_hits(beams, got.x, got.y, got.yaw, sensor=sensor)
        response.hit_x = [float(v) for v in hit_x]
        response.hit_y = [float(v) for v in hit_y]

        self.get_logger().info(
            '확인 (%.2f, %.2f) -> (%.2f, %.2f, %.1f도) 점수 %.1f 격차 %.1f 빔 %d/%d %s (%.0f ms)'
            % (request.x, request.y, got.x, got.y, math.degrees(got.yaw), got.score,
               got.margin, got.used_beams, got.total_beams,
               'OK' if got.ok else got.reason, elapsed * 1000.0)
        )
        return response

    # --- 확정 --------------------------------------------------------------

    def _on_commit(self, request, response):
        self._ensure_ready()
        bundle, reason = self._inputs()
        if bundle is None:
            response.accepted = False
            response.message = MESSAGES[reason]
            return response
        grid, field, beams, sensor = bundle

        # AMCL 이 안 듣고 있으면 발행해 봐야 허공이다. 2026-08-25 실기에서 Nav2 를
        # 내린 채 확정했더니 "반영했습니다"라고 답해 관리자를 헷갈리게 했다.
        # 지도·스캔은 캐시로 살아 있어서 위의 검사(_inputs)로는 못 잡는다.
        # 구독자 '수'로는 안 된다 — 도킹 노드(vica-mission)도 /initialpose 를 늘 듣는다(2026-11-24).
        # 그래서 구독자 중에 AMCL 노드가 있는지 본다.
        if not self._amcl_listening():
            response.accepted = False
            response.message = '주행(Nav2)이 꺼져 있어 반영할 수 없습니다. Nav2 를 켠 뒤 다시 확정하세요.'
            self.get_logger().warning('확정 거부: /initialpose 구독자가 없다 (Nav2 꺼짐).')
            return response

        # 재검은 확정 **이후에 새로 온** AMCL 자세로만 한다. 캐시를 안 비우면
        # 죽은 회차의 마지막 자세와 비교하게 된다 — 2026-08-25 실기에서 실패한
        # 주행이 믿던 자리를 기준으로 "308 cm 차이"라는 유령 오보를 냈다.
        with self._lock:
            self._amcl_pose = None

        self.initial_pose_pub.publish(
            self._initial_pose_msg(float(request.x), float(request.y), float(request.yaw))
        )
        self.get_logger().info(
            '/initialpose 발행 (%.2f, %.2f, %.1f도)'
            % (request.x, request.y, math.degrees(request.yaw))
        )

        time.sleep(self.nomotion_delay_sec)
        if self.nomotion_client.service_is_ready():
            self.nomotion_client.call_async(Empty.Request())
        else:
            self.get_logger().warning(
                '/request_nomotion_update 가 없다. 로봇이 10 cm 움직여야 AMCL 이 갱신된다.'
            )

        time.sleep(self.settle_sec)
        with self._lock:
            amcl = self._amcl_pose
        if amcl is None:
            response.accepted = True
            response.message = '반영했습니다. AMCL 자세를 아직 못 읽어 검증은 못 했습니다.'
            return response

        got_x = amcl.pose.pose.position.x
        got_y = amcl.pose.pose.position.y
        got_yaw = _yaw_of(amcl.pose.pose.orientation)
        verify = score_pose(field, grid, beams, got_x, got_y, got_yaw, sensor=sensor)

        response.accepted = True
        response.verify_score = verify
        response.amcl_x, response.amcl_y, response.amcl_yaw = got_x, got_y, got_yaw
        # 반영 뒤 AMCL 이 믿는 자세에서 본 라이다 점. 확정 전 그림과 겹쳐 보면
        # AMCL 이 어디로 옮겼는지가 눈에 보인다.
        hit_x, hit_y = beam_hits(beams, got_x, got_y, got_yaw, sensor=sensor)
        response.hit_x = [float(v) for v in hit_x]
        response.hit_y = [float(v) for v in hit_y]
        drift = math.hypot(got_x - request.x, got_y - request.y)
        # '차이'는 짚어 준 자세와 AMCL 사이다. 실제 물리 위치와의 차이가 아니다 —
        # 2026-08-25 실기에서 3 m 틀린 자리를 확정해도 "2 cm"가 나와 관리자가
        # "실제와 맞다"로 읽었다. 복도 앞뒤 밀림은 이 검사로 잡을 수 없다.
        response.message = (
            '반영했습니다. AMCL 재검 %.0f%%, 짚어 준 자세 대비 %.0f cm '
            '(짚은 자리가 틀렸으면 그대로 틀립니다).'
            % (verify, drift * 100.0)
        )
        self.get_logger().info(response.message)
        return response

    def _amcl_listening(self) -> bool:
        """/initialpose 구독자 중에 AMCL 노드가 있는가(Nav2 가 떠 있는가)."""
        return any(
            info.node_name == 'amcl'
            for info in self.get_subscriptions_info_by_topic('/initialpose')
        )

    def _initial_pose_msg(self, x: float, y: float, yaw: float) -> PoseWithCovarianceStamped:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        covariance = [0.0] * 36
        covariance[0] = self.position_sigma ** 2      # x
        covariance[7] = self.position_sigma ** 2      # y
        covariance[35] = self.yaw_sigma ** 2          # yaw
        msg.pose.covariance = covariance
        return msg


def _yaw_of(quaternion) -> float:
    """Yaw from a quaternion. 2D 라 z·w 만 있으면 된다."""
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2),
    )


def main(args=None) -> None:
    """Spin the node on a multi-threaded executor."""
    rclpy.init(args=args)
    node = PoseBootstrapNode()
    # **인자를 비우면 rclpy 가 CPU 코어 수만큼 스레드를 만든다.** 젯슨 8코어에서
    # 실측 28 스레드였고, 세션이 하나도 안 열린 대기 상태에서 **코어 하나의 12.6 %**
    # 를 썼다(2026-09-21 run30 에서 CPU 상위 소비의 15 %). 일이 없어도 각 스레드가
    # 대기집합을 들여다보는 비용이다.
    # 여럿이 필요한 이유는 하나뿐이다 — 확정이 2.5초 넘게 걸리는 동안 지도·스캔
    # 구독이 멈추면 안 된다(서비스는 MutuallyExclusiveCallbackGroup 으로 따로 묶여 있다).
    # 그 목적에는 2개면 충분하다.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

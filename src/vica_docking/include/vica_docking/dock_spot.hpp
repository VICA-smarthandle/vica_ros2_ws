// 도크 위치(지도별 dock.yaml)와 도크 기준 ↔ 지도 좌표 변환.
//
// 저장 자리: <목적지 폴더>/dock.yaml — 미션의 home.yaml 과 같은 폴더, 지도당 1개(11-18 사용자: 홈과 따로).
// 도크 좌표계: 원점 = V자 꼭짓점, fwd_yaw = 로봇이 도크를 정면으로 볼 때의 방향(지도 기준).
// 로봇의 도크 기준 위치(축거리 x, 좌우 y, 방향 th — pose_in_dock 과 같은 정의)를 지도 위치로 바꾼다.
#pragma once

#include <optional>
#include <string>

#include "vica_docking/v_detector.hpp"

namespace vica_docking
{

struct Pose2
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct DockSpot
{
  std::string map_id;
  double apex_x{0.0};
  double apex_y{0.0};
  double fwd_yaw{0.0};
  double stage_cm{100.0};
  double target_cm{14.0};
  std::string saved_at;
  std::string source{"v_detect"};   // v_detect(라이다로 인식해 저장) · map_pick(앱 지도에서 지정, 11-19)
  bool visited_ok{false};
  // 처음 도킹에 성공했을 때(또는 준비 위치에서 V자를 봤을 때) 라이다로 잰 값으로 한 번 고친 기록(11-19 사용자)
  bool refined{false};
  std::string refined_from;         // 고치기 전 source
  double refined_cm{0.0};           // 꼭짓점이 옮겨진 거리
  double refined_deg{0.0};          // 방향이 바뀐 각(절댓값)
};

// 도크 기준 위치 → 지도 위치
Pose2 spot_to_map(const DockSpot & s, const DockPose & p);
// 지도의 로봇 위치 + 그 자리에서 본 V자 → 도크 위치
DockSpot spot_from_detection(const Pose2 & robot_in_map, const VDetection & det);
// 지도의 로봇 위치 + 그 자리의 도크 기준 위치(pose_in_dock) → 도크 위치(꼭짓점·방향만 채운다). spot_to_map 의 역.
DockSpot spot_from_pose(const Pose2 & robot_in_map, const DockPose & p);
// 준비 위치(범퍼→꼭짓점 stage_cm, 축 위, 도크를 봄)와 도킹 위치
Pose2 staging_pose(const DockSpot & s, double bumper_x);
Pose2 docked_pose(const DockSpot & s, double bumper_x);

// dock.yaml 읽기·쓰기(평평한 key: value). 실패하면 nullopt / false.
std::optional<DockSpot> read_dock_spot(const std::string & path);
bool write_dock_spot(const std::string & path, const DockSpot & s, std::string * err = nullptr);

double wrap_angle(double a);

// 라이다로 본 V자로 정한 로봇 자리. 켤 때 확인과 초기 위치를 받은 뒤 다시 확인(11-24)이 같이 쓴다.
enum class DockPlace { kDocked, kNear, kAway };
// p = pose_in_dock. 도크 안 = 범퍼→꼭짓점이 target_cm + 5 cm 이하, 좌우 5 cm·방향 5° 안.
// 도크 근처 = 범퍼→꼭짓점이 until_cm(해제 후진 거리) 안 — 그 밖이면 제자리 회전해도 손잡이가 안 닿는다.
DockPlace dock_place(const DockPose & p, double bumper_x, double target_cm, double until_cm);

// 초기 위치를 받은 뒤 도크 상태를 다시 정한다(11-24). nullopt = 판단하지 않고 그대로 둔다.
//   안정되게 봄(5번 연속 같은 자리) → 그 자리대로.
//   스캔이 min_scans 장 안 옴(라이다 꺼짐 등) → 그대로.
//   흔들려 봄: 가장 가까운 범퍼→꼭짓점이 도크 안 거리 → 근처(도크 안이었으면 도크 안 그대로) / 85 cm 안 → 근처.
//     도크 안 거리에서 흔들렸는데 '도크 밖'·'나오다 멈춤(회전)'을 그대로 두면 도크 안에서 회전이 나간다(11-24 재검토).
//   못 봄(또는 85 cm 밖에서만 흔들림) → 도크 안·나오다 멈춤은 아니다. 근처는 V자만으로 내리지 않는다 — 사람이 가리거나
//     도크를 등지고 놓였을 수 있고, 내리면 도크 앞에서 Nav2 가 제자리 회전한다(11-19 원칙). 사람이 잡은 초기 위치가
//     꼭짓점에서 far_m 넘게 떨어졌을 때만 내린다 — 미션의 멀어짐 판정(DOCK_FAR_M 2.0 m)과 같게. 근처는 몸 중심
//     ≈1.0 m 안이고, 사람이 짚은 위치와 dock.yaml 이 각각 0.5 m 쯤 틀릴 수 있다(11-19 48.8 cm).
// 나오다 멈춤(pending)은 늘 지운다 — 도크 안이면 새로 나오기, 근처면 [도킹 시작][도크에서 나오기]로 충분하다.
struct DockFlags
{
  bool docked{false};
  bool near{false};
  bool pending{false};
};
struct RecheckSeen
{
  std::optional<DockPlace> stable;        // 5번 연속 같은 자리로 본 V자
  std::optional<double> nearest_apex_m;   // 한 번이라도 본 V자 중 가장 가까운 범퍼→꼭짓점(흔들려도)
  int scans{0};
};
std::optional<DockFlags> recheck_flags(
  const RecheckSeen & seen, const DockFlags & prev, std::optional<double> user_dist_m, double target_cm,
  double until_cm, int min_scans = 10, double far_m = 2.0);

}  // namespace vica_docking

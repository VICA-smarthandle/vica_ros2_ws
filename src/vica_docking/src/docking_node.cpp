// vica_docking_node — 라이다 V자 인식으로 전진 도킹·해제, 도크 위치 저장, 도크에서 켜질 때 AMCL 초기 위치.
//
// 평소에는 /initialpose 하나만 받는다(11-24: 사람이 초기 위치를 잡으면 도크 상태를 라이다로 다시 본다).
// 일을 시킬 때만 필요한 토픽을 구독하고, 끝나면 모두 해제한다.
//   도킹      /scan · /estop_state · /cmd_vel_req(다른 발행자 감시)
//   해제      위 + /imu/base_link · 뒤·옆뒤 초음파 4개(/ultrasonic/dock_*)
//   위치 저장 /scan · /amcl_pose
//   다시 확인 /scan(최대 recheck_s 초, 움직이지 않음)
// 주행 명령은 /cmd_vel_req 로만 낸다(Safety 를 거친다). 앱은 미션을 거쳐 start·undock·cancel 을 부른다.
//
// 서비스(std_srvs/Trigger, 응답 message 는 JSON 또는 사유)
//   /vica/dock/start     도킹(준비 위치 근처에서). 가까이서 V자를 놓치면 준비 위치로 물러나 한 번 더
//   /vica/dock/undock    범퍼→꼭짓점 85 cm 후진 → 제자리 180°
//   /vica/dock/cancel    멈춤(그 자리에 정지, 자동으로 다시 하지 않음)
//   /vica/dock/register  지금 자리에서 V자를 찾아 도크 위치 저장(준비 위치는 도크 앞 1 m 로 맞춤)
//   /vica/dock/get       저장된 도크 위치(JSON)
//   /vica/dock/delete    도크 위치 지우기
// 상태  /vica/dock/state   std_msgs/String JSON, transient_local(바뀔 때만 발행)
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "vica_interfaces/srv/save_home.hpp"

#include "vica_docking/approach.hpp"
#include "vica_docking/dock_spot.hpp"
#include "vica_docking/scan_zones.hpp"
#include "vica_docking/undock.hpp"
#include "vica_docking/v_detector.hpp"

namespace vd = vica_docking;
using namespace std::chrono_literals;

namespace
{

double mono_now()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string fmt(const char * f, double v)
{
  char b[64];
  std::snprintf(b, sizeof(b), f, v);
  return b;
}

std::string jstr(const std::string & s)
{
  std::string o = "\"";
  for (char c : s) {
    if (c == '"' || c == '\\') {
      o += '\\';
    }
    o += c;
  }
  return o + "\"";
}

std::string now_text()
{
  std::time_t t = std::time(nullptr);
  char b[32];
  std::strftime(b, sizeof(b), "%Y-%m-%dT%H:%M:%S", std::localtime(&t));
  return b;
}

double quat_yaw(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

}  // namespace

class DockingNode : public rclcpp::Node
{
public:
  DockingNode()
  : rclcpp::Node("vica_docking")
  {
    std::string dest = declare_parameter<std::string>("destinations_path", "");
    if (dest.empty()) {
      dest = std::string(std::getenv("HOME") ? std::getenv("HOME") : "") +
        "/vica_data/destinations/default/destinations.yaml";
    } else if (dest[0] == '~') {
      dest = std::string(std::getenv("HOME") ? std::getenv("HOME") : "") + dest.substr(1);
    }
    const std::filesystem::path dp(dest);
    dock_yaml_ = (dp.parent_path() / "dock.yaml").string();
    map_id_ = declare_parameter<std::string>("map_id", "");
    if (map_id_.empty()) {
      map_id_ = dp.parent_path().filename().string();
    }
    auto_initial_pose_ = declare_parameter<bool>("auto_initial_pose", true);
    boot_check_s_ = declare_parameter<double>("boot_check_s", 20.0);
    recheck_s_ = declare_parameter<double>("recheck_s", 2.0);
    trace_dir_ = declare_parameter<std::string>("trace_dir", "");

    ap_.target_cm = declare_parameter<double>("approach.target_cm", ap_.target_cm);
    ap_.stage_cm = declare_parameter<double>("approach.stage_cm", ap_.stage_cm);
    ap_.lead = declare_parameter<double>("approach.lead", ap_.lead);
    ap_.vmax = declare_parameter<double>("approach.vmax", ap_.vmax);
    ap_.vfinal = declare_parameter<double>("approach.vfinal", ap_.vfinal);
    ap_.max_time = declare_parameter<double>("approach.max_time", ap_.max_time);
    ap_.lost_timeout_s = declare_parameter<double>("approach.lost_timeout_s", ap_.lost_timeout_s);
    up_.until_cm = declare_parameter<double>("undock.until_cm", up_.until_cm);
    up_.clear_pre = declare_parameter<double>("undock.clear_pre", up_.clear_pre);
    up_.turn_done_deg = declare_parameter<double>("undock.turn_done_deg", up_.turn_done_deg);
    up_.lead_back = declare_parameter<double>("undock.lead_back", up_.lead_back);
    up_.lead_turn_deg = declare_parameter<double>("undock.lead_turn_deg", up_.lead_turn_deg);
    up_.turn_dir = static_cast<int>(declare_parameter<int>("undock.turn_dir", up_.turn_dir));
    up_.wait_timeout = declare_parameter<double>("undock.wait_timeout", up_.wait_timeout);

    srv_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    main_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_req", 10);
    state_pub_ = create_publisher<std_msgs::msg::String>(
      "/vica/dock/state", rclcpp::QoS(1).transient_local().reliable());
    init_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);

    using Trig = std_srvs::srv::Trigger;
    auto mk = [this](const char * name, auto fn) {
        services_.push_back(create_service<Trig>(
          name, [this, fn](const std::shared_ptr<Trig::Request>, std::shared_ptr<Trig::Response> res) {
            (this->*fn)(*res);
          }, rmw_qos_profile_services_default, srv_group_));
      };
    set_srv_ = create_service<vica_interfaces::srv::SaveHome>(
      "/vica/dock/set",
      [this](
        const std::shared_ptr<vica_interfaces::srv::SaveHome::Request> req,
        std::shared_ptr<vica_interfaces::srv::SaveHome::Response> res) {srv_set(*req, *res);},
      rmw_qos_profile_services_default, srv_group_);
    mk("/vica/dock/start", &DockingNode::srv_start);
    mk("/vica/dock/undock", &DockingNode::srv_undock);
    mk("/vica/dock/cancel", &DockingNode::srv_cancel);
    mk("/vica/dock/register", &DockingNode::srv_register);
    mk("/vica/dock/get", &DockingNode::srv_get);
    mk("/vica/dock/delete", &DockingNode::srv_delete);

    {
      // 사람이 초기 위치를 잡으면 도크 상태를 다시 본다(11-24). 이 노드가 낸 것(도킹 뒤 AMCL 맞춤)은 뺀다.
      auto opt = rclcpp::SubscriptionOptions();
      opt.callback_group = main_group_;
      opt.ignore_local_publications = true;
      init_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10,
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {on_initial_pose(m);}, opt);
    }
    RCLCPP_INFO(
      get_logger(), "도크 위치 파일 %s (지도 %s) · 평소 구독 1개(/initialpose)", dock_yaml_.c_str(),
      map_id_.c_str());
    {
      std::lock_guard<std::mutex> lk(m_);
      publish_state_locked();
      if (auto_initial_pose_) {
        start_job_locked(Job::kBoot);
      }
    }
  }

private:
  // kRecheck: 사람이 초기 위치를 잡은 뒤 도크 상태를 라이다로 다시 본다(11-24). kBoot 처럼 움직이지 않고,
  // 다른 요청이 오면 접힌다.
  enum class Job { kNone, kBoot, kRecheck, kRegister, kApproach, kSeek, kRetreat, kUndock };

  static const char * job_name(Job j)
  {
    switch (j) {
      case Job::kNone: return "";
      case Job::kBoot: return "boot_check";
      case Job::kRecheck: return "recheck";
      case Job::kRegister: return "register";
      case Job::kApproach: return "approach";
      case Job::kSeek: return "seek";
      case Job::kRetreat: return "retreat";
      case Job::kUndock: return "undock";
    }
    return "";
  }

  bool motion_job(Job j) const
  {
    return j == Job::kApproach || j == Job::kSeek || j == Job::kRetreat || j == Job::kUndock;
  }
  // 지금 일을 접고 새 요청을 받아도 되는가(켤 때 확인·다시 확인은 보기만 한다)
  bool yields(Job j) const {return j == Job::kNone || j == Job::kBoot || j == Job::kRecheck;}

  // ── 일 시작·끝 ─────────────────────────────────────────────────────────
  void start_job_locked(Job j)
  {
    job_ = j;
    job_t0_ = mono_now();
    holding_ = false;   // 앞 일의 '막혀 기다림' 표시를 넘기지 않는다
    find_streak_ = 0;
    find_scans_ = 0;
    find_nearest_ = std::numeric_limits<double>::infinity();
    find_det_.reset();
    finder_ = std::make_unique<vd::VDetector>();
    auto opt = rclcpp::SubscriptionOptions();
    opt.callback_group = main_group_;
    if (!scan_sub_) {
      scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(m);}, opt);
    }
    if (motion_job(j)) {
      if (!estop_sub_) {
        estop_sub_ = create_subscription<std_msgs::msg::Bool>(
          "/estop_state", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {on_estop(m);}, opt);
      }
      if (!cmd_watch_sub_) {
        auto o2 = opt;
        o2.ignore_local_publications = true;   // 내 명령은 빼고 다른 발행자만
        cmd_watch_sub_ = create_subscription<geometry_msgs::msg::Twist>(
          "/cmd_vel_req", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {on_foreign_cmd(m);},
          o2);
      }
    }
    if (j == Job::kRetreat || j == Job::kUndock || j == Job::kSeek) {
      if (!imu_sub_) {
        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          "/imu/base_link", rclcpp::SensorDataQoS(),
          [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {on_imu(m);}, opt);
      }
      static const char * kUs[4] = {
        "/ultrasonic/dock_rear_right", "/ultrasonic/dock_rear_left",
        "/ultrasonic/dock_right_rear_wheel", "/ultrasonic/dock_left_rear_wheel"};
      if (us_subs_.empty()) {
        for (int i = 0; i < 4; ++i) {
          us_subs_.push_back(create_subscription<sensor_msgs::msg::Range>(
            kUs[i], rclcpp::SensorDataQoS(),
            [this, i](sensor_msgs::msg::Range::ConstSharedPtr m) {on_us(i, m);}, opt));
        }
      }
    }
    if (j == Job::kRegister) {
      ensure_amcl_sub_locked();
    }
    tail_ticks_ = 0;
    if (!job_timer_) {
      job_timer_ = create_wall_timer(50ms, [this]() {on_job_timer();}, main_group_);
    }
    open_trace_locked();
    RCLCPP_INFO(get_logger(), "시작: %s", job_name(j));
    publish_state_locked();
  }

  // 일이 끝났다. 움직이던 일이면 0 을 0.5 s 더 내고 구독·타이머를 해제한다.
  void end_job_locked()
  {
    const bool moved = motion_job(job_);
    RCLCPP_INFO(get_logger(), "끝: %s · %s %s", job_name(job_), last_result_.c_str(), last_reason_.c_str());
    job_ = Job::kNone;
    job_end_t_ = mono_now();
    approach_.reset();
    undock_.reset();
    close_trace_locked();
    tail_ticks_ = moved ? 10 : 0;
    if (!moved) {
      release_subs_locked();
    }
    publish_state_locked();
  }

  void release_subs_locked()
  {
    scan_sub_.reset();
    estop_sub_.reset();
    cmd_watch_sub_.reset();
    imu_sub_.reset();
    us_subs_.clear();
    if (pose_init_ == PoseInit::kNone && job_ != Job::kRegister) {
      amcl_sub_.reset();
    }
    if (job_timer_) {
      job_timer_->cancel();
      job_timer_.reset();
    }
  }

  // ── 서비스 ──────────────────────────────────────────────────────────────
  void srv_start(std_srvs::srv::Trigger::Response & res)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!yields(job_)) {
      res.success = false;
      res.message = "busy";
      return;
    }
    if (docked_) {
      res.success = false;
      res.message = "already_docked";
      return;
    }
    if (job_ != Job::kNone) {
      job_ = Job::kNone;
    }
    stop_pose_init_locked("moved");   // 이제 움직인다 — 켜질 때 잡던 초기 위치를 더 보내지 않는다
    cancel_req_ = false;
    attempt_ = 1;
    seek_tried_ = false;
    begin_approach_locked();
    res.success = true;
    res.message = "accepted";
  }

  void srv_undock(std_srvs::srv::Trigger::Response & res)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (!yields(job_)) {
      res.success = false;
      res.message = "busy";
      return;
    }
    if (job_ != Job::kNone) {
      job_ = Job::kNone;
    }
    stop_pose_init_locked("moved");   // 이제 움직인다 — 켜질 때 잡던 초기 위치를 더 보내지 않는다
    cancel_req_ = false;
    undock_ = std::make_unique<vd::UndockController>(up_);
    // 나오다 멈춘 뒤 다시 누름(11-19 사용자): 후진이 끝났었으면 남은 회전만 한다. 남은 각은 tick 에서 정한다
    // (AMCL 값을 최대 1 s 기다려 대조). 후진이 덜 끝났으면 처음부터 — V자를 보고 85 cm 까지 마저 물러난 뒤 돈다.
    resume_turn_wait_ = undock_pending_ && pending_turn_only_;
    if (resume_turn_wait_) {
      amcl_.reset();
      amcl_sub_.reset();          // 다시 구독해야 마지막 AMCL 값(transient_local)이 새로 온다
      ensure_amcl_sub_locked();
    } else {
      undock_->start(mono_now());
    }
    last_action_ = "undock";
    last_result_.clear();
    last_reason_.clear();
    last_why_.clear();
    phase_.clear();
    err_x_ = err_y_ = err_th_ = 0.0;
    start_job_locked(Job::kUndock);
    res.success = true;
    res.message = resume_turn_wait_ ? "accepted_resume_turn" : "accepted";
  }

  void srv_cancel(std_srvs::srv::Trigger::Response & res)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (approach_) {
      approach_->abort(vd::Fail::kCanceled, "사용자가 멈춤");
    }
    if (undock_) {
      undock_->abort(vd::Fail::kCanceled, "사용자가 멈춤");
    }
    if (job_ == Job::kSeek && !seek_fail_) {
      seek_fail_ = vd::Fail::kCanceled;
      seek_why_ = "사용자가 멈춤";
    }
    res.success = motion_job(job_);
    res.message = res.success ? "canceling" : "idle";
    if (res.success) {
      cancel_req_ = true;   // 접근이 방금 끝나 abort 가 안 먹었어도 '물러나 다시'를 시작하지 않는다
    }
    // 일이 없을 때의 cancel = '나오다 멈춤'·'도크 근처' 표시를 접는다. 미션이 부른다: 나오다 멈춘 자리에서 원격 주행을
    // 보낼 때, 로봇이 도크에서 멀어졌을 때(로봇 위치로 판정). 도크 안(docked)은 건드리지 않는다.
    // 일이 끝난 지 1 s 안이면 접지 않는다 — 비상정지로 나오기가 멈춘 직후 미션의 '주행 취소' cancel 이 늦게 오면
    // '이어서 나오기'가 사라졌다(11-19 검토).
    if (!res.success && (undock_pending_ || (near_dock_ && !docked_)) && mono_now() - job_end_t_ > 1.0) {
      undock_pending_ = false;
      if (!docked_) {
        near_dock_ = false;
      }
      res.success = true;
      res.message = "pending_cleared";
      publish_state_locked();
    }
  }

  void srv_register(std_srvs::srv::Trigger::Response & res)
  {
    {
      std::lock_guard<std::mutex> lk(m_);
      if (!yields(job_)) {
        res.success = false;
        res.message = "busy";
        return;
      }
      register_reply_.clear();
      reg_seen_ = 0;
      reg_last_.reset();
      // 앞 일에서 받아 둔 AMCL 값(로봇을 옮기기 전 자리)으로 저장하지 않는다 — 다시 구독해 지금 값을 받는다
      amcl_.reset();
      amcl_sub_.reset();
      start_job_locked(Job::kRegister);
    }
    // 스캔 처리는 다른 콜백 그룹(main)에서 돈다. 여기서는 결과만 기다린다(최대 4 s).
    const double t_end = mono_now() + 4.0;
    while (mono_now() < t_end) {
      {
        std::lock_guard<std::mutex> lk(m_);
        if (!register_reply_.empty()) {
          res.success = register_ok_;
          res.message = register_reply_;
          return;
        }
      }
      std::this_thread::sleep_for(50ms);
    }
    std::lock_guard<std::mutex> lk(m_);
    if (job_ == Job::kRegister) {
      end_job_locked();
    }
    res.success = false;
    res.message = R"({"reason":"not_found"})";
  }

  // 도크 위치 한 건을 앱이 읽는 JSON 으로(get·set 응답 공용)
  std::string spot_json(const vd::DockSpot & s) const
  {
    const auto st = vd::staging_pose(s, geom_.bumper_x);
    const auto dk = vd::docked_pose(s, geom_.bumper_x);
    std::ostringstream o;
    o << "{\"exists\":true,\"map_id\":" << jstr(s.map_id)
      << ",\"staging\":{\"x\":" << fmt("%.4f", st.x) << ",\"y\":" << fmt("%.4f", st.y)
      << ",\"yaw\":" << fmt("%.5f", st.yaw) << "}"
      << ",\"docked\":{\"x\":" << fmt("%.4f", dk.x) << ",\"y\":" << fmt("%.4f", dk.y)
      << ",\"yaw\":" << fmt("%.5f", dk.yaw) << "}"
      << ",\"saved_at\":" << jstr(s.saved_at)
      << ",\"source\":" << jstr(s.source)
      << ",\"refined\":" << (s.refined ? "true" : "false")
      << ",\"refined_from\":" << jstr(s.refined_from)
      << ",\"refined_cm\":" << fmt("%.1f", s.refined_cm)
      << ",\"refined_deg\":" << fmt("%.1f", s.refined_deg)
      << ",\"visited_ok\":" << (s.visited_ok ? "true" : "false") << "}";
    return o.str();
  }

  void srv_get(std_srvs::srv::Trigger::Response & res)
  {
    const auto s = vd::read_dock_spot(dock_yaml_);
    if (!s || s->map_id != map_id_) {
      res.success = false;
      res.message = R"({"exists":false})";
      return;
    }
    res.success = true;
    res.message = spot_json(*s);
  }

  // 앱 지도에서 지정한 도크 위치를 저장한다(11-19 사용자). 타입은 SaveHome 을 그대로 쓴다 —
  // x·y = 지도에서 누른 도크(꼭짓점), yaw(도) = 로봇이 도크를 바라보는 방향. 지도는 5 cm 칸이라 값은 대략이고,
  // 처음 도킹 때 라이다로 잰 값으로 한 번 고쳐 저장한다(refine_spot_locked).
  void srv_set(
    const vica_interfaces::srv::SaveHome::Request & req, vica_interfaces::srv::SaveHome::Response & res)
  {
    std::lock_guard<std::mutex> lk(m_);
    res.accepted = false;
    res.visited_ok = false;
    if (!yields(job_)) {
      res.message = "busy";
      return;
    }
    if (!req.map_id.empty() && req.map_id != map_id_) {
      res.message = "map_mismatch";
      return;
    }
    if (!std::isfinite(req.x) || !std::isfinite(req.y) || !std::isfinite(req.yaw)) {
      res.message = "bad_pose";
      return;
    }
    vd::DockSpot s;
    s.map_id = map_id_;
    s.apex_x = req.x;
    s.apex_y = req.y;
    s.fwd_yaw = vd::wrap_angle(vd::rad(req.yaw));
    s.stage_cm = ap_.stage_cm;
    s.target_cm = ap_.target_cm;
    s.saved_at = now_text();
    s.source = req.source.empty() ? "map_pick" : req.source;
    s.visited_ok = false;
    std::string err;
    if (!vd::write_dock_spot(dock_yaml_, s, &err)) {
      res.message = "write_failed";
      RCLCPP_WARN(get_logger(), "도크 위치(지도에서 지정) 저장 실패: %s", err.c_str());
      return;
    }
    res.accepted = true;
    res.message = spot_json(s);
    RCLCPP_INFO(
      get_logger(), "도크 위치 저장(%s): 꼭짓점 (%.2f, %.2f) 방향 %.1f°", s.source.c_str(), s.apex_x,
      s.apex_y, req.yaw);
    publish_state_locked();
  }

  void srv_delete(std_srvs::srv::Trigger::Response & res)
  {
    std::error_code ec;
    const bool removed = std::filesystem::remove(dock_yaml_, ec);
    res.success = !ec;
    res.message = removed ? "deleted" : (ec ? ec.message() : "none");
  }

  // ── 입력 ───────────────────────────────────────────────────────────────
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr m)
  {
    std::lock_guard<std::mutex> lk(m_);
    const double now = mono_now();
    if (job_ == Job::kApproach && approach_) {
      approach_->on_scan(now, m->ranges, m->angle_min, m->angle_increment, m->range_min);
      trace_locked(now);
    } else if ((job_ == Job::kRetreat || job_ == Job::kUndock) && undock_) {
      undock_->on_scan(now, m->ranges, m->angle_min, m->angle_increment, m->range_min);
      trace_locked(now);
    } else if ((job_ == Job::kBoot || job_ == Job::kRecheck || job_ == Job::kRegister || job_ == Job::kSeek) &&
      finder_)
    {
      if (job_ == Job::kSeek) {
        seek_front_hits_ = vd::count_bumper_zone(
          geom_, m->ranges, m->angle_min, m->angle_increment, m->range_min, std::nullopt, ap_.front_zone);
      }
      ++find_scans_;   // 다시 확인: V자를 못 봤을 때 '라이다는 왔다'(도크 밖)와 '안 왔다'(모름)를 가른다
      const auto det = finder_->detect(m->ranges, m->angle_min, m->angle_increment, m->range_min);
      if (!det) {
        return;
      }
      const auto p = vd::pose_in_dock(*det);
      find_nearest_ = std::min(find_nearest_, p.x - geom_.bumper_x);   // 다시 확인: 흔들려도 본 가장 가까운 거리
      if (job_ == Job::kRegister) {   // 5번 연속은 못 맞춰도 '보이긴 했다'를 알려 주려고(11-19)
        ++reg_seen_;
        reg_last_ = det;
      }
      const bool same = find_det_ && std::abs(p.x - find_pose_.x) < 0.02 &&
        std::abs(p.y - find_pose_.y) < 0.02;
      find_streak_ = same ? find_streak_ + 1 : 1;
      find_det_ = det;
      find_pose_ = p;
    }
  }

  void on_imu(sensor_msgs::msg::Imu::ConstSharedPtr m)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (undock_) {
      undock_->on_gyro(mono_now(), m->angular_velocity.z);
    }
    if (job_ == Job::kSeek) {
      const double now = mono_now();
      if (seek_imu_t_ > 0.0 && now - seek_imu_t_ < 0.2) {
        seek_yaw_ += m->angular_velocity.z * (now - seek_imu_t_);
      }
      seek_imu_t_ = now;
    }
  }

  void on_us(int i, sensor_msgs::msg::Range::ConstSharedPtr m)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (undock_) {
      undock_->on_ultrasonic(i, mono_now(), m->range, m->max_range);
    }
  }

  void on_estop(std_msgs::msg::Bool::ConstSharedPtr m)
  {
    if (!m->data) {
      return;
    }
    std::lock_guard<std::mutex> lk(m_);
    if (approach_) {
      approach_->abort(vd::Fail::kEstop, "비상정지");
    }
    if (undock_) {
      undock_->abort(vd::Fail::kEstop, "비상정지");
    }
    if (job_ == Job::kSeek && !seek_fail_) {
      seek_fail_ = vd::Fail::kEstop;
      seek_why_ = "비상정지";
    }
  }

  void on_foreign_cmd(geometry_msgs::msg::Twist::ConstSharedPtr m)
  {
    if (std::abs(m->linear.x) < 1e-3 && std::abs(m->angular.z) < 1e-3) {
      return;
    }
    std::lock_guard<std::mutex> lk(m_);
    if (approach_) {
      approach_->abort(vd::Fail::kConflict, "다른 노드가 /cmd_vel_req 를 냄");
    }
    if (undock_) {
      undock_->abort(vd::Fail::kConflict, "다른 노드가 /cmd_vel_req 를 냄");
    }
    if (job_ == Job::kSeek && !seek_fail_) {
      seek_fail_ = vd::Fail::kConflict;
      seek_why_ = "다른 노드가 /cmd_vel_req 를 냄";
    }
  }

  void on_amcl(geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m)
  {
    std::lock_guard<std::mutex> lk(m_);
    amcl_ = vd::Pose2{m->pose.pose.position.x, m->pose.pose.position.y, quat_yaw(m->pose.pose.orientation)};
    amcl_t_ = mono_now();
  }

  // ── 주기(20 Hz, 일이 있을 때만) ────────────────────────────────────────
  void on_job_timer()
  {
    std::lock_guard<std::mutex> lk(m_);
    const double now = mono_now();
    if (job_ == Job::kNone) {
      if (tail_ticks_ > 0) {
        cmd_pub_->publish(geometry_msgs::msg::Twist());
        if (--tail_ticks_ == 0) {
          release_subs_locked();
        }
      }
      return;
    }
    if (job_ == Job::kBoot) {
      boot_tick_locked(now);
    } else if (job_ == Job::kRecheck) {
      recheck_tick_locked(now);
    } else if (job_ == Job::kRegister) {
      register_tick_locked(now);
    } else if (job_ == Job::kSeek) {
      seek_tick_locked(now);
    } else if (job_ == Job::kApproach && approach_) {
      const vd::Cmd c = approach_->on_timer(now);
      publish_cmd(c);
      const std::string ph = vd::phase_name(approach_->phase());
      if (ph != phase_) {
        phase_ = ph;
        publish_state_locked();
      }
      if (approach_->finished()) {
        approach_done_locked();
      }
    } else if ((job_ == Job::kRetreat || job_ == Job::kUndock) && undock_) {
      if (resume_turn_wait_ && !undock_->finished()) {   // 기다리는 사이 중지·비상정지로 끝났으면 시작하지 않는다
        if (!amcl_ && now - job_t0_ < 1.0) {
          publish_cmd({});
          return;
        }
        const double remaining = resume_remaining_deg_locked();
        RCLCPP_INFO(get_logger(), "나오기 이어서: 남은 회전 %+.1f° 만", remaining);
        undock_->start_turn_only(now, remaining);
      }
      resume_turn_wait_ = false;
      const vd::Cmd c = undock_->on_timer(now);
      publish_cmd(c);
      const std::string ph = vd::phase_name(undock_->phase());
      const bool hold = undock_->holding();
      if (ph != phase_ || hold != holding_) {
        phase_ = ph;
        holding_ = hold;
        publish_state_locked();
      }
      if (undock_->finished()) {
        if (job_ == Job::kRetreat) {
          retreat_done_locked();
        } else {
          undock_done_locked();
        }
      }
    }
  }

  void publish_cmd(const vd::Cmd & c)
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = c.v;
    t.angular.z = c.w;
    cmd_pub_->publish(t);
  }

  // ── 도킹 ──────────────────────────────────────────────────────────────
  void begin_approach_locked()
  {
    undock_pending_ = false;
    last_refined_ = false;
    {
      const auto s = vd::read_dock_spot(dock_yaml_);
      if (s && s->map_id == map_id_ && !s->visited_ok) {
        // 처음 도킹 — 끝에 도크 위치를 고쳐 저장하려면 로봇 위치가 필요하다. 앞 일에서 받아 둔 값은 버리고
        // 다시 구독해 지금 값을 받는다(AMCL 은 마지막 값을 보관했다가 새 구독자에게 준다).
        amcl_.reset();
        amcl_sub_.reset();
        ensure_amcl_sub_locked();
      }
    }
    approach_ = std::make_unique<vd::ApproachController>(ap_);
    approach_->start(mono_now());
    last_action_ = "dock";
    last_result_.clear();
    last_reason_.clear();
    last_why_.clear();
    phase_.clear();
    start_job_locked(Job::kApproach);
  }

  void approach_done_locked()
  {
    const auto r = approach_->result();
    const auto lp = approach_->last_pose();
    err_x_ = r.err_x_cm;
    err_y_ = r.err_y_cm;
    err_th_ = r.err_th_deg;
    if (r.success) {
      docked_ = true;
      near_dock_ = true;
      last_result_ = "success";
      last_reason_.clear();
      last_why_.clear();
      RCLCPP_INFO(
        get_logger(), "도킹 끝: 앞뒤 %+.2f cm 좌우 %+.2f cm 방향 %+.2f° (시도 %d)", r.err_x_cm,
        r.err_y_cm, r.err_th_deg, attempt_);
      // 처음 도킹(아직 확인 안 된 자리)이면 지금 잰 값으로 도크 위치를 한 번 고쳐 저장한다(11-19 사용자).
      // 그때는 AMCL 을 도크 위치에 맞추지 않는다 — 방금 AMCL 로 도크 위치를 정했다.
      if (!refine_spot_locked(r.final_pose, true)) {
        const auto s0 = vd::read_dock_spot(dock_yaml_);
        const bool coarse = s0 && s0->map_id == map_id_ && !s0->visited_ok && s0->source == "map_pick";
        if (!coarse) {
          mark_visited_locked();
          begin_pose_init_locked(PoseInit::kCheck, r.final_pose);
        } else {
          // 지도에서 대충 지정한 자리인데 로봇 위치(AMCL)가 없어 못 고쳤다 — '가 본 자리'로 굳히지 않는다.
          // 굳히면 다음부터 고치지 않고, 켜질 때 그 대략 값으로 AMCL 을 끌어당긴다. 다음 도킹 때 다시 고친다.
          RCLCPP_WARN(get_logger(), "도크 위치(지도에서 지정)를 못 고쳤다 — AMCL 값 없음. 다음 도킹 때 다시 고친다");
        }
      }
      end_job_locked();
      return;
    }
    // 준비 위치에서 V자는 봤는데 정면에서 벗어나 있다(지정한 자리·방향이 대략이라) — 본 값으로 도크 위치를
    // 고쳐 둔다. 미션이 고친 준비 위치로 한 번 더 온다(11-19).
    if (r.fail == vd::Fail::kOutOfRange && r.has_start) {
      refine_spot_locked(r.start, false);
    }
    // 출발할 때 V자를 한 번도 못 찾았다(12-03 실기: Nav2 가 준비 위치 18 cm 뒤·9° 비스듬히 '도착'해 V자가 인식
    // 거리 끝 — 꼭짓점 1.33 m). 저장된 도크 위치와 AMCL 로 도크 쪽을 보고 천천히 다가가며 한 번 더 찾는다.
    if (r.fail == vd::Fail::kNotFound && !r.has_start && !seek_tried_ && !cancel_req_ && start_seek_locked()) {
      return;
    }
    // 가까이서 놓쳤거나 오차가 크거나 회전 여유가 없으면: 준비 위치로 물러나 한 번 더
    const bool near_fail = r.fail == vd::Fail::kLost || r.fail == vd::Fail::kMisaligned ||
      r.fail == vd::Fail::kTooClose;
    const double d_stage = geom_.bumper_x + ap_.stage_cm / 100.0;
    if (near_fail && attempt_ == 1 && !cancel_req_ && lp && lp->x < d_stage - 0.05) {
      RCLCPP_WARN(get_logger(), "도킹 1차 실패(%s) — 준비 위치로 물러나 다시", vd::fail_name(r.fail));
      near_dock_ = (lp->x - geom_.bumper_x) < up_.until_cm / 100.0;   // 물러나다 V자를 못 보고 끝나도 이 값이 남는다
      attempt_ = 2;
      vd::UndockParams rp = up_;
      rp.until_cm = ap_.stage_cm;
      rp.turn_deg = 0.0;   // 후진만
      undock_ = std::make_unique<vd::UndockController>(rp);
      undock_->start(mono_now());
      approach_.reset();
      job_ = Job::kRetreat;
      start_job_locked(Job::kRetreat);
      return;
    }
    docked_ = false;
    if (lp) {
      near_dock_ = (lp->x - geom_.bumper_x) < up_.until_cm / 100.0;
    }   // V자를 한 번도 못 봤으면 전 값을 둔다 — 사람이 가렸을 수 있다(도크 앞인데 내리면 Nav2 가 그 자리에서 돈다)
    fail_locked(r.fail, r.why);
  }


  // ── 다가가며 찾기(12-03 사용자) ─────────────────────────────────────────
  // 출발할 때 V자를 못 찾으면(not_found) 한 번만: AMCL 로 도크 쪽을 향해 제자리에서 돌고(자이로로 잼), 5 cm/s 로
  // 최대 30 cm 다가가며 찾는다. V자를 3번 연속 같은 자리로 보면 원래 들어가기(approach)로 넘어간다.
  // 범퍼→꼭짓점 0.90 m 보다 가까이는 가지 않는다(AMCL 기준). 꼭짓점까지 몸 중심 1.0 m 보다 가까우면 돌지 않는다
  // (회전 여유: 손잡이 끝 반경 0.67 m + V자 팔). 앞 30 cm 에 물체가 있으면 멈추고 실패.
  static constexpr double kSeekMinCenterM = 1.0;
  static constexpr double kSeekMaxCenterM = 2.6;
  static constexpr double kSeekKeepBumperM = 0.90;
  static constexpr double kSeekMaxFwdM = 0.30;
  static constexpr double kSeekV = 0.05;

  bool start_seek_locked()
  {
    const auto spot = vd::read_dock_spot(dock_yaml_);
    if (!spot || spot->map_id != map_id_) {
      return false;
    }
    seek_tried_ = true;
    seek_apex_ = {spot->apex_x, spot->apex_y, spot->fwd_yaw};
    seek_phase_ = SeekPhase::kWaitAmcl;
    seek_fail_.reset();
    seek_why_.clear();
    seek_yaw_ = 0.0;
    seek_imu_t_ = 0.0;
    seek_front_hits_ = 0;
    approach_.reset();
    amcl_.reset();
    amcl_sub_.reset();
    ensure_amcl_sub_locked();
    RCLCPP_INFO(get_logger(), "출발할 때 V자를 못 찾음 — 도크 쪽으로 돌아 천천히 다가가며 찾는다");
    start_job_locked(Job::kSeek);
    phase_ = "SEEK";
    publish_state_locked();
    return true;
  }

  void seek_end_locked(vd::Fail f, const std::string & why)
  {
    cmd_pub_->publish(geometry_msgs::msg::Twist());
    fail_locked(f, why);
  }

  void seek_tick_locked(double now)
  {
    if (seek_fail_) {
      seek_end_locked(*seek_fail_, seek_why_);
      return;
    }
    if (find_streak_ >= 3 && find_det_) {
      cmd_pub_->publish(geometry_msgs::msg::Twist());
      RCLCPP_INFO(
        get_logger(), "다가가며 찾기: V자를 찾음(범퍼→꼭짓점 %.1f cm) — 들어가기를 다시 시작",
        (find_pose_.x - geom_.bumper_x) * 100.0);
      begin_approach_locked();
      return;
    }
    if (now - job_t0_ > 20.0) {
      seek_end_locked(vd::Fail::kNotFound, "다가가며 찾기 시간 초과");
      return;
    }
    vd::Cmd c;
    if (seek_phase_ == SeekPhase::kWaitAmcl) {
      if (!amcl_) {
        if (now - job_t0_ > 1.5) {
          seek_end_locked(vd::Fail::kNotFound, "V자를 못 찾았고 로봇 위치(AMCL)도 없음");
        }
        return;
      }
      const double dx = seek_apex_.x - amcl_->x;
      const double dy = seek_apex_.y - amcl_->y;
      const double d = std::hypot(dx, dy);
      if (d < kSeekMinCenterM || d > kSeekMaxCenterM) {
        seek_end_locked(
          vd::Fail::kNotFound, "V자를 못 찾음(도크까지 " + fmt("%.2f", d) + " m — 다가가며 찾는 범위 밖)");
        return;
      }
      seek_turn_ = vd::wrap_angle(std::atan2(dy, dx) - amcl_->yaw);
      seek_fwd_m_ = std::clamp(d - geom_.bumper_x - kSeekKeepBumperM, 0.0, kSeekMaxFwdM);
      RCLCPP_INFO(
        get_logger(), "다가가며 찾기: 도크까지 %.2f m · 돌 각 %+.1f° · 앞으로 최대 %.0f cm", d,
        vd::deg(seek_turn_), seek_fwd_m_ * 100.0);
      seek_phase_ = SeekPhase::kTurn;
      seek_yaw_ = 0.0;
      return;
    }
    if (seek_phase_ == SeekPhase::kTurn) {
      const bool gyro_ok = seek_imu_t_ > 0.0 && now - seek_imu_t_ < 0.3;
      const double rem = seek_turn_ - seek_yaw_;
      if (std::abs(rem) < vd::rad(3.0)) {
        seek_phase_ = SeekPhase::kFwd;
        seek_fwd_t0_ = now;
      } else if (gyro_ok) {
        c.w = (rem > 0 ? 1.0 : -1.0) * (std::abs(rem) > vd::rad(10.0) ? 0.25 : 0.10);
      }
    } else if (seek_phase_ == SeekPhase::kFwd) {
      if (seek_front_hits_ >= 3) {
        seek_end_locked(vd::Fail::kObstacle, "다가가며 찾는 중 앞 30 cm 안에 물체");
        return;
      }
      const double went = (now - seek_fwd_t0_) * kSeekV;
      if (went < seek_fwd_m_) {
        c.v = kSeekV;
      } else if (now - seek_fwd_t0_ - seek_fwd_m_ / kSeekV > 1.0) {
        seek_end_locked(vd::Fail::kNotFound, "도크 쪽으로 다가가도 V자를 못 찾음");
        return;
      }
    }
    publish_cmd(c);
  }

  void retreat_done_locked()
  {
    const auto r = undock_->result();
    if (r.success) {
      undock_.reset();
      begin_approach_locked();
      return;
    }
    const auto lx = undock_->last_x();
    if (lx) {
      near_dock_ = (*lx - geom_.bumper_x) < up_.until_cm / 100.0;
    }   // 못 봤으면 approach_done_locked 가 물러나기 전에 넣어 둔 값 — 방금 가까이서 V자를 봤다(가려졌을 뿐이다)
    fail_locked(r.fail, r.why);
  }

  // 도크 '안'에서 나오려는데 V자를 한 번도 못 본 채 끝났다 — 도크 안이 아니라고 봐도 되는가(11-19 검토).
  // 도크 안이면 V자가 범퍼 앞 14 cm 에 있어 사람이 사이를 가릴 수 없다. 스캔은 왔는데 찾는 시간(5 s) 내내 V자가
  // 없었으면 도크 안이 아니다(손으로 옮긴 로봇은 이렇게 풀린다). 도크 '근처'(30~85 cm)는 사람이 가릴 수 있어 이것으로
  // 내리지 않는다 — 내리면 도크 앞인데 미션이 Nav2 제자리 회전을 보낸다. 근처 표시가 낡은 것은 미션이 로봇 위치로
  // 판정해 cancel(쉬는 중)로 내린다.
  static bool unseen_means_away(vd::Fail f, int scans)
  {
    return f == vd::Fail::kNotFound && scans >= 10;
  }

  void undock_done_locked()
  {
    const auto r = undock_->result();
    if (r.success) {
      docked_ = false;
      near_dock_ = false;
      undock_pending_ = false;
      last_result_ = "success";
      RCLCPP_INFO(
        get_logger(), "해제 끝: 후진 %.1f cm(넘침 %.1f) 회전 %.1f° · 버린 V자 검출 %d 장", r.back_cm,
        r.back_overshoot_cm, r.turned_deg, undock_->rejected());
      end_job_locked();
      return;
    }
    // 멈춘 자리를 남긴다 — 11-24 실기에서 후진이 어디서 끝났는지 로그로는 알 수 없었다
    {
      const auto lx = undock_->last_x();
      RCLCPP_INFO(
        get_logger(), "나오기 멈춘 자리: 단계 %s · 시작 범퍼→꼭짓점 %.1f cm · 마지막 %s · 버린 V자 검출 %d 장",
        vd::phase_name(undock_->abort_phase()), (r.start_x - geom_.bumper_x) * 100.0,
        lx ? fmt("%.1f cm", (*lx - geom_.bumper_x) * 100.0).c_str() : "못 봄", undock_->rejected());
    }
    // 움직이기 시작한 뒤 멈췄다(중지·비상정지·막힘 등) — '도크에서 나오기'를 다시 누르면 이어서 한다(11-19 사용자)
    const auto ph = undock_->abort_phase();
    const bool turning = ph == vd::UndockPhase::kSettleBack || ph == vd::UndockPhase::kTurn ||
      ph == vd::UndockPhase::kSettleTurn;
    if (turning && std::abs(undock_->turn_remaining_deg()) <= up_.turn_done_deg) {
      // 남은 회전이 10° 안 — 다 나온 것으로 본다(11-19 사용자). 멈춘 사유는 로그에만 남긴다.
      docked_ = false;
      near_dock_ = false;
      undock_pending_ = false;
      last_result_ = "success";
      RCLCPP_INFO(
        get_logger(), "해제 끝: 남은 회전 %.1f° — 끝난 것으로 본다(멈춘 사유 %s)",
        undock_->turn_remaining_deg(), vd::fail_name(r.fail));
      end_job_locked();
      return;
    }
    if (ph == vd::UndockPhase::kBack || turning) {
      undock_pending_ = true;
      pending_turn_only_ = turning;
      pending_remaining_deg_ = undock_->turn_remaining_deg();
      RCLCPP_INFO(
        get_logger(), "나오다 멈춤(%s): %s", vd::phase_name(ph),
        turning ? "남은 회전만 이어서 할 수 있다" : "후진부터 이어서 할 수 있다");
    }
    if (turning) {
      // 회전 중에는 V자를 못 봐 last_x 가 없다 — 후진은 끝났으니 도크 밖(85 cm)이다
      near_dock_ = false;
      docked_ = false;
      fail_locked(r.fail, r.why);
      return;
    }
    const auto lx = undock_->last_x();
    if (lx) {
      near_dock_ = (*lx - geom_.bumper_x) < up_.until_cm / 100.0;
      if (!((*lx - geom_.bumper_x) < 0.20)) {
        docked_ = false;   // 출발 전에 막혀 끝났다면(아직 20 cm 안) 도크 안 그대로
      }
    } else if (docked_ && unseen_means_away(r.fail, undock_->scans())) {
      near_dock_ = false;
      docked_ = false;
    }   // 그 밖(도크 근처, V자를 보기 전에 중지·비상정지, 스캔이 안 옴)은 전 값을 둔다
    fail_locked(r.fail, r.why);
  }

  // 이어서 돌 각(°, turn_dir 방향 +). 멈출 때 자이로로 잰 남은 각이 기본이고, 저장된 도크 방향 + AMCL 로 구한 값과
  // 20° 넘게 다르면(그사이 사람이 로봇을 돌렸다) AMCL 쪽을 쓴다 — AMCL 은 0.2 rad 마다만 갱신돼 덜 정밀하다.
  double resume_remaining_deg_locked()
  {
    const double g = pending_remaining_deg_;
    const auto s = vd::read_dock_spot(dock_yaml_);
    if (!amcl_ || !s || s->map_id != map_id_) {
      return g;
    }
    const double away = vd::wrap_angle(s->fwd_yaw + M_PI);   // 도크를 등진 방향
    const double a = vd::deg(vd::wrap_angle(away - amcl_->yaw)) * static_cast<double>(up_.turn_dir);
    const double diff = vd::deg(vd::wrap_angle(vd::rad(a - g)));
    if (std::abs(diff) > 20.0) {
      RCLCPP_WARN(get_logger(), "남은 회전: 자이로 %+.1f° 와 AMCL %+.1f° 가 다름 — AMCL 값을 쓴다", g, a);
      return a;
    }
    return g;
  }

  void fail_locked(vd::Fail f, const std::string & why)
  {
    last_result_ = "failed";
    last_reason_ = vd::fail_name(f);
    last_why_ = why;
    RCLCPP_WARN(get_logger(), "%s 실패: %s (%s)", last_action_.c_str(), last_reason_.c_str(), why.c_str());
    end_job_locked();
  }

  // 아직 확인 안 된 도크 위치를, 지금 로봇 위치(AMCL)와 라이다로 잰 도크 기준 위치로 다시 계산해 저장한다.
  // visited = 도킹에 성공해 확인까지 끝났는가. 고쳤으면 true. (/amcl_pose 는 0.10 m·0.10 rad 움직일 때만
  // 새로 나오므로 축 방향으로 10 cm 까지 낡을 수 있다 — 준비 위치·초기 위치 용도로는 충분하다.)
  bool refine_spot_locked(const vd::DockPose & measured, bool visited)
  {
    const auto s = vd::read_dock_spot(dock_yaml_);
    if (!s || s->map_id != map_id_ || s->visited_ok || !amcl_) {
      return false;
    }
    vd::DockSpot n = vd::spot_from_pose(*amcl_, measured);
    n.map_id = s->map_id;
    n.stage_cm = s->stage_cm;
    n.target_cm = s->target_cm;
    n.saved_at = now_text();
    n.source = "v_detect";
    n.visited_ok = visited;
    n.refined = true;
    n.refined_from = s->refined ? s->refined_from : s->source;
    n.refined_cm = std::hypot(n.apex_x - s->apex_x, n.apex_y - s->apex_y) * 100.0 +
      (s->refined ? s->refined_cm : 0.0);
    n.refined_deg = std::abs(vd::deg(vd::wrap_angle(n.fwd_yaw - s->fwd_yaw))) +
      (s->refined ? s->refined_deg : 0.0);
    std::string err;
    if (!vd::write_dock_spot(dock_yaml_, n, &err)) {
      RCLCPP_WARN(get_logger(), "도크 위치 고쳐 저장 실패: %s", err.c_str());
      return false;
    }
    last_refined_ = true;
    last_refined_cm_ = n.refined_cm;
    last_refined_deg_ = n.refined_deg;
    RCLCPP_INFO(
      get_logger(), "도크 위치를 라이다로 잰 값으로 고쳐 저장(%s 에서): %.1f cm · %.1f°%s",
      n.refined_from.c_str(), n.refined_cm, n.refined_deg, visited ? " · 가 본 자리" : "");
    return true;
  }

  void mark_visited_locked()
  {
    auto s = vd::read_dock_spot(dock_yaml_);
    if (s && s->map_id == map_id_ && !s->visited_ok) {
      s->visited_ok = true;
      std::string err;
      if (!vd::write_dock_spot(dock_yaml_, *s, &err)) {
        RCLCPP_WARN(get_logger(), "dock.yaml visited_ok 기록 실패: %s", err.c_str());
      }
    }
  }

  // ── 켜질 때: 도크에 있는가 ─────────────────────────────────────────────
  void boot_tick_locked(double now)
  {
    if (find_streak_ >= 5 && find_det_) {
      const auto p = find_pose_;
      const double bumper_apex = p.x - geom_.bumper_x;
      const auto place = vd::dock_place(p, geom_.bumper_x, ap_.target_cm, up_.until_cm);
      if (place == vd::DockPlace::kDocked) {
        docked_ = true;
        near_dock_ = true;
        RCLCPP_INFO(
          get_logger(), "켜질 때 도크 안: 범퍼→꼭짓점 %.1f cm 좌우 %+.1f cm", bumper_apex * 100.0,
          p.y * 100.0);
        if (boot_user_pose_) {
          RCLCPP_INFO(get_logger(), "사람이 초기 위치를 잡아 AMCL 을 도크 위치로 잡지 않음");
        } else {
          begin_pose_init_locked(PoseInit::kForce, p);
        }
      } else {
        near_dock_ = place == vd::DockPlace::kNear;
      }
      job_ = Job::kNone;
      boot_user_pose_ = false;
      release_subs_locked();
      publish_state_locked();
      return;
    }
    if (now - job_t0_ > boot_check_s_) {
      job_ = Job::kNone;
      boot_user_pose_ = false;
      release_subs_locked();
      publish_state_locked();
    }
  }

  // ── 초기 위치를 받은 뒤: 도크 상태를 라이다로 다시 본다(11-24 사용자) ──────────
  // 도크 안·근처·나오다 멈춤은 일이 끝날 때만 정한다 — 그 뒤 로봇을 옮기면 낡는다. 11-24 실기: 나오기가 후진 전에
  // 멈춘 뒤(no_motion) 로봇을 옮겨 위치 저장이 범퍼→꼭짓점 93.6 cm 를 쟀는데도 '도크 안'이 남아, 초기 위치를
  // 잡은 뒤에도 도킹이 already_docked 로 거절됐다. 사람이 위치를 다시 잡았으면 로봇을 옮겼을 수 있으니 다시 본다.
  // AMCL 이 아니라 V자를 직접 본다 — 도크 근처에서 AMCL 은 틀린 적이 있다(11-19, 같은 도크 두 값이 48.8 cm 차이).
  // AMCL 초기 위치는 잡지 않는다(사람이 방금 잡았다).
  void recheck_tick_locked(double now)
  {
    vd::RecheckSeen seen;
    seen.scans = find_scans_;
    if (find_streak_ >= 5 && find_det_) {
      seen.stable = vd::dock_place(find_pose_, geom_.bumper_x, ap_.target_cm, up_.until_cm);
    } else if (now - job_t0_ < recheck_s_) {
      return;   // 더 본다
    }
    if (find_det_) {
      seen.nearest_apex_m = seen.stable ? find_pose_.x - geom_.bumper_x : find_nearest_;
    }
    // 사람이 잡은 초기 위치 → 꼭짓점 거리(지도). V자를 못 봤을 때 '근처'를 내릴지에만 쓴다. 지도에서 대충 지정하고
    // 아직 라이다로 못 고친 도크 위치(map_pick, 미확인)는 믿지 않는다(11-24 재검토).
    std::optional<double> user_dist;
    if (user_pose_) {
      const auto spot = vd::read_dock_spot(dock_yaml_);
      if (spot && spot->map_id == map_id_ && !(spot->source == "map_pick" && !spot->visited_ok)) {
        user_dist = std::hypot(user_pose_->x - spot->apex_x, user_pose_->y - spot->apex_y);
      }
    }
    const vd::DockFlags prev{docked_, near_dock_, undock_pending_};
    const auto before = dock_label(docked_, near_dock_, undock_pending_);
    const auto f = vd::recheck_flags(seen, prev, user_dist, ap_.target_cm, up_.until_cm);
    const std::string what = seen.stable ? fmt("범퍼→꼭짓점 %.1f cm", *seen.nearest_apex_m * 100.0) :
      seen.nearest_apex_m ? fmt("V자가 흔들림, 가장 가까이 %.1f cm", *seen.nearest_apex_m * 100.0) :
      "V자 안 보임, 스캔 " + std::to_string(find_scans_) + " 장";
    const std::string where = user_dist ? fmt(" · 초기 위치→꼭짓점 %.2f m", *user_dist) : std::string();
    if (!f) {
      RCLCPP_WARN(
        get_logger(), "도크 상태 다시 확인: 판단 못 함 — %s 그대로(%s%s)", before, what.c_str(), where.c_str());
    } else {
      docked_ = f->docked;
      near_dock_ = f->near;
      undock_pending_ = f->pending;
      if (!undock_pending_) {
        pending_turn_only_ = false;
      }
      RCLCPP_INFO(
        get_logger(), "도크 상태 다시 확인: %s → %s(%s%s)", before,
        dock_label(docked_, near_dock_, undock_pending_), what.c_str(), where.c_str());
    }
    job_ = Job::kNone;
    release_subs_locked();
    publish_state_locked();
  }

  static const char * dock_label(bool docked, bool near, bool pending)
  {
    if (docked) {
      return "도크 안";
    }
    if (pending) {
      return "나오다 멈춤";
    }
    return near ? "도크 근처" : "도크 밖";
  }

  // 사람이 초기 위치를 잡았다(앱 위치 확정·rviz). 이 노드가 낸 /initialpose 는 구독 옵션으로 빠진다.
  void on_initial_pose(geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m)
  {
    std::lock_guard<std::mutex> lk(m_);
    if (m->header.frame_id.empty() || m->header.frame_id == "map") {
      user_pose_ = vd::Pose2{m->pose.pose.position.x, m->pose.pose.position.y, quat_yaw(m->pose.pose.orientation)};
    } else {
      user_pose_.reset();
    }
    const bool was_init = pose_init_ != PoseInit::kNone;
    stop_pose_init_locked("user");   // 사람이 잡은 값을 도크 자리로 되돌리지 않는다
    if (job_ == Job::kBoot) {
      // 켤 때 확인은 라이다가 늦게 떠도 20 s 까지 찾는다 — 2 s 다시 확인으로 바꾸면 도크 안인 로봇을 못 보고 끝날 수 있다
      // (11-24 검토). 그대로 두고, 끝날 때 AMCL 을 도크 위치로 잡지만 않는다.
      boot_user_pose_ = true;
      RCLCPP_INFO(get_logger(), "초기 위치 받음 — 켤 때 확인 중이라 그대로 둔다(AMCL 은 사람 값)");
    } else if (!yields(job_)) {
      RCLCPP_INFO(get_logger(), "초기 위치 받음 — %s 중이라 다시 확인하지 않는다(끝날 때 정해진다)", job_name(job_));
    } else if (tail_ticks_ > 0) {
      // 움직이던 일이 0.5 s 안에 끝났다 — 상태는 방금 정해졌고, 정지 명령(0)을 끊지 않는다
      RCLCPP_INFO(get_logger(), "초기 위치 받음 — 방금 일이 끝나 다시 확인하지 않는다");
    } else {
      RCLCPP_INFO(get_logger(), "초기 위치 받음 — 도크 상태를 라이다로 다시 본다");
      start_job_locked(Job::kRecheck);
      return;
    }
    if (was_init) {
      publish_state_locked();   // pose_init 'pending' 을 남기지 않는다
    }
  }

  // ── 도크 위치 저장 ────────────────────────────────────────────────────
  void register_tick_locked(double now)
  {
    if (find_streak_ >= 5 && find_det_ && amcl_) {
      vd::DockSpot s = vd::spot_from_detection(*amcl_, *find_det_);
      s.map_id = map_id_;
      s.stage_cm = ap_.stage_cm;
      s.target_cm = ap_.target_cm;
      s.saved_at = now_text();
      s.source = "v_detect";
      s.visited_ok = false;
      const auto st = vd::staging_pose(s, geom_.bumper_x);
      std::string err;
      if (!vd::write_dock_spot(dock_yaml_, s, &err)) {
        register_ok_ = false;
        register_reply_ = "{\"reason\":\"write_failed\",\"why\":" + jstr(err) + "}";
      } else {
        const double moved = std::hypot(st.x - amcl_->x, st.y - amcl_->y);
        const double turned = vd::deg(vd::wrap_angle(st.yaw - amcl_->yaw));
        std::ostringstream o;
        o << "{\"staging\":{\"x\":" << fmt("%.4f", st.x) << ",\"y\":" << fmt("%.4f", st.y)
          << ",\"yaw\":" << fmt("%.5f", st.yaw) << "},\"moved_cm\":" << fmt("%.1f", moved * 100.0)
          << ",\"turned_deg\":" << fmt("%.1f", turned) << ",\"bumper_to_apex_cm\":"
          << fmt("%.1f", (find_pose_.x - geom_.bumper_x) * 100.0) << "}";
        register_ok_ = true;
        register_reply_ = o.str();
        RCLCPP_INFO(get_logger(), "도크 위치 저장: %s", register_reply_.c_str());
      }
      end_job_locked();
      return;
    }
    if (now - job_t0_ > 3.5) {
      register_ok_ = false;
      if (!amcl_) {
        register_reply_ = R"({"reason":"no_amcl"})";
      } else if (reg_seen_ > 0 && reg_last_) {
        // 가끔만 보였다 — 다시 자리 잡기 쉽게 로봇에서 본 거리·방향을 같이 준다(11-19 사용자, 목업 87)
        const auto & a = reg_last_->apex;
        const auto pz = vd::pose_in_dock(*reg_last_);
        std::ostringstream o;
        o << "{\"reason\":\"unstable\",\"dist_m\":" << fmt("%.2f", std::hypot(a.x, a.y))
          << ",\"bearing_deg\":" << fmt("%.1f", vd::deg(std::atan2(a.y, a.x)))
          << ",\"oblique_deg\":" << fmt("%.1f", std::abs(vd::deg(std::atan2(pz.y, pz.x)))) << "}";
        register_reply_ = o.str();
      } else {
        register_reply_ = R"({"reason":"not_found"})";
      }
      end_job_locked();
    }
  }

  // ── AMCL 초기 위치 ────────────────────────────────────────────────────
  enum class PoseInit { kNone, kForce, kCheck };

  void ensure_amcl_sub_locked()
  {
    if (!amcl_sub_) {
      auto opt = rclcpp::SubscriptionOptions();
      opt.callback_group = main_group_;
      amcl_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/amcl_pose", rclcpp::QoS(1).transient_local().reliable(),
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {on_amcl(m);}, opt);
    }
  }

  // kForce: 켜질 때 도크 안 — AMCL 이 뜰 때까지 기다렸다가 도크 위치로 잡는다(최대 90 s).
  // kCheck: 도킹 직후 — AMCL 이 도크 위치와 10 cm·3° 넘게 다를 때만 다시 잡는다.
  void begin_pose_init_locked(PoseInit mode, const vd::DockPose & measured)
  {
    const auto s = vd::read_dock_spot(dock_yaml_);
    if (!s || s->map_id != map_id_) {
      RCLCPP_WARN(get_logger(), "도크 위치가 저장되지 않아 AMCL 초기 위치를 잡지 않음(%s)", dock_yaml_.c_str());
      return;
    }
    if (s->source == "map_pick" && !s->visited_ok) {
      // 지도에서 대충 지정한 자리(아직 라이다로 못 고침)로는 AMCL 을 끌어당기지 않는다(11-19)
      RCLCPP_INFO(get_logger(), "도크 위치가 지도에서 지정한 값이라(미확인) AMCL 초기 위치를 잡지 않음");
      return;
    }
    pose_target_ = vd::spot_to_map(*s, measured);
    pose_init_ = mode;
    pose_t0_ = mono_now();
    pose_sent_t_ = -1.0;
    pose_far_ = 0;
    amcl_.reset();   // 예전 값으로 판정하지 않는다(구독하면 AMCL 이 보관한 최근 값이 다시 온다)
    ensure_amcl_sub_locked();
    if (!pose_timer_) {
      pose_timer_ = create_wall_timer(1s, [this]() {on_pose_timer();}, main_group_);
    }
  }

  // 초기 위치 잡기를 접는다(로봇이 움직이기 시작한다 등). AMCL 구독은 일이 쓰고 있을 수 있어 일이 끝날 때 정리된다.
  void stop_pose_init_locked(const char * why)
  {
    if (pose_init_ == PoseInit::kNone) {
      return;
    }
    pose_init_ = PoseInit::kNone;
    pose_result_ = why;
    if (pose_timer_) {
      pose_timer_->cancel();
      pose_timer_.reset();
    }
    RCLCPP_INFO(get_logger(), "AMCL 초기 위치: %s(그만 보냄)", why);
  }

  void on_pose_timer()
  {
    std::lock_guard<std::mutex> lk(m_);
    const double now = mono_now();
    const auto close_to_target = [this]() {
        return amcl_ && std::hypot(amcl_->x - pose_target_.x, amcl_->y - pose_target_.y) <= 0.10 &&
               std::abs(vd::wrap_angle(amcl_->yaw - pose_target_.yaw)) <= vd::rad(3.0);
      };
    bool done = false;
    if (pose_init_ == PoseInit::kCheck) {
      if (pose_sent_t_ < 0) {
        if (amcl_ && close_to_target()) {
          done = true;
          pose_result_ = "kept";
        } else if (amcl_ || now - pose_t0_ > 3.0) {
          send_initial_pose_locked(now);
        }
      } else if (amcl_ && amcl_t_ > pose_sent_t_ && close_to_target()) {
        done = true;
        pose_result_ = "set";
      }
    } else if (pose_init_ == PoseInit::kForce) {
      const bool replied = amcl_ && pose_sent_t_ > 0 && amcl_t_ > pose_sent_t_;
      if (replied && close_to_target()) {
        done = true;
        pose_result_ = "set";
      } else if (replied && ++pose_far_ >= 3) {
        // AMCL 이 받고 답했는데 10 cm·3° 안으로 안 들어온다 — 더 끌어당기지 않는다. 계속 보내면 로봇이 도크를
        // 떠난 뒤에도(앱 수동 주행 등) 1 s 마다 도크 자리로 되돌린다(11-19 검토).
        done = true;
        pose_result_ = "set_far";
      } else if (amcl_listening()) {
        send_initial_pose_locked(now);   // AMCL 이 받을 때까지 1 s 마다
      }
    }
    const double limit = pose_init_ == PoseInit::kForce ? 90.0 : 15.0;
    if (!done && now - pose_t0_ > limit) {
      done = true;
      pose_result_ = "timeout";
    }
    if (done || pose_init_ == PoseInit::kNone) {
      RCLCPP_INFO(get_logger(), "AMCL 초기 위치: %s", pose_result_.c_str());
      pose_init_ = PoseInit::kNone;
      if (pose_timer_) {
        pose_timer_->cancel();
        pose_timer_.reset();
      }
      if (job_ != Job::kRegister) {
        amcl_sub_.reset();
      }
      publish_state_locked();
    }
  }

  // AMCL 이 /initialpose 를 듣는가. 구독자 수로는 안 된다 — 이 노드도 /initialpose 를 듣는다(11-24).
  bool amcl_listening() const
  {
    for (const auto & i : get_subscriptions_info_by_topic("/initialpose")) {
      if (i.node_name() == "amcl") {
        return true;
      }
    }
    return false;
  }

  void send_initial_pose_locked(double now)
  {
    geometry_msgs::msg::PoseWithCovarianceStamped m;
    m.header.frame_id = "map";
    m.header.stamp = this->now();
    m.pose.pose.position.x = pose_target_.x;
    m.pose.pose.position.y = pose_target_.y;
    m.pose.pose.orientation.z = std::sin(pose_target_.yaw / 2.0);
    m.pose.pose.orientation.w = std::cos(pose_target_.yaw / 2.0);
    m.pose.covariance[0] = 0.05 * 0.05;
    m.pose.covariance[7] = 0.05 * 0.05;
    m.pose.covariance[35] = std::pow(vd::rad(3.0), 2);
    init_pub_->publish(m);
    pose_sent_t_ = now;
  }

  // ── 상태 토픽 ─────────────────────────────────────────────────────────
  void publish_state_locked()
  {
    std::string state = "idle";
    if (job_ == Job::kApproach || job_ == Job::kRetreat || job_ == Job::kSeek) {
      state = "docking";
    } else if (job_ == Job::kUndock) {
      state = "undocking";
    } else if (docked_) {
      state = "docked";
    }
    std::ostringstream o;
    o << "{\"state\":" << jstr(state) << ",\"job\":" << jstr(job_name(job_))
      << ",\"phase\":" << jstr(job_ == Job::kNone ? "" : phase_)
      << ",\"holding\":" << (holding_ && job_ != Job::kNone ? "true" : "false")
      << ",\"near_dock\":" << (near_dock_ ? "true" : "false")
      << ",\"undock_pending\":" << (undock_pending_ ? "true" : "false")
      << ",\"attempt\":" << attempt_
      << ",\"last\":{\"action\":" << jstr(last_action_) << ",\"result\":" << jstr(last_result_)
      << ",\"reason\":" << jstr(last_reason_) << ",\"why\":" << jstr(last_why_)
      << ",\"err_x_cm\":" << fmt("%.2f", err_x_) << ",\"err_y_cm\":" << fmt("%.2f", err_y_)
      << ",\"err_th_deg\":" << fmt("%.2f", err_th_)
      << ",\"refined\":" << (last_refined_ ? "true" : "false")
      << ",\"refined_cm\":" << fmt("%.1f", last_refined_cm_)
      << ",\"refined_deg\":" << fmt("%.1f", last_refined_deg_) << "}"
      << ",\"pose_init\":" << jstr(pose_init_ == PoseInit::kNone ? pose_result_ : "pending")
      << ",\"seq\":" << ++seq_ << "}";
    std_msgs::msg::String m;
    m.data = o.str();
    state_pub_->publish(m);
  }

  // ── 시험 기록(trace_dir 가 있을 때만) ─────────────────────────────────
  void open_trace_locked()
  {
    if (trace_dir_.empty() || !motion_job(job_)) {
      return;
    }
    std::error_code ec;
    std::filesystem::create_directories(trace_dir_, ec);
    char name[64];
    std::time_t t = std::time(nullptr);
    std::strftime(name, sizeof(name), "%Y%m%d_%H%M%S", std::localtime(&t));
    if (trace_.is_open()) {   // 물러나 다시 할 때: 앞 구간 파일을 닫고 새로 연다
      trace_.close();
    }
    trace_.clear();
    trace_.open(trace_dir_ + "/" + job_name(job_) + "_" + name + ".csv");
    trace_ << "t_s,job,phase,holding\n";
  }

  void trace_locked(double now)
  {
    if (!trace_.is_open()) {
      return;
    }
    trace_ << fmt("%.3f", now - job_t0_) << "," << job_name(job_) << "," << phase_ << ","
           << (holding_ ? 1 : 0) << "\n";
  }

  void close_trace_locked()
  {
    if (trace_.is_open()) {
      trace_ << "# result," << last_action_ << "," << last_result_ << "," << last_reason_ << "\n";
      trace_.close();
    }
  }

  // ── 상태 ──────────────────────────────────────────────────────────────
  std::mutex m_;
  vd::RobotGeometry geom_;
  vd::ApproachParams ap_;
  vd::UndockParams up_;
  std::string dock_yaml_;
  std::string map_id_;
  bool auto_initial_pose_{true};
  double boot_check_s_{20.0};
  double recheck_s_{2.0};
  std::string trace_dir_;
  std::ofstream trace_;

  rclcpp::CallbackGroup::SharedPtr srv_group_;
  rclcpp::CallbackGroup::SharedPtr main_group_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_watch_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> us_subs_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr amcl_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_sub_;   // 평소 구독
  rclcpp::TimerBase::SharedPtr job_timer_;
  rclcpp::TimerBase::SharedPtr pose_timer_;

  Job job_{Job::kNone};
  double job_t0_{0.0};
  int tail_ticks_{0};
  std::unique_ptr<vd::ApproachController> approach_;
  std::unique_ptr<vd::UndockController> undock_;
  std::unique_ptr<vd::VDetector> finder_;
  int find_streak_{0};
  int find_scans_{0};
  // 다가가며 찾기
  enum class SeekPhase { kWaitAmcl, kTurn, kFwd };
  SeekPhase seek_phase_{SeekPhase::kWaitAmcl};
  bool seek_tried_{false};
  std::optional<vd::Fail> seek_fail_;
  std::string seek_why_;
  vd::Pose2 seek_apex_;
  double seek_turn_{0.0};
  double seek_yaw_{0.0};
  double seek_imu_t_{0.0};
  double seek_fwd_m_{0.0};
  double seek_fwd_t0_{0.0};
  int seek_front_hits_{0};
  double find_nearest_{std::numeric_limits<double>::infinity()};
  std::optional<vd::Pose2> user_pose_;   // 사람이 마지막으로 잡은 초기 위치(지도)
  bool boot_user_pose_{false};           // 켤 때 확인 중 사람이 초기 위치를 잡았다 — 도크 위치로 AMCL 을 잡지 않는다
  std::optional<vd::VDetection> find_det_;
  vd::DockPose find_pose_;
  int attempt_{0};
  bool docked_{false};
  bool near_dock_{false};
  // 나오다 멈춤(11-19): 다시 나오기를 누르면 이어서 한다. turn_only = 후진은 끝났고 회전만 남음
  int reg_seen_{0};                              // 저장 시도 중 V자를 본 횟수
  std::optional<vd::VDetection> reg_last_;       // 그중 마지막
  bool last_refined_{false};                     // 이번 도킹에서 도크 위치를 고쳐 저장했는가
  double last_refined_cm_{0.0};
  double last_refined_deg_{0.0};
  rclcpp::Service<vica_interfaces::srv::SaveHome>::SharedPtr set_srv_;
  bool undock_pending_{false};
  bool pending_turn_only_{false};
  double pending_remaining_deg_{0.0};
  bool resume_turn_wait_{false};
  bool holding_{false};
  std::string phase_;
  std::string last_action_;
  std::string last_result_;
  std::string last_reason_;
  std::string last_why_;
  double err_x_{0.0};
  double err_y_{0.0};
  double err_th_{0.0};
  long seq_{0};
  std::string register_reply_;
  bool register_ok_{false};
  std::optional<vd::Pose2> amcl_;
  double amcl_t_{0.0};
  PoseInit pose_init_{PoseInit::kNone};
  vd::Pose2 pose_target_;
  double pose_t0_{0.0};
  double pose_sent_t_{-1.0};
  int pose_far_{0};          // kForce: AMCL 이 답했지만 목표에서 먼 횟수
  std::string pose_result_;
  bool cancel_req_{false};   // 이번 일에 중지가 들어왔다
  double job_end_t_{-10.0};  // 마지막으로 일이 끝난 시각
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DockingNode>();
  rclcpp::executors::MultiThreadedExecutor ex(rclcpp::ExecutorOptions(), 2);
  ex.add_node(node);
  ex.spin();
  rclcpp::shutdown();
  return 0;
}

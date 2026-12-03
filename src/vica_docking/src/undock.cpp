#include "vica_docking/undock.hpp"

#include <algorithm>
#include <cmath>

#include "vica_docking/scan_zones.hpp"

namespace vica_docking
{

const char * phase_name(UndockPhase p)
{
  switch (p) {
    case UndockPhase::kWait: return "WAIT";
    case UndockPhase::kPrecheck: return "PRECHECK";
    case UndockPhase::kBack: return "BACK";
    case UndockPhase::kSettleBack: return "SETTLE_BACK";
    case UndockPhase::kTurn: return "TURN";
    case UndockPhase::kSettleTurn: return "SETTLE_TURN";
    case UndockPhase::kDone: return "DONE";
    case UndockPhase::kAbort: return "ABORT";
  }
  return "?";
}

UndockController::UndockController(UndockParams p, RobotGeometry g, VDetectorParams vp)
: p_(p), g_(g), det_(vp, g), turn_target_deg_(p.turn_deg), turn_sign_(p.turn_dir) {}

void UndockController::start(double now)
{
  t0_ = now;
}

void UndockController::start_turn_only(double now, double remaining_deg)
{
  t0_ = now;
  turn_target_deg_ = std::abs(remaining_deg);
  turn_sign_ = remaining_deg >= 0 ? p_.turn_dir : -p_.turn_dir;
  yaw_turn0_ = yaw_;
  hold_total_ = 0.0;
  if (turn_target_deg_ <= p_.turn_done_deg) {   // 이미 도크 반대쪽을 본다(10° 안)
    result_.success = true;
    phase_ = UndockPhase::kDone;
    return;
  }
  phase_ = UndockPhase::kTurn;
}

double UndockController::turn_remaining_deg() const
{
  if (abort_phase_ == UndockPhase::kSettleBack) {
    return p_.turn_deg;
  }
  if (abort_phase_ == UndockPhase::kTurn || abort_phase_ == UndockPhase::kSettleTurn) {
    const double left = turn_target_deg_ - deg(std::abs(yaw_ - yaw_turn0_));
    return turn_sign_ == p_.turn_dir ? left : -left;
  }
  return 0.0;
}

void UndockController::abort(Fail f, const std::string & why)
{
  if (finished()) {
    return;
  }
  result_.fail = f;
  result_.why = why;
  result_.success = false;
  abort_phase_ = phase_;
  phase_ = UndockPhase::kAbort;
}

void UndockController::on_ultrasonic(int index, double now, double range, double max_range)
{
  if (index < 0 || index > 3) {
    return;
  }
  const bool clear = !std::isfinite(range) || range >= max_range - 0.005;
  us_has_[index] = true;
  us_r_[index] = clear ? std::numeric_limits<double>::infinity() : range;
  us_t_[index] = now;
}

void UndockController::on_gyro(double now, double wz)
{
  if (has_imu_t_) {
    const double dt = now - imu_t_;
    if (dt > 0 && dt < 0.2) {
      yaw_ += wz * dt;
    }
  }
  imu_t_ = now;
  has_imu_t_ = true;
}

UndockController::UsMin UndockController::us_min(double now, bool all4) const
{
  UsMin m;
  m.fresh = true;
  const int n = all4 ? 4 : 2;
  for (int i = 0; i < n; ++i) {
    if (!us_has_[i] || now - us_t_[i] > p_.us_fresh_s) {
      m.fresh = false;
    } else {
      m.d = m.d ? std::min(*m.d, us_r_[i]) : us_r_[i];
    }
  }
  return m;
}

void UndockController::on_scan(
  double now, const std::vector<float> & ranges, double amin, double inc, double range_min)
{
  if (finished()) {
    return;
  }
  ++scans_;
  const auto det = det_.detect(ranges, amin, inc, range_min);
  bool take = false;
  DockPose pz;
  if (det) {
    pz = pose_in_dock(*det);
    // 11-24 실기: 도크가 딸려 오다 풀리는 순간 검출 한 장이 37.6 → 183.8 cm(좌우 +37.9 cm·방향 +58.5°)로 튀어
    // 후진이 28 cm 에서 끝났고, 도크 바로 앞에서 회전하려다 막혔다. 축에서 크게 벗어났거나 직전 값에서 갑자기 뛴
    // 검출은 버린다. 버린 값이 5번 연속 서로 같으면(처음 값이 틀렸거나 도크가 정말 옮겨졌다) 그 값으로 다시 잡는다.
    const bool off_axis = std::abs(pz.y) > p_.max_y || std::abs(pz.th) > rad(p_.max_th_deg);
    const bool jumped = has_x_ && std::abs(pz.x - x_) > p_.jump_m + p_.jump_rate * (now - x_t_);
    if (!off_axis && !jumped) {
      take = true;
      has_alt_ = false;
      alt_streak_ = 0;
    } else {
      if (!off_axis) {
        const bool same = has_alt_ && std::abs(pz.x - alt_x_) < 0.02;
        alt_streak_ = same ? alt_streak_ + 1 : 1;
        alt_x_ = pz.x;
        has_alt_ = true;
        if (alt_streak_ >= p_.reanchor_scans) {
          take = true;
          has_alt_ = false;
          alt_streak_ = 0;
        }
      }
      if (!take) {
        ++rejected_;
      }
    }
  }
  if (take) {
    x_ = pz.x;
    th_ = pz.th;
    x_t_ = now;
    has_x_ = true;
    ++x_seq_;
    if (phase_ == UndockPhase::kWait) {
      const bool ok = has_streak_ref_ && std::abs(pz.x - streak_ref_) < 0.01;
      streak_ = ok ? streak_ + 1 : 1;
      streak_ref_ = pz.x;
      has_streak_ref_ = true;
    }
  }
  const SweepCount sc = count_sweep(g_, ranges, amin, inc, p_.sweep_r, p_.slow_r);
  sweep_hits_ = sc.stop_hits;
  slow_hits_ = sc.slow_hits;
}

bool UndockController::set_hold(double now, const std::string & why, bool clear_ok)
{
  // 막혔으면 멈춘다. 풀릴 때는 clear_ok(여유까지 확보)가 release_s 동안 이어져야 다시 간다
  // (11-18 6회차: 0.25 m 에서 멈추고 0.26 m 에서 바로 다시 돌아 멈췄다 돌았다를 반복했다).
  if (!why.empty()) {
    has_clear_since_ = false;
    if (!has_hold_) {
      has_hold_ = true;
      hold_since_ = now;
    }
    hold_reason_ = why;
  } else if (!has_hold_) {
    return false;
  } else if (!clear_ok) {
    has_clear_since_ = false;
  } else {
    if (!has_clear_since_) {
      has_clear_since_ = true;
      clear_since_ = now;
    }
    if (now - clear_since_ >= p_.release_s) {
      hold_total_ += now - hold_since_;
      has_hold_ = false;
      hold_reason_.clear();
      has_clear_since_ = false;
      return false;
    }
  }
  if (now - hold_since_ > p_.wait_timeout) {
    abort(Fail::kBlocked, "기다려도 안 풀림: " + hold_reason_);
  }
  return true;
}

Cmd UndockController::on_timer(double now)
{
  if (finished()) {
    return {};
  }
  if (now - t0_ > p_.max_time) {
    abort(Fail::kTimeout, "시간 초과");
    return {};
  }
  const UsMin rear = us_min(now, false);
  double v = 0.0, w = 0.0;
  if (phase_ == UndockPhase::kWait) {
    if (streak_ >= 5 && rear.fresh) {
      x_start_ = x_;
      result_.start_x = x_;
      phase_ = UndockPhase::kPrecheck;
    } else if (now - t0_ > p_.find_timeout) {
      abort(
        streak_ >= 5 ? Fail::kSensor : Fail::kNotFound,
        streak_ >= 5 ? "뒤 초음파 값이 안 들어옴" : "V자를 5회 연속으로 찾지 못함");
      return {};
    }
  } else if (phase_ == UndockPhase::kPrecheck) {
    std::string why;
    if (!rear.fresh) {
      why = "뒤 초음파 값이 안 들어옴";
    } else if (rear.d && *rear.d < p_.clear_pre) {
      why = "출발 전 뒤에 물체";
    }
    const bool ok = rear.fresh && (!rear.d || *rear.d >= p_.clear_pre);
    if (!set_hold(now, why, ok) && !finished()) {
      phase_ = UndockPhase::kBack;
      x_start_ = x_;
      back_ = std::max(0.0, g_.bumper_x + p_.until_cm / 100.0 - x_);
    }
  } else if (phase_ == UndockPhase::kBack) {
    const double traveled = has_x_ ? x_ - x_start_ : 0.0;
    const double remain = back_ - traveled;
    if (x_seq_ != end_seq_) {   // 새로 받은 값마다 한 번 센다(타이머 20 Hz, 스캔 ≈10 Hz)
      end_seq_ = x_seq_;
      end_hits_ = remain <= p_.lead_back ? end_hits_ + 1 : 0;
    }
    if (end_hits_ >= p_.end_scans) {
      phase_ = UndockPhase::kSettleBack;
      back_stop_x_ = x_;
      settle_until_ = now + 1.0;
      settle_x_.clear();
    } else {
      std::string why;
      const bool seen = now - x_t_ <= 0.4;
      if (!seen) {
        why = "V자(거리 기준)를 못 봄";
      } else if (!rear.fresh) {
        why = "뒤 초음파 값이 안 들어옴";
      } else if (rear.d && *rear.d < remain + p_.stop_margin) {
        why = "뒤에 물체";
      }
      const bool ok = seen && rear.fresh &&
        (!rear.d || *rear.d >= remain + p_.stop_margin + p_.release_gap);
      if (!set_hold(now, why, ok) && !finished()) {
        v = -p_.v_back;
        // 후진 중 방향 유지(V자 축 기준)
        w = std::abs(th_) < rad(0.5) ? 0.0 : std::clamp(-1.0 * th_, -0.15, 0.15);
      }
    }
  } else if (phase_ == UndockPhase::kSettleBack) {
    if (has_x_ && now - x_t_ < 0.2) {
      settle_x_.push_back(x_);
    }
    if (now >= settle_until_ && !settle_x_.empty()) {
      double s = 0.0;
      for (double xv : settle_x_) {
        s += xv;
      }
      const double fx = s / static_cast<double>(settle_x_.size());
      result_.back_cm = (fx - x_start_) * 100.0;
      result_.back_overshoot_cm = (fx - back_stop_x_) * 100.0;
      if (p_.turn_deg <= 0) {
        result_.hold_s = hold_total_;
        result_.success = true;
        phase_ = UndockPhase::kDone;
        return {};
      }
      phase_ = UndockPhase::kTurn;
      yaw_turn0_ = yaw_;
      hold_total_ = 0.0;
    }
  } else if (phase_ == UndockPhase::kTurn) {
    const double turned = std::abs(yaw_ - yaw_turn0_);
    // 정지 앞당김은 지금 회전 속도에 비례(0.30 rad/s 에서 5.4°)
    const double lead = p_.lead_turn_deg * (w_now_ > 0 ? w_now_ / p_.w_turn : 1.0);
    if (turned >= rad(turn_target_deg_ - lead)) {
      phase_ = UndockPhase::kSettleTurn;
      turn_stop_deg_ = deg(turned);
      settle_until_ = now + 1.0;
    } else {
      const UsMin all = us_min(now, true);   // 뒤 2 + 뒷바퀴 옆 2(신선도·천천히 판정)
      const UsMin rear_m = us_min(now, false);   // 뒤 2
      std::optional<double> side_d;              // 뒷바퀴 옆 2
      for (int i = kSideRight; i <= kSideLeft; ++i) {
        if (us_has_[i]) {
          side_d = side_d ? std::min(*side_d, us_r_[i]) : us_r_[i];
        }
      }
      const bool rear_near = rear_m.d && *rear_m.d < p_.turn_stop_rear;
      const bool side_near = side_d && *side_d < p_.turn_stop_side;
      const bool gyro_ok = now - (has_imu_t_ ? imu_t_ : 0.0) <= 0.3;
      std::string why;
      if (!gyro_ok) {
        why = "자이로 값이 안 들어옴";
      } else if (!all.fresh) {
        why = "초음파(뒤·옆뒤) 값이 안 들어옴";
      } else if (rear_near) {
        why = "회전 중 뒤 초음파에 가까운 물체";
      } else if (side_near) {
        why = "회전 중 옆 초음파에 가까운 물체";
      } else if (sweep_hits_ >= 3) {
        why = "회전 반경 안에 라이다 점";
      }
      const bool ok = gyro_ok && all.fresh && (!rear_m.d || *rear_m.d >= p_.turn_resume_rear) &&
        (!side_d || *side_d >= p_.turn_resume_side) && sweep_hits_ < 3;
      if (!set_hold(now, why, ok) && !finished()) {
        // 가까운 것이 있으면 천천히(초음파 갱신 한 번 사이 손잡이 끝 이동 9 → 3.5 cm)
        const bool slow = (all.d && *all.d < p_.slow_dist) || slow_hits_ >= 3;
        w_now_ = slow ? p_.w_turn_slow : p_.w_turn;
        w = static_cast<double>(turn_sign_) * w_now_;
      } else {
        w_now_ = 0.0;
      }
    }
  } else if (phase_ == UndockPhase::kSettleTurn) {
    if (now >= settle_until_) {
      result_.turned_deg = deg(std::abs(yaw_ - yaw_turn0_));
      result_.hold_s = hold_total_;
      result_.success = true;
      phase_ = UndockPhase::kDone;
      return {};
    }
  }
  if (finished()) {
    return {};
  }
  // 안 움직임 검사: 명령을 2 s 넘게 냈는데 V자 거리 1 cm·자이로 2° 도 안 변하면 끝낸다
  const bool moving_cmd = std::abs(v) > 1e-3 || std::abs(w) > 1e-3;
  if (moving_cmd) {
    if (!has_move_ref_) {
      has_move_ref_ = true;
      move_t_ = now;
      move_x_ = x_;
      move_yaw_ = yaw_;
    } else if (now - move_t_ > 2.0) {
      const double dx = std::abs(v) > 1e-3 ? std::abs(x_ - move_x_) : 1.0;
      const double dyaw = (std::abs(w) > 1e-3 && std::abs(v) <= 1e-3) ?
        std::abs(yaw_ - move_yaw_) : 1.0;
      if ((dx < 0.01 && dyaw > 0.5) || (dyaw < rad(2.0) && dx > 0.5)) {
        abort(Fail::kNoMotion, "명령을 2 s 냈는데 로봇이 안 움직임");
        return {};
      }
      move_t_ = now;
      move_x_ = x_;
      move_yaw_ = yaw_;
    }
  } else {
    has_move_ref_ = false;
  }
  return {v, w};
}

}  // namespace vica_docking

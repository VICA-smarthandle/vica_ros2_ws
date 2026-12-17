// 파이썬 판 시험 test_can_reconnect.py · test_knob_cycle_stamp.py 를 옮겼다.
//
// 재연결 경로: 재개방이 실패하면 버스 핸들을 남기지 않아야 같은 사이클의 recv·send 가
// 노드를 죽이지 않는다. 닫힌 socketcan 소켓은 python-can 에서 ValueError
// ('file descriptor cannot be a negative integer (-1)')를 던지는데, C++ 판은 같은 글자의
// CanFailure 로 낸다. `ip link set can1 down` 으로는 재현되지 않는다(인터페이스가 있으면
// bind 가 성공한다). 재개방이 실패하는 것은 인터페이스가 사라졌을 때다.
#include <gtest/gtest.h>

#include <deque>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mdrobot_can_control_cpp/motor_core.hpp"

using mdrobot::CanFailure;
using mdrobot::Core;
using mdrobot::Frame;
using mdrobot::sec_to_ns;

namespace
{
constexpr int64_t T0 = 1000000000;
const int64_t RETRY_NS = sec_to_ns(1.0);
const int64_t CMD_TIMEOUT_NS = sec_to_ns(0.5);
const int64_t KNOB_TIMEOUT_NS = sec_to_ns(0.8);
constexpr const char * kClosed = "file descriptor cannot be a negative integer (-1)";

enum class Reopen { kFail, kDeadDriver, kHealthy };

// FakeReconnectNode + ClosedBus + monkeypatch 된 can.interface.Bus 자리.
struct Harness
{
  std::unique_ptr<Core> core;
  bool bus_present = true;  // self.bus is not None
  bool bus_closed = false;  // ClosedBus.shutdown() 뒤
  bool dead_driver = false;  // 열렸지만 송신마다 거부하는 버스
  Reopen reopen = Reopen::kHealthy;
  std::string reopen_error = "[Errno 19] No such device";
  std::deque<Frame> rx;
  std::vector<Frame> sent;
  std::vector<std::pair<std::string, std::string>> lines;

  explicit Harness(bool link_failed = true)
  {
    mdrobot::Params p;
    p.max_rpm = 1000;
    core = std::make_unique<Core>(p);
    core->now_fn = []() {return T0 + RETRY_NS;};
    if (link_failed) {
      core->can_link.record_error("gone", T0);
    }
    auto & io = core->io;
    io.has_bus = [this]() {return bus_present;};
    io.recv_nowait = [this]() -> std::optional<Frame> {
        if (bus_closed) {
          throw CanFailure(kClosed);
        }
        if (rx.empty()) {
          return std::nullopt;
        }
        Frame f = rx.front();
        rx.pop_front();
        return f;
      };
    io.send = [this](const Frame & f) {
        if (bus_closed) {
          throw CanFailure(kClosed);
        }
        if (dead_driver) {
          throw CanFailure("Network is down");
        }
        sent.push_back(f);
      };
    io.reopen = [this]() {
        bus_present = false;  // old_bus, self.bus = self.bus, None
        if (reopen == Reopen::kFail) {
          throw CanFailure(reopen_error);
        }
        bus_present = true;
        bus_closed = false;
        dead_driver = reopen == Reopen::kDeadDriver;
      };
    io.publish_can_ok = [](bool) {};
    io.log_info = [this](const std::string & s) {lines.emplace_back("info", s);};
    io.log_error = [this](const std::string & s) {lines.emplace_back("error", s);};
  }

  void reconnect() {core->try_reconnect_can(T0 + RETRY_NS);}
};

Frame knob_frame(uint8_t knob1, uint8_t knob2)
{
  Frame f;
  f.id = 0x701;
  f.dlc = 8;
  f.data = {0xF1, 0x00, 0x68, 0x08, 0x01, 0x03, knob1, knob2};
  return f;
}
}  // namespace

// ---------------------------------------------------------------- test_can_reconnect.py

TEST(CanReconnect, failed_reopen_leaves_no_bus_handle)
{
  Harness h;
  h.reopen = Reopen::kFail;
  h.reconnect();
  EXPECT_FALSE(h.bus_present);
  EXPECT_FALSE(h.core->can_link.is_ok());
}

TEST(CanReconnect, drain_survives_after_failed_reopen)
{
  Harness h;
  h.reopen = Reopen::kFail;
  h.reconnect();
  EXPECT_NO_THROW(h.core->drain_can_rx(T0 + RETRY_NS));
  EXPECT_FALSE(h.core->can_link.is_ok());
}

TEST(CanReconnect, send_survives_after_failed_reopen)
{
  Harness h;
  h.reopen = Reopen::kFail;
  h.reconnect();
  EXPECT_NO_THROW(h.core->send_vel_cmd(0, 0, mdrobot::RET_TYPE_NONE));
  EXPECT_FALSE(h.core->can_link.is_ok());
  EXPECT_TRUE(h.sent.empty());
}

TEST(CanReconnect, reopen_failing_with_valueerror_is_handled)
{
  Harness h;
  h.reopen = Reopen::kFail;
  h.reopen_error = kClosed;
  h.reconnect();
  EXPECT_FALSE(h.bus_present);
  EXPECT_FALSE(h.core->can_link.is_ok());
  EXPECT_EQ(*h.core->can_link.last_error, kClosed);
}

// 버스는 열렸지만 프로브 송신이 실패하면 링크는 여전히 비정상이다. socketcan 은 상대가 없어도
// bind 에 성공한다. 프로브 예외를 삼키면 /motor/can_ok 가 거짓으로 true 가 된다.
TEST(CanReconnect, probe_failure_keeps_link_failed)
{
  Harness h;
  h.reopen = Reopen::kDeadDriver;
  h.reconnect();
  EXPECT_FALSE(h.core->can_link.is_ok());
}

TEST(CanReconnect, successful_reopen_restores_link)
{
  Harness h;
  h.reopen = Reopen::kHealthy;
  h.reconnect();
  EXPECT_TRUE(h.core->can_link.is_ok());
  bool recovered = false;
  for (const auto & line : h.lines) {
    recovered = recovered || line.second.find("[CAN RECOVERED]") != std::string::npos;
  }
  EXPECT_TRUE(recovered);
  // 재개방 뒤 monitor ON 프로브를 한 번 보낸다.
  ASSERT_EQ(h.sent.size(), 1u);
  EXPECT_EQ(h.sent[0].data[0], mdrobot::PID_COMMAND);
  EXPECT_EQ(h.sent[0].data[1], mdrobot::CMD_PNT_IO_MON_ON);
}

TEST(CanReconnect, closed_handle_never_escapes_on_recv)
{
  Harness h;
  h.bus_closed = true;
  EXPECT_NO_THROW(h.core->drain_can_rx(T0));
  EXPECT_FALSE(h.core->can_link.is_ok());
}

TEST(CanReconnect, closed_handle_never_escapes_on_send)
{
  Harness h;
  h.bus_closed = true;
  EXPECT_NO_THROW(h.core->send_vel_cmd(0, 0, mdrobot::RET_TYPE_NONE));
  EXPECT_FALSE(h.core->can_link.is_ok());
}

// 원본에는 없던 확인: 건강한 링크에서 닫힌 핸들을 만나면 그 자리에서 실패로 바뀐다.
TEST(CanReconnect, closed_handle_turns_healthy_link_into_failed)
{
  Harness h(/*link_failed=*/false);
  ASSERT_TRUE(h.core->can_link.is_ok());
  h.bus_closed = true;
  h.core->drain_can_rx(T0);
  EXPECT_FALSE(h.core->can_link.is_ok());
  EXPECT_EQ(*h.core->can_link.last_error, kClosed);
}

// ---------------------------------------------------------------- test_knob_cycle_stamp.py
// control_loop 은 판정 기준 시각 now 를 먼저 잡고 drain 한다. drain 이 더 나중 시각을 찍으면
// 방금 받은 knob 이 음수 age 로 stale 판정되어 매 사이클 출력이 0 으로 떨어진다.

TEST(KnobCycleStamp, drain_stamps_knob_with_the_injected_cycle_instant)
{
  Harness h(/*link_failed=*/false);
  h.rx.push_back(knob_frame(48, 48));
  h.core->drain_can_rx(T0);
  EXPECT_EQ(h.core->knob1, 48);
  EXPECT_EQ(h.core->last_knob_ns, T0);
}

TEST(KnobCycleStamp, knob_read_in_this_cycle_is_not_judged_time_reversed)
{
  Harness h(/*link_failed=*/false);
  h.rx.push_back(knob_frame(48, 48));
  const int64_t now = T0;
  h.core->drain_can_rx(now);
  const double ratio = mdrobot::motor_speed_ratio(
    now, h.core->last_knob_ns, h.core->knob1, now, CMD_TIMEOUT_NS, KNOB_TIMEOUT_NS, 5);
  EXPECT_EQ(ratio, 48 / 100.0);
}

TEST(KnobCycleStamp, drain_without_knob_frame_keeps_previous_stamp)
{
  Harness h(/*link_failed=*/false);
  h.core->last_knob_ns = T0;
  h.core->drain_can_rx(T0 + sec_to_ns(1.0));
  EXPECT_EQ(h.core->last_knob_ns, T0);
}

// ---------------------------------------------------------------- 시험용 ignore_knob(2026-11-02 바퀴 점검)

namespace
{
// 마지막으로 보낸 CF 명령의 MOT1 rpm(int16 LE).
int16_t last_rpm_mot1(const std::vector<Frame> & sent)
{
  for (auto it = sent.rbegin(); it != sent.rend(); ++it) {
    if (it->data[0] == 0xCF) {
      return static_cast<int16_t>(it->data[2] | (it->data[3] << 8));
    }
  }
  return 0;
}
}  // namespace

TEST(IgnoreKnob, knob_zero_stops_by_default)
{
  Harness h(/*link_failed=*/false);
  h.rx.push_back(knob_frame(0, 0));
  h.core->on_cmd(0.3, 0.0);
  h.core->control_loop();
  EXPECT_EQ(last_rpm_mot1(h.sent), 0);
}

TEST(IgnoreKnob, knob_zero_or_missing_is_ignored)
{
  for (const bool send_knob : {true, false}) {
    Harness h(/*link_failed=*/false);
    h.core->p.ignore_knob = true;
    if (send_knob) {
      h.rx.push_back(knob_frame(0, 0));
    }
    h.core->on_cmd(0.3, 0.0);
    h.core->control_loop();
    // 0.3 m/s / (2π·0.065) × 60 = 44.07 → 44 rpm
    EXPECT_EQ(last_rpm_mot1(h.sent), 44) << "send_knob=" << send_knob;
  }
}

TEST(IgnoreKnob, stale_cmd_still_stops)
{
  Harness h(/*link_failed=*/false);
  h.core->p.ignore_knob = true;
  h.core->on_cmd(0.3, 0.0);
  const int64_t later = T0 + RETRY_NS + sec_to_ns(1.0);
  h.core->now_fn = [later]() {return later;};
  h.core->control_loop();
  EXPECT_EQ(last_rpm_mot1(h.sent), 0);
}

TEST(IgnoreKnob, ratio_function)
{
  EXPECT_EQ(mdrobot::motor_speed_ratio_ignoring_knob(T0, T0, CMD_TIMEOUT_NS), 1.0);
  EXPECT_EQ(mdrobot::motor_speed_ratio_ignoring_knob(std::nullopt, T0, CMD_TIMEOUT_NS), 0.0);
  EXPECT_EQ(mdrobot::motor_speed_ratio_ignoring_knob(T0, T0 + CMD_TIMEOUT_NS + 1, CMD_TIMEOUT_NS), 0.0);
}

// ---------------------------------------------------------------- 상태 줄(로그) 간격

namespace
{
// 30 Hz 로 seconds 초 돌리며 찍힌 상태 줄 수를 센다. cmd 는 매 주기 새로 들어온다.
size_t status_lines(Harness & h, int64_t & t, double seconds, double linear_x)
{
  const size_t before = h.lines.size();
  const int64_t step = sec_to_ns(1.0 / 30.0);
  for (const int64_t end = t + sec_to_ns(seconds); t < end; t += step) {
    h.core->now_fn = [now = t]() {return now;};
    h.rx.push_back(knob_frame(100, 0));
    h.core->on_cmd(linear_x, 0.0);
    h.core->control_loop();
  }
  return h.lines.size() - before;
}
}  // namespace

TEST(StatusLine, quiet_when_standing_once_a_second_when_driving)
{
  Harness h(/*link_failed=*/false);
  int64_t t = T0 + RETRY_NS;
  const size_t standing = status_lines(h, t, 60.0, 0.0);
  EXPECT_GE(standing, 5u);
  EXPECT_LE(standing, 7u);  // 예전: 약 270 줄
  const size_t driving = status_lines(h, t, 10.0, 0.3);
  EXPECT_GE(driving, 9u);
  EXPECT_LE(driving, 11u);  // 예전: 약 45 줄
}

TEST(StatusLine, start_and_stop_are_logged_at_once)
{
  Harness h(/*link_failed=*/false);
  int64_t t = T0 + RETRY_NS;
  status_lines(h, t, 5.0, 0.0);
  EXPECT_EQ(status_lines(h, t, 0.1, 0.3), 1u);
  status_lines(h, t, 5.5, 0.3);
  EXPECT_EQ(status_lines(h, t, 0.25, 0.0), 1u);
}

TEST(StatusLine, command_blocked_by_knob_is_still_visible)
{
  // "명령은 오는데 안 움직인다"를 로그로 볼 수 있어야 한다: 줄(knob)이 0 이어도 1초에 한 번.
  Harness h(/*link_failed=*/false);
  int64_t t = T0 + RETRY_NS;
  const size_t before = h.lines.size();
  for (int i = 0; i < 300; ++i, t += sec_to_ns(1.0 / 30.0)) {
    h.core->now_fn = [now = t]() {return now;};
    h.rx.push_back(knob_frame(0, 0));
    h.core->on_cmd(0.3, 0.0);
    h.core->control_loop();
  }
  EXPECT_EQ(last_rpm_mot1(h.sent), 0);
  EXPECT_GE(h.lines.size() - before, 9u);
}

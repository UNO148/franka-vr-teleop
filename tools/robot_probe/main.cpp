// Read-only diagnostic. Never starts a control loop, recovers errors or homes the hand.
//   franka_read_state <C2-IP>                  one state snapshot as JSON
//   franka_read_state <C2-IP> --latency <sec>  passive 1 kHz state-stream quality test
#include <franka/robot.h>
#include <franka/gripper.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <iomanip>
#include <string>
#include <vector>

template <typename T> void array(const T& values) {
  std::cout << '[';
  bool first = true;
  for (const auto value : values) {
    if (!first) std::cout << ',';
    std::cout << value;
    first = false;
  }
  std::cout << ']';
}

// Robot state packets arrive every 1 ms. Gaps in RobotState::time show packets this PC
// missed or received late; host-side receive intervals show scheduling jitter.
int latency(franka::Robot& robot, double seconds) {
  using clock = std::chrono::steady_clock;
  auto previous = robot.readOnce();
  auto previous_host = clock::now();
  const auto end = previous_host + std::chrono::duration<double>(seconds);
  std::vector<double> host_ms;
  uint64_t packets = 0, missed = 0, max_gap = 0;
  while (clock::now() < end) {
    const auto state = robot.readOnce();
    const auto now = clock::now();
    const uint64_t gap = state.time.toMSec() - previous.time.toMSec();
    if (gap > 1) missed += gap - 1;
    max_gap = std::max(max_gap, gap);
    host_ms.push_back(std::chrono::duration<double, std::milli>(now - previous_host).count());
    previous = state;
    previous_host = now;
    ++packets;
  }
  if (host_ms.empty()) { std::cerr << "no packets\n"; return 1; }
  std::sort(host_ms.begin(), host_ms.end());
  auto pct = [&](double p) { return host_ms[std::min(host_ms.size() - 1, size_t(p * host_ms.size()))]; };
  const size_t over2 = host_ms.end() - std::upper_bound(host_ms.begin(), host_ms.end(), 2.0);
  const double loss = 100.0 * missed / double(packets + missed);
  std::cout << std::fixed << std::setprecision(4)
            << "{\"packets\":" << packets << ",\"missed\":" << missed << ",\"loss_percent\":" << loss
            << ",\"max_robot_time_gap_ms\":" << max_gap
            << ",\"host_interval_ms\":{\"p50\":" << pct(0.5) << ",\"p99\":" << pct(0.99)
            << ",\"p999\":" << pct(0.999) << ",\"max\":" << host_ms.back()
            << ",\"over_2ms\":" << over2 << "}}\n";
  // libfranka aborts control when too many consecutive packets are lost; any multi-ms gap is a red flag.
  const bool ok = loss < 0.1 && max_gap <= 3 && host_ms.back() < 5.0;
  std::cout << (ok ? "RESULT OK: passive state stream passed; command delivery is not tested\n"
                   : "RESULT WARN: jitter/loss too high for reliable 1 kHz control\n");
  return ok ? 0 : 3;
}

int main(int argc, char** argv) {
  if (argc != 2 && !(argc == 4 && std::string(argv[2]) == "--latency")) {
    std::cerr << "Usage: franka_read_state <C2-IP> [--latency <seconds>]\n";
    return 2;
  }
  try {
    // Read-only calls do not need realtime scheduling.
    franka::Robot robot(argv[1], franka::RealtimeConfig::kIgnore);
    if (argc == 4) {
      const double seconds = std::stod(argv[3]);
      if (!(seconds > 0 && seconds <= 600)) { std::cerr << "seconds must be in (0, 600]\n"; return 2; }
      return latency(robot, seconds);
    }
    const auto state = robot.readOnce();
    franka::Gripper gripper(argv[1]);
    const auto hand = gripper.readOnce();
    std::cout << std::setprecision(12) << "{\"server_version\":" << robot.serverVersion()
              << ",\"robot_mode\":" << static_cast<int>(state.robot_mode) << ",\"q\":";
    array(state.q);
    std::cout << ",\"O_T_EE_column_major\":"; array(state.O_T_EE);
    std::cout << ",\"F_T_EE_column_major\":"; array(state.F_T_EE);
    std::cout << ",\"gripper_width\":" << hand.width
              << ",\"gripper_max_width\":" << hand.max_width << "}\n";
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}

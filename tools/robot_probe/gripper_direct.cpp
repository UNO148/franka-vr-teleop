// Direct libfranka gripper diagnostic; never commands the arm or homes the hand.
#include <franka/gripper.h>
#include <chrono>
#include <cmath>
#include <csignal>
#include <future>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
volatile std::sig_atomic_t interrupted = 0;
void signalHandler(int) { interrupted = 1; }
using Clock = std::chrono::steady_clock;
double ms(Clock::time_point begin, Clock::time_point end) {
  return std::chrono::duration<double, std::milli>(end - begin).count();
}
}
int main(int argc, char** argv) {
  if (argc == 2 && std::string(argv[1]) == "--help") {
    std::cout << "Usage: franka_gripper_direct IP [move|grasp WIDTH_METRES]\n"
                 "IP only reads state. move/grasp ACTUATES the gripper once.\n"
                 "Stop the ROS gripper driver first. Fixed speed=0.1 m/s, grasp force=20N.\n";
    return 0;
  }
  try {
    if (argc != 2 && argc != 4) throw std::invalid_argument("Use --help");
    std::string mode = argc == 4 ? argv[2] : "read";
    double width = 0;
    if (argc == 4) {
      size_t used = 0;
      width = std::stod(argv[3], &used);
      if (used != std::string(argv[3]).size() || !std::isfinite(width) || width < 0 || width > .08 ||
          (mode != "move" && mode != "grasp")) throw std::invalid_argument("Invalid mode/width");
    }
    franka::Gripper gripper(argv[1]);
    auto state = gripper.readOnce();
    std::cout << std::fixed << std::setprecision(3)
              << "initial_width_mm=" << state.width * 1000
              << " max_width_mm=" << state.max_width * 1000 << std::endl;
    if (mode == "read") return 0;
    if (width > state.max_width) throw std::invalid_argument("Target exceeds calibrated width");
    if (std::abs(width-state.width) < .0005)
      throw std::invalid_argument("Target is within 0.5mm of current width; choose a different target");
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);
    const double initial_width = state.width;
    Clock::time_point call_start{}, call_end{};
    // One command writer and one state reader, as in the Franka ROS driver.
    std::promise<void> started;
    auto ready = started.get_future();
    auto result = std::async(std::launch::async, [&]() {
      call_start = Clock::now();
      started.set_value();
      const bool ok = mode == "move" ? gripper.move(width, .1)
                                      : gripper.grasp(width, .1, 20., .005, .08);
      call_end = Clock::now();
      return ok;
    });
    ready.get();
    bool observed = false;
    try {
      while (result.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
        if (interrupted || Clock::now()-call_start > std::chrono::seconds(10)) {
          throw std::runtime_error("Interrupted/10s deadline: requesting stop");
        }
        state = gripper.readOnce();
        if (!observed && std::abs(state.width-initial_width) >= .0005) {
          observed = true;
          std::cout << "call_to_first_observed_motion_ms=" << ms(call_start, Clock::now())
                    << " (width change >=0.5mm)" << std::endl;
        }
      }
      const bool ok = result.get();
      std::cout << "command_success=" << ok << " call_to_return_ms=" << ms(call_start, call_end)
                << " motion_observed=" << observed << std::endl;
      return ok ? 0 : 2;
    } catch (...) {
      try { gripper.stop(); } catch (...) {}
      if (result.valid()) { try { result.get(); } catch (...) {} }
      throw;
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}

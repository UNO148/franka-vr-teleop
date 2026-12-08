#include <arpa/inet.h>
#include <franka/control_tools.h>
#include <franka/rate_limiting.h>
#include <franka/robot.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <csignal>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>

#include "motion.hpp"
using namespace direct;
namespace {
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int) { interrupted = 1; }
struct Snapshot {
  Joints q{};
  double stamp = 0;
};
struct Goal {
  Joints q{};
  double stamp = 0;
  bool engaged = false;
};
struct Shared {
  std::mutex state_mutex, goal_mutex;
  Snapshot state;
  Goal goal;
  std::atomic<bool> done{false}, failure{false}, rt_fault{false};
};
struct Socket {
  int fd = -1;
  explicit Socket(int port) {
    fd = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
    if (fd < 0) throw std::runtime_error("socket failed");
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr))) {
      close(fd);
      throw std::runtime_error("UDP port already in use");
    }
  }
  ~Socket() {
    if (fd >= 0) close(fd);
  }
};
void worker(Shared& shared, Kinematics& kin, Socket& socket) {
  try {
    sockaddr_in destination{};
    destination.sin_family = AF_INET;
    destination.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    destination.sin_port = htons(5560);
    uint64_t last_sequence = 0, feedback_sequence = 0;
    bool seen = false, released = false;
    Command command{};
    bool have_command = false;
    std::string previous_reason;
    while (!shared.done) {
      auto start = std::chrono::steady_clock::now();
      Snapshot state;
      {
        std::lock_guard<std::mutex> lock(shared.state_mutex);
        state = shared.state;
      }
      bool malformed = false;
      for (int count = 0; count < 64; ++count) {
        std::array<unsigned char, sizeof(Command) + 1> buffer{};
        ssize_t bytes = recv(socket.fd, buffer.data(), buffer.size(), 0);
        if (bytes < 0) break;
        Command incoming{};
        if (bytes != sizeof(Command)) {
          malformed = true;
          continue;
        }
        std::memcpy(&incoming, buffer.data(), sizeof(incoming));
        if (incoming.engaged > 1 || !std::isfinite(incoming.stamp) ||
            incoming.stamp > now() || now() - incoming.stamp > .2 ||
            (seen && incoming.sequence <= last_sequence) ||
            !validPose(incoming.pose)) {
          malformed = true;
          continue;
        }
        command = incoming;
        last_sequence = incoming.sequence;
        seen = true;
        have_command = true;
      }
      // A packet may arrive after this iteration began: assess age after recv.
      const double check_time = now();
      const bool fresh = have_command && check_time - command.stamp >= 0 &&
                         check_time - command.stamp < .2 &&
                         check_time - state.stamp < .05;
      bool rt_stale = shared.rt_fault.exchange(false);
      bool fault = malformed || !fresh || rt_stale;
      std::string reason = malformed  ? "invalid_packet"
                           : !fresh   ? "stale_command_or_state"
                           : rt_stale ? "rt_goal_stale"
                                      : "";
      if (fault) released = false;
      if (!fault && !command.engaged) released = true;
      bool active = !fault && released && command.engaged;
      auto actual = kin.fk(state.q);
      if (!validPose(actual) || !kin.within(state.q)) {
        fault = true;
        active = false;
        released = false;
        reason = "actual_joint_or_pose_limit";
      }
      Joints target = state.q;
      if (active) {
        double dist = 0;
        for (int i = 0; i < 3; ++i)
          dist += std::pow(command.pose[i] - actual[i], 2);
        const double angle =
            Eigen::AngleAxisd(quat(command.pose) * quat(actual).conjugate())
                .angle();
        if (std::sqrt(dist) > .10 || angle > .55) {
          active = false;
          fault = true;
          released = false;
          reason = "tracking_error";
        } else if (!kin.solve(command.pose, state.q, target)) {
          active = false;
          fault = true;
          released = false;
          reason = "ik_failed_or_budget_exceeded";
        }
      }
      // A failed solve never leaves the old target active. RT sees a braking
      // request.
      {
        std::lock_guard<std::mutex> lock(shared.goal_mutex);
        shared.goal = {target, now(), active};
      }
      Feedback feedback{feedback_sequence++, state.stamp,
                        static_cast<uint8_t>(fault), actual, state.q};
      sendto(socket.fd, &feedback, sizeof(feedback), 0,
             reinterpret_cast<sockaddr*>(&destination), sizeof(destination));
      if (!fault)
        reason = active     ? "tracking"
                 : released ? "released"
                            : "waiting_for_release";
      if (reason != previous_reason) {
        std::cout << "direct status="
                  << (fault    ? "hold/fault"
                      : active ? "tracking"
                               : "released")
                  << " reason=" << reason << std::endl;
        previous_reason = reason;
      }
      std::this_thread::sleep_until(start + std::chrono::milliseconds(10));
    }
  } catch (const std::exception& e) {
    std::cerr << "Worker failed: " << e.what() << std::endl;
    shared.failure = true;
  }
}
std::string readFile(const std::string& path) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("Cannot read model file");
  return {std::istreambuf_iterator<char>(file), {}};
}
void selfTest(Kinematics& kin) {
  Joints outside_seed{1., 0, 0, -1.6, 0, 1.5, 0}, outside_solution{};
  auto outside_pose = kin.fk(outside_seed);
  if (std::abs(outside_pose[1]) <= .3)
    throw std::runtime_error("Test pose must be outside old workspace box");
  outside_pose[2] += .005;
  if (!kin.solve(outside_pose, outside_seed, outside_solution))
    throw std::runtime_error(
        "Model workspace rejected reachable target outside old box");
  Joints q{0, 0, 0, -1.6, 0, 1.5, 0}, goal{};
  auto target = kin.fk(q);
  target[0] += .02;
  if (!kin.solve(target, q, goal))
    throw std::runtime_error("IK self-test failed");
  auto solved = kin.fk(goal);
  double error = 0;
  for (int i = 0; i < 3; ++i) error += std::pow(solved[i] - target[i], 2);
  if (std::sqrt(error) > .0005)
    throw std::runtime_error("IK residual too large");
  Pose invalid = target;
  invalid[0] = 9;
  if (kin.solve(invalid, q, goal))
    throw std::runtime_error("Unreachable target accepted");
  for (int stage = 1; stage <= 3; ++stage) {
    Trajectory trajectory(stage);
    trajectory.reset(q);
    auto previous = q;
    Joints velocity{}, acceleration{};
    bool brake = false;
    for (int tick = 0; tick < 5000; ++tick) {
      auto target_q = q;
      target_q[0] += (tick < 350 ? .15 : -.1);
      if (tick >= 700) brake = true;
      auto next = trajectory.step(target_q, !brake);
      for (int i = 0; i < 7; ++i) {
        double v = (next[i] - previous[i]) / .001, a = (v - velocity[i]) / .001,
               j = (a - acceleration[i]) / .001;
        if (std::abs(v) > .3 * stage + 1e-6 ||
            std::abs(a) > .5 * stage + 1e-5 || std::abs(j) > 10. * stage + .02)
          throw std::runtime_error("Trajectory derivative bound violated");
        velocity[i] = v;
        acceleration[i] = a;
      }
      previous = next;
    }
    if (!trajectory.stopped()) throw std::runtime_error("Braking failed");
  }
  std::cout << "PASS: FR3 model FK/IK, unreachable rejection, 3-stage "
               "reversal/braking and derivative bounds\n";
}
}  // namespace
int main(int argc, char** argv) {
  try {
    std::string ip, model_file, export_file;
    bool simulate = false, enable = false, test = false, check = false;
    int stage = 1;
    double duration = 0;
    for (int i = 1; i < argc; ++i) {
      std::string a = argv[i];
      auto value = [&]() {
        if (++i >= argc) throw std::invalid_argument("Missing argument");
        return std::string(argv[i]);
      };
      if (a == "--robot-ip")
        ip = value();
      else if (a == "--model")
        model_file = value();
      else if (a == "--export-model") {
        export_file = value();
        check = true;
      } else if (a == "--simulate")
        simulate = true;
      else if (a == "--enable-robot")
        enable = true;
      else if (a == "--self-test")
        test = true;
      else if (a == "--check")
        check = true;
      else if (a == "--stage")
        stage = std::stoi(value());
      else if (a == "--duration")
        duration = std::stod(value());
      else if (a == "--help") {
        std::cout << "--check --robot-ip IP [--export-model PATH] | --simulate --model PATH "
                     "| --self-test --model PATH | --enable-robot --robot-ip "
                     "IP [--stage 1..3] [--duration seconds]\n";
        return 0;
      } else
        throw std::invalid_argument("Unknown argument: " + a);
    }
    if (stage < 1 || stage > 3 || !std::isfinite(duration) || duration < 0)
      throw std::invalid_argument("Invalid stage/duration");
    if ((simulate || test) && model_file.empty())
      throw std::invalid_argument("Offline mode requires --model");
    if (!simulate && !test && !check && !enable)
      throw std::invalid_argument("Real control requires --enable-robot");
    if (enable && (simulate || test || check))
      throw std::invalid_argument("Incompatible modes");
    if (!simulate && !test && ip.empty())
      throw std::invalid_argument("Robot connection requires --robot-ip");
    std::unique_ptr<franka::Robot> robot;
    std::string urdf;
    franka::RobotState initial{};
    if (simulate || test) {
      urdf = readFile(model_file);
      initial.q = {0, 0, 0, -1.6, 0, 1.5, 0};
      initial.q_d = initial.q;
    } else {
      robot =
          std::make_unique<franka::Robot>(ip, franka::RealtimeConfig::kEnforce);
      urdf = robot->getRobotModel();
      initial = robot->readOnce();
      if (!export_file.empty()) {
        std::ofstream f(export_file);
        if (!f) throw std::runtime_error("Cannot export model");
        f << urdf;
      }
    }
    Kinematics kin(urdf);
    if (test) {
      selfTest(kin);
      return 0;
    }
    auto initial_pose = kin.fk(initial.q);
    std::cout << "Flange XYZ: " << initial_pose[0] << ", " << initial_pose[1]
              << ", " << initial_pose[2] << "\n";
    if (!kin.within(initial.q) || !validPose(initial_pose))
      throw std::runtime_error("Initial pose outside direct-control limits");
    if (check) {
      std::cout
          << "PASS: read-only robot model/state check; no control started\n";
      return 0;
    }
    if (!simulate) {
      std::ifstream f("/sys/kernel/realtime");
      int rt = 0;
      f >> rt;
      if (rt != 1) throw std::runtime_error("PREEMPT_RT required");
    }
    Socket socket(5559);
    Shared shared;
    shared.state = {initial.q, now()};
    Trajectory trajectory(stage);
    trajectory.reset(initial.q_d, initial.dq_d, initial.ddq_d);
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::thread background(worker, std::ref(shared), std::ref(kin),
                           std::ref(socket));
    const double begin = now();
    bool initialized = false;
    Goal cached{};
    auto callback = [&](const franka::RobotState& state,
                        franka::Duration period) -> franka::JointPositions {
      const double t = now();
      if (!initialized) {
        trajectory.reset(state.q_d, state.dq_d, state.ddq_d);
        initialized = true;
      }
      // No model evaluation, networking, logging or blocking locks on this
      // thread.
      if (shared.state_mutex.try_lock()) {
        shared.state = {state.q, t};
        shared.state_mutex.unlock();
      }
      if (shared.goal_mutex.try_lock()) {
        cached = shared.goal;
        shared.goal_mutex.unlock();
      }
      bool stop = interrupted || shared.failure ||
                  (duration > 0 && t - begin >= duration);
      bool fresh = t - cached.stamp >= 0 && t - cached.stamp < .05;
      if (!fresh) shared.rt_fault = true;
      if (period.toSec() > .0015)
        throw std::runtime_error("Missed FCI cycle; restart after inspection");
      auto q = trajectory.step(cached.q, !stop && fresh && cached.engaged);
      if (!kin.within(q))
        throw std::runtime_error("Generated position exceeds joint margin");
      auto command = franka::JointPositions(q);
      if (stop && trajectory.stopped()) return franka::MotionFinished(command);
      return command;
    };
    try {
      if (simulate) {
        auto next = std::chrono::steady_clock::now();
        auto state = initial;
        double max_motion = 0;
        while (true) {
          auto command = callback(state, franka::Duration(1));
          state.q = state.q_d = command.q;
          for (int i = 0; i < 7; ++i)
            max_motion =
                std::max(max_motion, std::abs(state.q[i] - initial.q[i]));
          if (command.motion_finished) break;
          next += std::chrono::milliseconds(1);
          std::this_thread::sleep_until(next);
        }
        std::cout << "Simulation max_joint_motion=" << max_motion << std::endl;
      } else {
        robot->control(callback, franka::ControllerMode::kJointImpedance, false,
                       franka::kMaxCutoffFrequency);
      }
    } catch (...) {
      shared.done = true;
      background.join();
      throw;
    }
    shared.done = true;
    background.join();
    std::cout << "Direct controller stopped.\n";
    return shared.failure ? 1 : 0;
  } catch (const std::exception& e) {
    std::cerr << "ERROR: " << e.what() << std::endl;
    return 1;
  }
}

#pragma once
#include <franka/model.h>
#include <tinyxml2.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ruckig/ruckig.hpp>
#include <stdexcept>

namespace direct {
using Joints = std::array<double, 7>;
using Pose = std::array<double, 7>;  // XYZ + XYZW, robot base -> flange (link8)
inline double now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
inline const std::array<double, 16> identity{1, 0, 0, 0, 0, 1, 0, 0,
                                             0, 0, 1, 0, 0, 0, 0, 1};
inline bool finite(const Joints& q) {
  for (double x : q)
    if (!std::isfinite(x)) return false;
  return true;
}
inline Eigen::Quaterniond quat(const Pose& p) {
  return Eigen::Quaterniond(p[6], p[3], p[4], p[5]);
}
// Pose validity is separate from reachability, which solve() checks using the
// FR3 model.
inline bool validPose(const Pose& p) {
  return finite(p) && std::abs(quat(p).norm() - 1) < .01;
}
class Kinematics {
 public:
  franka::Model model;
  Joints low{}, high{};
  explicit Kinematics(const std::string& urdf) : model(urdf) {
    tinyxml2::XMLDocument doc;
    if (doc.Parse(urdf.c_str()) != tinyxml2::XML_SUCCESS)
      throw std::runtime_error("Invalid robot URDF");
    auto* root = doc.FirstChildElement("robot");
    if (!root) throw std::runtime_error("Missing robot element");
    const char* robot_name = root->Attribute("name");
    if (!robot_name || std::string(robot_name).rfind("fr3", 0) != 0)
      throw std::runtime_error("Direct backend requires an FR3 model");
    int count = 0;
    for (auto* joint = root->FirstChildElement("joint"); joint;
         joint = joint->NextSiblingElement("joint")) {
      if (!joint->Attribute("type", "revolute")) continue;
      if (count >= 7) throw std::runtime_error("Expected seven robot joints");
      if (!joint->Attribute("name",
                            ("joint" + std::to_string(count + 1)).c_str()))
        throw std::runtime_error("Unexpected robot model joint ordering");
      auto* limit = joint->FirstChildElement("limit");
      if (!limit || limit->QueryDoubleAttribute("lower", &low[count]) ||
          limit->QueryDoubleAttribute("upper", &high[count]))
        throw std::runtime_error("Missing robot joint limits");
      low[count] += .10;
      high[count] -= .10;
      ++count;
    }
    if (count != 7) throw std::runtime_error("Expected seven robot joints");
  }
  bool within(const Joints& q) const {
    if (!finite(q)) return false;
    for (int i = 0; i < 7; ++i)
      if (q[i] < low[i] || q[i] > high[i]) return false;
    return true;
  }
  Pose fk(const Joints& q) {
    auto data = model.pose(franka::Frame::kFlange, q, identity, identity);
    Eigen::Map<const Eigen::Matrix4d> t(data.data());
    Eigen::Quaterniond r(t.topLeftCorner<3, 3>());
    return {t(0, 3), t(1, 3), t(2, 3), r.x(), r.y(), r.z(), r.w()};
  }
  // Bounded damped least squares. Full VR pose target, never a Twist increment.
  bool solve(const Pose& target, const Joints& seed, Joints& solution) {
    if (!validPose(target) || !within(seed)) return false;
    auto q = seed;
    const double deadline = now() + .006;
    for (int iteration = 0; iteration < 40; ++iteration) {
      auto p = fk(q);
      Eigen::Matrix<double, 6, 1> error;
      for (int i = 0; i < 3; ++i) error[i] = target[i] - p[i];
      Eigen::AngleAxisd rot(quat(target) * quat(p).conjugate());
      error.tail<3>() = rot.axis() * rot.angle();
      if (error.head<3>().norm() < .0005 && error.tail<3>().norm() < .005) {
        for (int i = 0; i < 7; ++i)
          if (std::abs(q[i] - seed[i]) > .5) return false;
        solution = q;
        return true;
      }
      if (now() > deadline) return false;
      auto raw =
          model.zeroJacobian(franka::Frame::kFlange, q, identity, identity);
      Eigen::Map<const Eigen::Matrix<double, 6, 7>> j(raw.data());
      Eigen::Matrix<double, 6, 6> a = j * j.transpose();
      a.diagonal().array() += .001;
      Eigen::Matrix<double, 7, 1> delta = j.transpose() * a.ldlt().solve(error);
      if (!delta.allFinite()) return false;
      delta *=
          std::min(1.0, .05 / std::max(delta.cwiseAbs().maxCoeff(), 1e-12));
      for (int i = 0; i < 7; ++i)
        q[i] = std::clamp(q[i] + delta[i], low[i], high[i]);
    }
    return false;
  }
};
class Trajectory {
 public:
  ruckig::Ruckig<7> generator{.001};
  ruckig::InputParameter<7> input;
  ruckig::OutputParameter<7> output;
  explicit Trajectory(int stage) {
    if (stage < 1 || stage > 3)
      throw std::invalid_argument("stage must be 1..3");
    input.max_velocity.fill(.3 * stage);
    input.max_acceleration.fill(.5 * stage);
    input.max_jerk.fill(10. * stage);
    input.target_velocity.fill(0.);
    input.target_acceleration.fill(0.);
  }
  void reset(const Joints& q, const Joints& dq = {}, const Joints& ddq = {}) {
    generator.reset();
    input.current_position = q;
    input.current_velocity = dq;
    input.current_acceleration = ddq;
  }
  Joints step(const Joints& target, bool engaged) {
    if (!finite(target)) throw std::runtime_error("Invalid joint target");
    input.control_interface = engaged ? ruckig::ControlInterface::Position
                                      : ruckig::ControlInterface::Velocity;
    input.synchronization =
        engaged ? ruckig::Synchronization::Time : ruckig::Synchronization::None;
    input.target_position = target;
    auto result = generator.update(input, output);
    if (result != ruckig::Result::Working && result != ruckig::Result::Finished)
      throw std::runtime_error("Ruckig failed");
    output.pass_to_input(input);
    return output.new_position;
  }
  bool stopped() const {
    for (int i = 0; i < 7; ++i)
      if (std::abs(input.current_velocity[i]) > 1e-5 ||
          std::abs(input.current_acceleration[i]) > 1e-4)
        return false;
    return true;
  }
};
#pragma pack(push, 1)
struct Command {
  uint64_t sequence;
  double stamp;
  uint8_t engaged;
  Pose pose;
};
struct Feedback {
  uint64_t sequence;
  double stamp;
  uint8_t fault;
  Pose pose;
  Joints q;
};
#pragma pack(pop)
static_assert(sizeof(Command) == 73 && sizeof(Feedback) == 129);
}  // namespace direct

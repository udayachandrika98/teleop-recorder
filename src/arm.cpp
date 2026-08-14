#include "teleop/arm.hpp"

#include <algorithm>
#include <cmath>

namespace teleop {

double Joint::clamp(double position) const {
  return std::max(lower, std::min(upper, position));
}

const std::vector<Joint>& default_joints() {
  static const std::vector<Joint> joints = {
      {"shoulder", -M_PI / 2, M_PI / 2, 1.5},
      {"elbow", -2.4, 2.4, 2.0},
      {"wrist", -M_PI, M_PI, 3.0},
  };
  return joints;
}

const std::vector<double>& default_links() {
  static const std::vector<double> links = {0.30, 0.25, 0.10};
  return links;
}

Arm::Arm() : Arm(default_joints(), default_links()) {}

Arm::Arm(std::vector<Joint> joints, std::vector<double> links)
    : joints_(std::move(joints)), links_(std::move(links)) {
  if (joints_.size() != links_.size()) {
    throw std::invalid_argument(
        std::to_string(joints_.size()) + " joints but " + std::to_string(links_.size()) +
        " links -- must match");
  }
  positions_.assign(joints_.size(), 0.0);
}

std::vector<std::string> Arm::joint_names() const {
  std::vector<std::string> names;
  names.reserve(joints_.size());
  for (const Joint& joint : joints_) names.push_back(joint.name);
  return names;
}

const std::vector<double>& Arm::apply(const std::vector<double>& deltas, double dt) {
  if (deltas.size() != joints_.size()) {
    throw std::invalid_argument("expected " + std::to_string(joints_.size()) +
                                " deltas, got " + std::to_string(deltas.size()));
  }
  if (dt <= 0.0) throw std::invalid_argument("dt must be positive");

  for (std::size_t i = 0; i < joints_.size(); ++i) {
    const double max_step = joints_[i].max_velocity * dt;
    const double step = std::max(-max_step, std::min(max_step, deltas[i]));
    positions_[i] = joints_[i].clamp(positions_[i] + step);
  }
  return positions_;
}

std::pair<double, double> Arm::end_effector() const {
  double x = 0.0, y = 0.0, angle = 0.0;
  for (std::size_t i = 0; i < positions_.size(); ++i) {
    angle += positions_[i];
    x += links_[i] * std::cos(angle);
    y += links_[i] * std::sin(angle);
  }
  return {x, y};
}

void Arm::reset() { positions_.assign(joints_.size(), 0.0); }

}  // namespace teleop

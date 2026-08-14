// A minimal simulated robot arm used as a teleoperation target.
//
// The arm is deliberately simple -- revolute joints in a plane, no dynamics.
// The point of this project is the data collection pipeline around the arm,
// not the physics.

#pragma once

#include <stdexcept>
#include <string>
#include <vector>

namespace teleop {

struct Joint {
  std::string name;
  double lower;         // radians
  double upper;         // radians
  double max_velocity;  // radians per second

  double clamp(double position) const;
  bool contains(double position) const { return position >= lower && position <= upper; }
};

// A 3-link planar arm. Link lengths are in metres.
const std::vector<Joint>& default_joints();
const std::vector<double>& default_links();

class Arm {
 public:
  Arm();
  Arm(std::vector<Joint> joints, std::vector<double> links);

  std::size_t dof() const { return joints_.size(); }
  const std::vector<double>& positions() const { return positions_; }
  const std::vector<Joint>& joints() const { return joints_; }
  const std::vector<double>& links() const { return links_; }
  std::vector<std::string> joint_names() const;

  // Applies per-joint deltas (radians) over `dt` seconds. Deltas are clamped
  // to each joint's velocity limit and then to its travel limits, so this can
  // never drive the arm into an invalid state.
  const std::vector<double>& apply(const std::vector<double>& deltas, double dt);

  // Forward kinematics -- (x, y) of the tool tip in metres.
  std::pair<double, double> end_effector() const;

  void reset();

 private:
  std::vector<Joint> joints_;
  std::vector<double> links_;
  std::vector<double> positions_;
};

}  // namespace teleop

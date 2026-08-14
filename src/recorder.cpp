#include "teleop/recorder.hpp"

#include <cmath>
#include <random>
#include <stdexcept>

namespace teleop {
namespace {

double round_to(double value, int places) {
  const double scale = std::pow(10.0, places);
  return std::round(value * scale) / scale;
}

std::vector<double> round_all(const std::vector<double>& values, int places) {
  std::vector<double> out;
  out.reserve(values.size());
  for (double value : values) out.push_back(round_to(value, places));
  return out;
}

}  // namespace

Operator sine_operator(std::size_t dof, double amplitude, double period) {
  return [dof, amplitude, period](std::size_t, double t) {
    std::vector<double> deltas;
    deltas.reserve(dof);
    for (std::size_t joint = 0; joint < dof; ++joint) {
      const double phase = static_cast<double>(joint) * M_PI / static_cast<double>(dof);
      deltas.push_back(amplitude * std::sin(2.0 * M_PI * (t / period) + phase));
    }
    return deltas;
  };
}

Operator idle_operator(std::size_t dof) {
  return [dof](std::size_t, double) { return std::vector<double>(dof, 0.0); };
}

std::string random_episode_id() {
  static std::mt19937_64 engine{std::random_device{}()};
  std::uniform_int_distribution<int> digit(0, 15);
  const char* hex = "0123456789abcdef";
  std::string id;
  id.reserve(12);
  for (int i = 0; i < 12; ++i) id.push_back(hex[digit(engine)]);
  return id;
}

Episode record(Arm& arm, const Operator& op, const RecordOptions& options) {
  if (options.duration <= 0.0) throw std::invalid_argument("duration must be positive");
  if (options.hz <= 0.0) throw std::invalid_argument("hz must be positive");

  const double dt = 1.0 / options.hz;
  const auto steps = static_cast<std::size_t>(options.duration * options.hz);

  Episode episode;
  episode.episode_id =
      options.episode_id.empty() ? random_episode_id() : options.episode_id;
  episode.task = options.task;
  episode.operator_name = options.operator_name;
  episode.joint_names = arm.joint_names();
  episode.target_hz = options.hz;

  for (std::size_t step = 0; step < steps; ++step) {
    const double t = static_cast<double>(step) * dt;
    const std::vector<double> action = op(step, t);
    const std::vector<double>& positions = arm.apply(action, dt);
    const auto [ee_x, ee_y] = arm.end_effector();

    Frame frame;
    frame.t = round_to(t, 6);
    frame.positions = round_all(positions, 6);
    frame.action = round_all(action, 6);
    frame.ee_x = round_to(ee_x, 6);
    frame.ee_y = round_to(ee_y, 6);
    episode.add(std::move(frame));
  }

  return episode;
}

}  // namespace teleop

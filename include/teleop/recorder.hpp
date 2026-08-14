// Drives an arm from an operator input source and records the result.
//
// Real teleoperation input comes from a leader arm, VR controllers or a
// gamepad. To keep this project runnable anywhere (including CI) the input
// source is an injectable callable, and a few scripted operators are provided.

#pragma once

#include <functional>
#include <string>

#include "teleop/arm.hpp"
#include "teleop/episode.hpp"

namespace teleop {

// Maps (step_index, elapsed_seconds) -> per-joint deltas.
using Operator = std::function<std::vector<double>(std::size_t, double)>;

// A smooth scripted operator -- each joint sweeps at its own phase.
Operator sine_operator(std::size_t dof, double amplitude = 0.04, double period = 4.0);

// An operator that never moves -- useful for exercising the idle gate.
Operator idle_operator(std::size_t dof);

std::string random_episode_id();

struct RecordOptions {
  std::string task = "reach";
  std::string operator_name = "unknown";
  double duration = 5.0;
  double hz = 20.0;
  std::string episode_id;  // empty -> generated
};

// Runs one take. Time is simulated from the target rate rather than read
// from a clock, so a recording is deterministic and reproducible.
Episode record(Arm& arm, const Operator& op, const RecordOptions& options);

}  // namespace teleop

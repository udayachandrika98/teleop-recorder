// Quality gates for recorded episodes.
//
// A teleoperation dataset is only as good as its worst episodes. These checks
// run before an episode is accepted so that corrupt or out-of-spec takes are
// rejected at collection time rather than discovered during training.
//
// An episode passes if it has no issues at Severity::Error.

#pragma once

#include <optional>
#include <string>
#include <vector>

#include "teleop/arm.hpp"
#include "teleop/episode.hpp"

namespace teleop {

enum class Severity { Warning, Error };

std::string to_string(Severity severity);

struct Issue {
  std::string check;
  Severity severity = Severity::Error;
  std::string message;
  std::optional<std::size_t> frame_index;

  std::string str() const;
};

class QualityReport {
 public:
  std::string episode_id;
  std::vector<Issue> issues;

  std::vector<Issue> errors() const;
  std::vector<Issue> warnings() const;
  bool passed() const;
};

// Individual gates, exposed so a site can compose its own policy.
std::vector<Issue> check_not_empty(const Episode& episode, std::size_t min_frames = 10);
std::vector<Issue> check_duration(const Episode& episode, double min_seconds = 1.0,
                                  double max_seconds = 600.0);
std::vector<Issue> check_finite(const Episode& episode);
std::vector<Issue> check_monotonic_time(const Episode& episode);
std::vector<Issue> check_dropped_frames(const Episode& episode, double tolerance = 2.5);
std::vector<Issue> check_joint_limits(const Episode& episode, const std::vector<Joint>& joints);
std::vector<Issue> check_idle(const Episode& episode, double threshold = 1e-4,
                              double max_ratio = 0.5);

// Runs every gate. Pass joints to additionally enforce travel limits.
QualityReport validate(const Episode& episode, const std::vector<Joint>* joints = nullptr);

}  // namespace teleop

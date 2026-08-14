#include "teleop/quality.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace teleop {
namespace {

std::string round_to(double value, int places) {
  std::ostringstream out;
  out.precision(places);
  out << std::fixed << value;
  return out.str();
}

bool all_finite(const std::vector<double>& values) {
  return std::all_of(values.begin(), values.end(),
                     [](double v) { return std::isfinite(v); });
}

}  // namespace

std::string to_string(Severity severity) {
  return severity == Severity::Error ? "ERROR" : "WARNING";
}

std::string Issue::str() const {
  std::string where =
      frame_index ? " (frame " + std::to_string(*frame_index) + ")" : std::string();
  return "[" + to_string(severity) + "] " + check + ": " + message + where;
}

std::vector<Issue> QualityReport::errors() const {
  std::vector<Issue> out;
  for (const Issue& issue : issues) {
    if (issue.severity == Severity::Error) out.push_back(issue);
  }
  return out;
}

std::vector<Issue> QualityReport::warnings() const {
  std::vector<Issue> out;
  for (const Issue& issue : issues) {
    if (issue.severity == Severity::Warning) out.push_back(issue);
  }
  return out;
}

bool QualityReport::passed() const {
  return std::none_of(issues.begin(), issues.end(),
                      [](const Issue& i) { return i.severity == Severity::Error; });
}

std::vector<Issue> check_not_empty(const Episode& episode, std::size_t min_frames) {
  if (episode.frame_count() < min_frames) {
    return {{"not_empty", Severity::Error,
             "only " + std::to_string(episode.frame_count()) + " frames, need at least " +
                 std::to_string(min_frames),
             std::nullopt}};
  }
  return {};
}

std::vector<Issue> check_duration(const Episode& episode, double min_seconds,
                                  double max_seconds) {
  const double duration = episode.duration();
  if (duration < min_seconds) {
    return {{"duration", Severity::Error,
             "episode is " + round_to(duration, 2) + "s, shorter than the " +
                 round_to(min_seconds, 1) + "s minimum",
             std::nullopt}};
  }
  if (duration > max_seconds) {
    return {{"duration", Severity::Warning,
             "episode is " + round_to(duration, 2) + "s, longer than the " +
                 round_to(max_seconds, 1) + "s guideline",
             std::nullopt}};
  }
  return {};
}

std::vector<Issue> check_finite(const Episode& episode) {
  std::vector<Issue> issues;
  for (std::size_t i = 0; i < episode.frames.size(); ++i) {
    const Frame& frame = episode.frames[i];
    const bool clean = all_finite(frame.positions) && all_finite(frame.action) &&
                       std::isfinite(frame.ee_x) && std::isfinite(frame.ee_y) &&
                       std::isfinite(frame.gripper);
    if (!clean) {
      issues.push_back(
          {"finite", Severity::Error, "frame contains NaN or infinity", i});
    }
  }
  return issues;
}

std::vector<Issue> check_monotonic_time(const Episode& episode) {
  std::vector<Issue> issues;
  for (std::size_t i = 1; i < episode.frames.size(); ++i) {
    const double previous = episode.frames[i - 1].t;
    const double current = episode.frames[i].t;
    if (current <= previous) {
      issues.push_back({"monotonic_time", Severity::Error,
                        "timestamp went backwards or stalled (" + round_to(previous, 4) +
                            " -> " + round_to(current, 4) + ")",
                        i});
    }
  }
  return issues;
}

std::vector<Issue> check_dropped_frames(const Episode& episode, double tolerance) {
  if (episode.target_hz <= 0.0 || episode.frame_count() < 2) return {};

  const double expected = 1.0 / episode.target_hz;
  const double limit = expected * tolerance;

  std::vector<Issue> issues;
  for (std::size_t i = 1; i < episode.frames.size(); ++i) {
    const double gap = episode.frames[i].t - episode.frames[i - 1].t;
    if (gap > limit) {
      issues.push_back({"dropped_frames", Severity::Error,
                        round_to(gap * 1000.0, 1) + "ms gap exceeds " +
                            round_to(limit * 1000.0, 1) + "ms budget",
                        i});
    }
  }
  return issues;
}

std::vector<Issue> check_joint_limits(const Episode& episode,
                                      const std::vector<Joint>& joints) {
  std::vector<Issue> issues;
  for (std::size_t i = 0; i < episode.frames.size(); ++i) {
    const Frame& frame = episode.frames[i];
    if (frame.positions.size() != joints.size()) {
      issues.push_back({"joint_limits", Severity::Error,
                        "frame has " + std::to_string(frame.positions.size()) +
                            " positions, arm has " + std::to_string(joints.size()) +
                            " joints",
                        i});
      continue;
    }
    for (std::size_t j = 0; j < joints.size(); ++j) {
      if (!joints[j].contains(frame.positions[j])) {
        issues.push_back({"joint_limits", Severity::Error,
                          joints[j].name + " at " + round_to(frame.positions[j], 3) +
                              " rad is outside [" + round_to(joints[j].lower, 3) + ", " +
                              round_to(joints[j].upper, 3) + "]",
                          i});
      }
    }
  }
  return issues;
}

std::vector<Issue> check_idle(const Episode& episode, double threshold, double max_ratio) {
  if (episode.frames.empty()) return {};

  std::size_t idle = 0;
  for (const Frame& frame : episode.frames) {
    const bool still = std::all_of(frame.action.begin(), frame.action.end(),
                                   [&](double a) { return std::abs(a) < threshold; });
    if (still) ++idle;
  }

  const double ratio = static_cast<double>(idle) / static_cast<double>(episode.frames.size());
  if (ratio > max_ratio) {
    return {{"idle", Severity::Warning,
             round_to(ratio * 100.0, 0) + "% of frames have no operator input",
             std::nullopt}};
  }
  return {};
}

QualityReport validate(const Episode& episode, const std::vector<Joint>* joints) {
  QualityReport report;
  report.episode_id = episode.episode_id;

  auto extend = [&report](std::vector<Issue> found) {
    report.issues.insert(report.issues.end(), found.begin(), found.end());
  };

  extend(check_not_empty(episode));
  extend(check_duration(episode));
  extend(check_finite(episode));
  extend(check_monotonic_time(episode));
  extend(check_dropped_frames(episode));
  extend(check_idle(episode));
  if (joints != nullptr) extend(check_joint_limits(episode, *joints));

  return report;
}

}  // namespace teleop

// Episode data model and JSONL serialisation.
//
// One episode == one continuous teleoperation take. Episodes are stored as
// JSONL so that a long recording can be streamed to disk frame by frame and
// still be readable if the session is interrupted.

#pragma once

#include <string>
#include <vector>

namespace teleop {

struct Frame {
  double t = 0.0;                  // seconds since episode start
  std::vector<double> positions;   // joint positions after the action was applied
  std::vector<double> action;      // commanded per-joint deltas
  double ee_x = 0.0;               // end-effector x, metres
  double ee_y = 0.0;               // end-effector y, metres
  double gripper = 0.0;            // 0.0 open .. 1.0 closed

  std::string to_json() const;
};

class Episode {
 public:
  std::string episode_id;
  std::string task;
  std::string operator_name;
  std::vector<std::string> joint_names;
  double target_hz = 0.0;
  std::string notes;
  std::vector<Frame> frames;

  void add(Frame frame) { frames.push_back(std::move(frame)); }

  double duration() const { return frames.empty() ? 0.0 : frames.back().t; }
  std::size_t frame_count() const { return frames.size(); }

  std::string header_json() const;

  void save(const std::string& path) const;
  static Episode load(const std::string& path);
};

}  // namespace teleop

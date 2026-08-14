#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>

#include "check.hpp"
#include "teleop/arm.hpp"
#include "teleop/episode.hpp"
#include "teleop/json.hpp"
#include "teleop/quality.hpp"
#include "teleop/recorder.hpp"

using namespace teleop;
namespace fs = std::filesystem;

namespace {

Episode make_episode(std::vector<Frame> frames, double hz = 20.0) {
  Episode episode;
  episode.episode_id = "test";
  episode.task = "reach";
  episode.operator_name = "tester";
  episode.joint_names = {"a", "b", "c"};
  episode.target_hz = hz;
  episode.frames = std::move(frames);
  return episode;
}

Frame frame_at(double t, std::vector<double> positions = {0.0, 0.0, 0.0},
               std::vector<double> action = {0.01, 0.01, 0.01}) {
  Frame frame;
  frame.t = t;
  frame.positions = std::move(positions);
  frame.action = std::move(action);
  frame.ee_x = 0.5;
  frame.ee_y = 0.0;
  return frame;
}

Episode recorded(const Operator& op, double duration = 5.0, double hz = 20.0) {
  Arm arm;
  RecordOptions options;
  options.task = "reach";
  options.operator_name = "tester";
  options.duration = duration;
  options.hz = hz;
  options.episode_id = "fixed";
  return record(arm, op, options);
}

fs::path temp_file(const std::string& name) {
  const fs::path dir = fs::temp_directory_path() / "teleop-recorder-tests";
  fs::create_directories(dir);
  return dir / name;
}

std::size_t count_issues(const std::vector<Issue>& issues, const std::string& check) {
  std::size_t total = 0;
  for (const Issue& issue : issues) {
    if (issue.check == check) ++total;
  }
  return total;
}

}  // namespace

// --- JSON --------------------------------------------------------------

TEST(json_round_trips_an_object) {
  const Json parsed = Json::parse(R"({"a": 1, "b": "two", "c": [1, 2, 3]})");
  CHECK_NEAR(parsed.at("a").as_number(), 1.0, 1e-12);
  CHECK_EQ(parsed.at("b").as_string(), std::string("two"));
  CHECK_EQ(parsed.at("c").as_number_vector().size(), std::size_t(3));
}

TEST(json_handles_nested_arrays_and_negatives) {
  const Json parsed = Json::parse(R"({"v": [-1.5, 0, 2.25e2]})");
  const std::vector<double> values = parsed.at("v").as_number_vector();
  CHECK_NEAR(values[0], -1.5, 1e-12);
  CHECK_NEAR(values[2], 225.0, 1e-12);
}

TEST(json_preserves_nan_and_infinity) {
  // Faulty hardware writes these, and the finite gate exists to find them --
  // so they must survive a round trip rather than fail at parse time.
  const Json parsed = Json::parse(R"({"a": NaN, "b": Infinity, "c": -Infinity})");
  CHECK(std::isnan(parsed.at("a").as_number()));
  CHECK(std::isinf(parsed.at("b").as_number()));
  CHECK(parsed.at("c").as_number() < 0);
  CHECK(Json::parse(Json::parse(R"({"a": NaN})").dump()).at("a").as_number() != 0.0);
}

TEST(json_escapes_and_unescapes_strings) {
  const Json value(std::string("line\nwith \"quotes\" and \\slash"));
  const Json round_tripped = Json::parse(value.dump());
  CHECK_EQ(round_tripped.as_string(), value.as_string());
}

TEST(json_rejects_malformed_input) {
  CHECK_THROWS(Json::parse("{not json}"));
  CHECK_THROWS(Json::parse(R"({"a": )"));
  CHECK_THROWS(Json::parse(R"({"a": 1} trailing)"));
}

TEST(json_typed_accessors_reject_wrong_types) {
  const Json parsed = Json::parse(R"({"a": "text"})");
  CHECK_THROWS(parsed.at("a").as_number());
  CHECK_THROWS(parsed.at("missing"));
}

// --- arm ---------------------------------------------------------------

TEST(velocity_limit_caps_a_large_delta) {
  Arm arm;
  // shoulder max_velocity is 1.5 rad/s, so 0.1s allows at most 0.15 rad
  arm.apply({10.0, 0.0, 0.0}, 0.1);
  CHECK_NEAR(arm.positions()[0], 0.15, 1e-12);
}

TEST(joint_travel_limit_is_never_exceeded) {
  Arm arm;
  for (int i = 0; i < 100; ++i) arm.apply({5.0, 5.0, 5.0}, 0.5);
  const std::vector<Joint>& joints = default_joints();
  for (std::size_t i = 0; i < joints.size(); ++i) {
    CHECK(joints[i].contains(arm.positions()[i]));
  }
}

TEST(forward_kinematics_at_rest_extends_along_x) {
  Arm arm;
  const auto [x, y] = arm.end_effector();
  CHECK_NEAR(x, 0.65, 1e-12);
  CHECK_NEAR(y, 0.0, 1e-12);
}

TEST(forward_kinematics_folds_upward) {
  Arm arm;
  arm.apply({M_PI, 0.0, 0.0}, 10.0);  // velocity limit still caps at pi/2
  const auto [x, y] = arm.end_effector();
  CHECK_NEAR(x, 0.0, 1e-9);
  CHECK_NEAR(y, 0.65, 1e-9);
}

TEST(mismatched_joints_and_links_are_rejected) {
  CHECK_THROWS(Arm(default_joints(), {0.3, 0.2}));
}

TEST(wrong_delta_count_is_rejected) {
  Arm arm;
  CHECK_THROWS(arm.apply({0.1}, 0.05));
}

TEST(non_positive_dt_is_rejected) {
  Arm arm;
  CHECK_THROWS(arm.apply({0.1, 0.1, 0.1}, 0.0));
}

TEST(joint_clamps_symmetrically) {
  const Joint joint{"test", -1.0, 1.0, 1.0};
  CHECK_NEAR(joint.clamp(5.0), 1.0, 1e-12);
  CHECK_NEAR(joint.clamp(-5.0), -1.0, 1e-12);
  CHECK_NEAR(joint.clamp(0.5), 0.5, 1e-12);
}

// --- episode -----------------------------------------------------------

TEST(episode_round_trips_through_disk) {
  const Episode original = recorded(sine_operator(3), 2.0, 20.0);
  const fs::path path = temp_file("round_trip.jsonl");
  original.save(path.string());

  const Episode loaded = Episode::load(path.string());
  CHECK_EQ(loaded.episode_id, original.episode_id);
  CHECK_EQ(loaded.task, std::string("reach"));
  CHECK_EQ(loaded.operator_name, std::string("tester"));
  CHECK_EQ(loaded.frame_count(), original.frame_count());
  CHECK_NEAR(loaded.frames[5].positions[1], original.frames[5].positions[1], 1e-9);
  CHECK_NEAR(loaded.duration(), original.duration(), 1e-9);
}

TEST(loading_a_file_without_a_header_fails) {
  const fs::path path = temp_file("headerless.jsonl");
  std::ofstream(path) << frame_at(0.0).to_json() << '\n';
  CHECK_THROWS(Episode::load(path.string()));
}

TEST(loading_malformed_json_fails) {
  const fs::path path = temp_file("broken.jsonl");
  std::ofstream out(path);
  out << R"({"type": "header", "episode_id": "x", "task": "t", "operator": "o",)"
      << R"( "joint_names": [], "target_hz": 20, "notes": ""})" << '\n'
      << "{not json}\n";
  out.close();
  CHECK_THROWS(Episode::load(path.string()));
}

TEST(recording_produces_the_expected_frame_count) {
  const Episode episode = recorded(sine_operator(3), 3.0, 30.0);
  CHECK_EQ(episode.frame_count(), std::size_t(90));
  CHECK_NEAR(episode.duration(), 3.0 - 1.0 / 30.0, 1e-6);
}

TEST(recording_rejects_invalid_parameters) {
  Arm arm;
  RecordOptions options;
  options.duration = 0.0;
  CHECK_THROWS(record(arm, sine_operator(3), options));
  options.duration = 1.0;
  options.hz = 0.0;
  CHECK_THROWS(record(arm, sine_operator(3), options));
}

// --- quality gates -----------------------------------------------------

TEST(clean_recording_passes_all_gates) {
  const Episode episode = recorded(sine_operator(3));
  const QualityReport report = validate(episode, &default_joints());
  CHECK(report.passed());
}

TEST(nan_is_rejected) {
  std::vector<Frame> frames;
  for (int i = 0; i < 20; ++i) frames.push_back(frame_at(i * 0.05));
  Episode episode = make_episode(std::move(frames));
  episode.frames[7].positions[1] = std::numeric_limits<double>::quiet_NaN();

  const std::vector<Issue> issues = check_finite(episode);
  CHECK_EQ(issues.size(), std::size_t(1));
  CHECK(issues[0].frame_index.has_value());
  CHECK_EQ(*issues[0].frame_index, std::size_t(7));
  CHECK(issues[0].severity == Severity::Error);
}

TEST(infinity_is_rejected) {
  std::vector<Frame> frames;
  for (int i = 0; i < 20; ++i) frames.push_back(frame_at(i * 0.05));
  Episode episode = make_episode(std::move(frames));
  episode.frames[3].ee_x = std::numeric_limits<double>::infinity();
  CHECK_EQ(check_finite(episode).size(), std::size_t(1));
}

TEST(backwards_timestamp_is_rejected) {
  const Episode episode = make_episode({frame_at(0.0), frame_at(0.05), frame_at(0.04)});
  const std::vector<Issue> issues = check_monotonic_time(episode);
  CHECK_EQ(issues.size(), std::size_t(1));
  CHECK_EQ(*issues[0].frame_index, std::size_t(2));
}

TEST(dropped_frame_gap_is_detected) {
  // 50ms is the target period at 20Hz; a 300ms gap is well past tolerance.
  const Episode episode = make_episode({frame_at(0.0), frame_at(0.05), frame_at(0.35)});
  CHECK_EQ(check_dropped_frames(episode).size(), std::size_t(1));
}

TEST(small_jitter_is_tolerated) {
  const Episode episode = make_episode({frame_at(0.0), frame_at(0.05), frame_at(0.108)});
  CHECK(check_dropped_frames(episode).empty());
}

TEST(dropped_frame_check_is_inert_without_a_target_rate) {
  CHECK(check_dropped_frames(make_episode({frame_at(0.0), frame_at(9.0)}, 0.0)).empty());
  CHECK(check_dropped_frames(make_episode({frame_at(0.0), frame_at(9.0)}, -5.0)).empty());
}

TEST(out_of_range_joint_is_rejected) {
  const Episode episode = make_episode({frame_at(0.0, {99.0, 0.0, 0.0})});
  const std::vector<Issue> issues = check_joint_limits(episode, default_joints());
  CHECK_EQ(issues.size(), std::size_t(1));
  CHECK(issues[0].message.find("shoulder") != std::string::npos);
}

TEST(wrong_position_count_is_rejected) {
  const Episode episode = make_episode({frame_at(0.0, {0.0, 0.0})});
  CHECK_EQ(check_joint_limits(episode, default_joints()).size(), std::size_t(1));
}

TEST(idle_recording_warns_but_does_not_fail) {
  const Episode episode = recorded(idle_operator(3));
  const QualityReport report = validate(episode, &default_joints());
  CHECK(report.passed());  // idle is a warning, not an error
  CHECK_EQ(count_issues(report.warnings(), "idle"), std::size_t(1));
}

TEST(idle_check_handles_empty_episode) {
  CHECK(check_idle(make_episode({})).empty());
}

TEST(too_few_frames_is_rejected) {
  const QualityReport report = validate(make_episode({frame_at(0.0), frame_at(0.05)}));
  CHECK_FALSE(report.passed());
  CHECK_EQ(count_issues(report.errors(), "not_empty"), std::size_t(1));
}

TEST(short_episode_is_rejected_on_duration) {
  std::vector<Frame> frames;
  for (int i = 0; i < 15; ++i) frames.push_back(frame_at(i * 0.01));
  const QualityReport report = validate(make_episode(std::move(frames)));
  CHECK_EQ(count_issues(report.errors(), "duration"), std::size_t(1));
}

int main() { return check::run_all(); }

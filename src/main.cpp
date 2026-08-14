// Command line interface: record, validate and summarise episodes.

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "teleop/arm.hpp"
#include "teleop/episode.hpp"
#include "teleop/quality.hpp"
#include "teleop/recorder.hpp"

namespace fs = std::filesystem;
using namespace teleop;

namespace {

void usage() {
  std::cout << R"(teleop-recorder -- record, quality-gate and summarise teleoperation episodes

usage:
  teleop-recorder record -o FILE [options]
  teleop-recorder validate PATH
  teleop-recorder stats PATH

record options:
  -o, --output FILE     output .jsonl path (required)
      --task NAME       task label            (default: reach)
      --name NAME       operator name         (default: unknown)
      --duration SECS   seconds to record     (default: 5)
      --hz RATE         target sample rate    (default: 20)
      --operator KIND   sine | idle           (default: sine)
      --episode-id ID   fixed id              (default: random)

PATH may be a single .jsonl episode or a directory of them.
)";
}

// Accepts either a single episode file or a directory of them.
std::vector<fs::path> episode_paths(const fs::path& path) {
  std::vector<fs::path> paths;
  if (fs::is_directory(path)) {
    for (const auto& entry : fs::directory_iterator(path)) {
      if (entry.is_regular_file() && entry.path().extension() == ".jsonl") {
        paths.push_back(entry.path());
      }
    }
    std::sort(paths.begin(), paths.end());
  } else {
    paths.push_back(path);
  }
  return paths;
}

std::map<std::string, std::string> parse_flags(int argc, char** argv, int from) {
  std::map<std::string, std::string> flags;
  for (int i = from; i < argc; ++i) {
    std::string token = argv[i];
    if (token.rfind("--", 0) != 0 && token.rfind("-", 0) != 0) continue;
    while (!token.empty() && token.front() == '-') token.erase(token.begin());
    if (i + 1 < argc && std::string(argv[i + 1]).rfind("-", 0) != 0) {
      flags[token] = argv[++i];
    } else {
      flags[token] = "true";
    }
  }
  return flags;
}

std::string flag(const std::map<std::string, std::string>& flags,
                 std::initializer_list<std::string> names, const std::string& fallback) {
  for (const std::string& name : names) {
    auto it = flags.find(name);
    if (it != flags.end()) return it->second;
  }
  return fallback;
}

int cmd_record(int argc, char** argv) {
  const auto flags = parse_flags(argc, argv, 2);
  const std::string output = flag(flags, {"o", "output"}, "");
  if (output.empty()) {
    std::cerr << "record needs -o/--output\n";
    return 2;
  }

  RecordOptions options;
  options.task = flag(flags, {"task"}, "reach");
  options.operator_name = flag(flags, {"name"}, "unknown");
  options.duration = std::stod(flag(flags, {"duration"}, "5"));
  options.hz = std::stod(flag(flags, {"hz"}, "20"));
  options.episode_id = flag(flags, {"episode-id"}, "");

  Arm arm;
  const std::string kind = flag(flags, {"operator"}, "sine");
  const Operator op =
      kind == "idle" ? idle_operator(arm.dof()) : sine_operator(arm.dof());

  const Episode episode = record(arm, op, options);
  episode.save(output);

  std::cout << "recorded " << episode.frame_count() << " frames ("
            << std::fixed << std::setprecision(2) << episode.duration() << "s) -> "
            << output << '\n';
  return 0;
}

int cmd_validate(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "validate needs a path\n";
    return 2;
  }
  const auto paths = episode_paths(argv[2]);
  if (paths.empty()) {
    std::cerr << "no .jsonl episodes found in " << argv[2] << '\n';
    return 2;
  }

  std::size_t failed = 0;
  for (const fs::path& path : paths) {
    const Episode episode = Episode::load(path.string());
    const QualityReport report = validate(episode, &default_joints());
    std::cout << (report.passed() ? "PASS" : "FAIL") << "  " << path.filename().string()
              << "  (" << episode.frame_count() << " frames)\n";
    for (const Issue& issue : report.issues) {
      std::cout << "        " << issue.str() << '\n';
    }
    if (!report.passed()) ++failed;
  }

  std::cout << '\n' << (paths.size() - failed) << '/' << paths.size()
            << " episodes passed\n";
  return failed ? 1 : 0;
}

int cmd_stats(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "stats needs a path\n";
    return 2;
  }
  const auto paths = episode_paths(argv[2]);
  if (paths.empty()) {
    std::cerr << "no .jsonl episodes found in " << argv[2] << '\n';
    return 2;
  }

  std::vector<double> durations;
  std::size_t total_frames = 0;
  for (const fs::path& path : paths) {
    const Episode episode = Episode::load(path.string());
    durations.push_back(episode.duration());
    total_frames += episode.frame_count();
  }

  double sum = 0.0;
  for (double d : durations) sum += d;
  const double mean = sum / static_cast<double>(durations.size());

  std::cout << std::fixed;
  std::cout << "episodes      : " << paths.size() << '\n';
  std::cout << "total frames  : " << total_frames << '\n';
  std::cout << std::setprecision(1) << "total duration: " << sum << "s\n";
  std::cout << std::setprecision(2) << "mean duration : " << mean << "s\n";

  if (durations.size() > 1) {
    double variance = 0.0;
    for (double d : durations) variance += (d - mean) * (d - mean);
    variance /= static_cast<double>(durations.size() - 1);
    std::cout << "stdev duration: " << std::sqrt(variance) << "s\n";
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    usage();
    return 2;
  }

  const std::string command = argv[1];
  try {
    if (command == "record") return cmd_record(argc, argv);
    if (command == "validate") return cmd_validate(argc, argv);
    if (command == "stats") return cmd_stats(argc, argv);
    if (command == "-h" || command == "--help" || command == "help") {
      usage();
      return 0;
    }
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << '\n';
    return 2;
  }

  std::cerr << "unknown command '" << command << "'\n\n";
  usage();
  return 2;
}

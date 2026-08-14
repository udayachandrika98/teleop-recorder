#include "teleop/episode.hpp"

#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "teleop/json.hpp"

namespace teleop {
namespace {

JsonArray to_json_array(const std::vector<double>& values) {
  JsonArray array;
  array.reserve(values.size());
  for (double value : values) array.emplace_back(value);
  return array;
}

JsonArray to_json_array(const std::vector<std::string>& values) {
  JsonArray array;
  array.reserve(values.size());
  for (const std::string& value : values) array.emplace_back(value);
  return array;
}

}  // namespace

std::string Frame::to_json() const {
  JsonObject object;
  object.emplace("type", Json("frame"));
  object.emplace("t", Json(t));
  object.emplace("positions", Json(to_json_array(positions)));
  object.emplace("action", Json(to_json_array(action)));
  object.emplace("ee_x", Json(ee_x));
  object.emplace("ee_y", Json(ee_y));
  object.emplace("gripper", Json(gripper));
  return Json(std::move(object)).dump();
}

std::string Episode::header_json() const {
  JsonObject object;
  object.emplace("type", Json("header"));
  object.emplace("episode_id", Json(episode_id));
  object.emplace("task", Json(task));
  object.emplace("operator", Json(operator_name));
  object.emplace("joint_names", Json(to_json_array(joint_names)));
  object.emplace("target_hz", Json(target_hz));
  object.emplace("notes", Json(notes));
  return Json(std::move(object)).dump();
}

void Episode::save(const std::string& path) const {
  std::filesystem::path target(path);
  if (target.has_parent_path()) {
    std::filesystem::create_directories(target.parent_path());
  }

  std::ofstream out(target);
  if (!out) throw std::runtime_error("cannot write " + path);

  out << header_json() << '\n';
  for (const Frame& frame : frames) out << frame.to_json() << '\n';
  if (!out) throw std::runtime_error("failed while writing " + path);
}

Episode Episode::load(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read " + path);

  Episode episode;
  bool seen_header = false;
  std::string line;
  int lineno = 0;

  while (std::getline(in, line)) {
    ++lineno;
    if (line.find_first_not_of(" \t\r\n") == std::string::npos) continue;

    Json record;
    try {
      record = Json::parse(line);
    } catch (const JsonError& error) {
      throw std::runtime_error(path + ":" + std::to_string(lineno) +
                               " is not valid JSON (" + error.what() + ")");
    }

    const Json* type = record.get("type");
    const std::string kind = (type && type->is_string()) ? type->as_string() : "";

    if (kind == "header") {
      episode.episode_id = record.at("episode_id").as_string();
      episode.task = record.at("task").as_string();
      episode.operator_name = record.at("operator").as_string();
      episode.joint_names = record.at("joint_names").as_string_vector();
      episode.target_hz = record.at("target_hz").as_number();
      if (const Json* notes = record.get("notes"); notes && notes->is_string()) {
        episode.notes = notes->as_string();
      }
      seen_header = true;
    } else if (kind == "frame") {
      Frame frame;
      frame.t = record.at("t").as_number();
      frame.positions = record.at("positions").as_number_vector();
      frame.action = record.at("action").as_number_vector();
      frame.ee_x = record.at("ee_x").as_number();
      frame.ee_y = record.at("ee_y").as_number();
      if (const Json* gripper = record.get("gripper"); gripper && gripper->is_number()) {
        frame.gripper = gripper->as_number();
      }
      episode.frames.push_back(std::move(frame));
    } else {
      throw std::runtime_error(path + ":" + std::to_string(lineno) +
                               " has unknown record type '" + kind + "'");
    }
  }

  if (!seen_header) throw std::runtime_error(path + " has no header record");
  return episode;
}

}  // namespace teleop

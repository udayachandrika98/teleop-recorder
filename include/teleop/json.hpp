// Minimal JSON value type, parser and serialiser.
//
// The C++ standard library has no JSON support, and pulling in a dependency
// for a format this small would be heavier than writing it. This covers
// exactly what the episode format needs: objects, arrays, numbers, strings,
// booleans and null.

#pragma once

#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace teleop {

class Json;

using JsonArray = std::vector<Json>;
using JsonObject = std::map<std::string, Json>;

class JsonError : public std::runtime_error {
 public:
  explicit JsonError(const std::string& message) : std::runtime_error(message) {}
};

class Json {
 public:
  using Value = std::variant<std::nullptr_t, bool, double, std::string, JsonArray, JsonObject>;

  Json() : value_(nullptr) {}
  Json(std::nullptr_t) : value_(nullptr) {}
  Json(bool v) : value_(v) {}
  Json(double v) : value_(v) {}
  Json(int v) : value_(static_cast<double>(v)) {}
  Json(const char* v) : value_(std::string(v)) {}
  Json(std::string v) : value_(std::move(v)) {}
  Json(JsonArray v) : value_(std::move(v)) {}
  Json(JsonObject v) : value_(std::move(v)) {}

  bool is_null() const { return std::holds_alternative<std::nullptr_t>(value_); }
  bool is_number() const { return std::holds_alternative<double>(value_); }
  bool is_string() const { return std::holds_alternative<std::string>(value_); }
  bool is_array() const { return std::holds_alternative<JsonArray>(value_); }
  bool is_object() const { return std::holds_alternative<JsonObject>(value_); }

  // Typed accessors. Each throws JsonError rather than returning a default,
  // so a malformed episode fails loudly at the point of the bad field.
  double as_number() const;
  const std::string& as_string() const;
  const JsonArray& as_array() const;
  const JsonObject& as_object() const;

  std::vector<double> as_number_vector() const;
  std::vector<std::string> as_string_vector() const;

  // Object member lookup. `at` throws when absent; `get` returns nullptr.
  const Json& at(const std::string& key) const;
  const Json* get(const std::string& key) const;
  bool contains(const std::string& key) const;

  std::string dump() const;
  static Json parse(const std::string& text);

 private:
  Value value_;
};

}  // namespace teleop

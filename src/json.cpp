#include "teleop/json.hpp"

#include <cmath>
#include <cstdlib>
#include <sstream>

namespace teleop {
namespace {

// Numbers are emitted with enough precision to round-trip a double, but
// trailing zeros are trimmed so episode files stay readable.
std::string format_number(double value) {
  if (std::isnan(value)) return "NaN";
  if (std::isinf(value)) return value > 0 ? "Infinity" : "-Infinity";

  std::ostringstream out;
  out.precision(15);
  out << value;
  return out.str();
}

std::string escape(const std::string& text) {
  std::string out;
  out.reserve(text.size() + 2);
  out.push_back('"');
  for (char c : text) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default: out.push_back(c);
    }
  }
  out.push_back('"');
  return out;
}

class Parser {
 public:
  explicit Parser(const std::string& text) : text_(text) {}

  Json parse() {
    Json value = parse_value();
    skip_whitespace();
    if (pos_ != text_.size()) fail("trailing characters after JSON value");
    return value;
  }

 private:
  const std::string& text_;
  std::size_t pos_ = 0;

  [[noreturn]] void fail(const std::string& what) const {
    throw JsonError(what + " at offset " + std::to_string(pos_));
  }

  void skip_whitespace() {
    while (pos_ < text_.size() &&
           (text_[pos_] == ' ' || text_[pos_] == '\t' || text_[pos_] == '\n' ||
            text_[pos_] == '\r')) {
      ++pos_;
    }
  }

  char peek() {
    skip_whitespace();
    if (pos_ >= text_.size()) fail("unexpected end of input");
    return text_[pos_];
  }

  bool consume(const std::string& literal) {
    if (text_.compare(pos_, literal.size(), literal) == 0) {
      pos_ += literal.size();
      return true;
    }
    return false;
  }

  Json parse_value() {
    switch (peek()) {
      case '{': return parse_object();
      case '[': return parse_array();
      case '"': return Json(parse_string());
      case 't':
        if (consume("true")) return Json(true);
        fail("invalid literal");
      case 'f':
        if (consume("false")) return Json(false);
        fail("invalid literal");
      case 'n':
        if (consume("null")) return Json(nullptr);
        fail("invalid literal");
      default: return parse_number();
    }
  }

  Json parse_object() {
    ++pos_;  // '{'
    JsonObject object;
    if (peek() == '}') {
      ++pos_;
      return Json(std::move(object));
    }
    while (true) {
      if (peek() != '"') fail("object key must be a string");
      std::string key = parse_string();
      if (peek() != ':') fail("expected ':' after object key");
      ++pos_;
      object.emplace(std::move(key), parse_value());
      char next = peek();
      if (next == ',') {
        ++pos_;
        continue;
      }
      if (next == '}') {
        ++pos_;
        return Json(std::move(object));
      }
      fail("expected ',' or '}' in object");
    }
  }

  Json parse_array() {
    ++pos_;  // '['
    JsonArray array;
    if (peek() == ']') {
      ++pos_;
      return Json(std::move(array));
    }
    while (true) {
      array.push_back(parse_value());
      char next = peek();
      if (next == ',') {
        ++pos_;
        continue;
      }
      if (next == ']') {
        ++pos_;
        return Json(std::move(array));
      }
      fail("expected ',' or ']' in array");
    }
  }

  std::string parse_string() {
    ++pos_;  // opening quote
    std::string out;
    while (true) {
      if (pos_ >= text_.size()) fail("unterminated string");
      char c = text_[pos_++];
      if (c == '"') return out;
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      if (pos_ >= text_.size()) fail("unterminated escape");
      switch (text_[pos_++]) {
        case '"': out.push_back('"'); break;
        case '\\': out.push_back('\\'); break;
        case '/': out.push_back('/'); break;
        case 'n': out.push_back('\n'); break;
        case 'r': out.push_back('\r'); break;
        case 't': out.push_back('\t'); break;
        case 'b': out.push_back('\b'); break;
        case 'f': out.push_back('\f'); break;
        default: fail("unsupported escape sequence");
      }
    }
  }

  Json parse_number() {
    // NaN and Infinity are not standard JSON, but episodes recorded from
    // faulty hardware contain them and the quality gates exist precisely to
    // find them -- so they must survive a round trip rather than fail here.
    if (consume("NaN")) return Json(std::nan(""));
    if (consume("Infinity")) return Json(HUGE_VAL);
    if (consume("-Infinity")) return Json(-HUGE_VAL);

    const char* start = text_.c_str() + pos_;
    char* end = nullptr;
    double value = std::strtod(start, &end);
    if (end == start) fail("invalid number");
    pos_ += static_cast<std::size_t>(end - start);
    return Json(value);
  }
};

}  // namespace

double Json::as_number() const {
  if (!is_number()) throw JsonError("value is not a number");
  return std::get<double>(value_);
}

const std::string& Json::as_string() const {
  if (!is_string()) throw JsonError("value is not a string");
  return std::get<std::string>(value_);
}

const JsonArray& Json::as_array() const {
  if (!is_array()) throw JsonError("value is not an array");
  return std::get<JsonArray>(value_);
}

const JsonObject& Json::as_object() const {
  if (!is_object()) throw JsonError("value is not an object");
  return std::get<JsonObject>(value_);
}

std::vector<double> Json::as_number_vector() const {
  std::vector<double> out;
  for (const Json& item : as_array()) out.push_back(item.as_number());
  return out;
}

std::vector<std::string> Json::as_string_vector() const {
  std::vector<std::string> out;
  for (const Json& item : as_array()) out.push_back(item.as_string());
  return out;
}

const Json& Json::at(const std::string& key) const {
  const JsonObject& object = as_object();
  auto it = object.find(key);
  if (it == object.end()) throw JsonError("missing key '" + key + "'");
  return it->second;
}

const Json* Json::get(const std::string& key) const {
  if (!is_object()) return nullptr;
  const JsonObject& object = std::get<JsonObject>(value_);
  auto it = object.find(key);
  return it == object.end() ? nullptr : &it->second;
}

bool Json::contains(const std::string& key) const { return get(key) != nullptr; }

std::string Json::dump() const {
  return std::visit(
      [](const auto& held) -> std::string {
        using T = std::decay_t<decltype(held)>;
        if constexpr (std::is_same_v<T, std::nullptr_t>) {
          return "null";
        } else if constexpr (std::is_same_v<T, bool>) {
          return held ? "true" : "false";
        } else if constexpr (std::is_same_v<T, double>) {
          return format_number(held);
        } else if constexpr (std::is_same_v<T, std::string>) {
          return escape(held);
        } else if constexpr (std::is_same_v<T, JsonArray>) {
          std::string out = "[";
          for (std::size_t i = 0; i < held.size(); ++i) {
            if (i) out += ", ";
            out += held[i].dump();
          }
          return out + "]";
        } else {
          std::string out = "{";
          bool first = true;
          for (const auto& [key, value] : held) {
            if (!first) out += ", ";
            first = false;
            out += escape(key) + ": " + value.dump();
          }
          return out + "}";
        }
      },
      value_);
}

Json Json::parse(const std::string& text) { return Parser(text).parse(); }

}  // namespace teleop

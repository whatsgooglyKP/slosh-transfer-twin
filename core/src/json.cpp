#include "slosh/json.hpp"

#include <cctype>
#include <cmath>

#include "slosh/status.hpp"

namespace slosh {
namespace {

class Parser {
 public:
  explicit Parser(const std::string& text) : text_(text) {}

  JsonValue parse() {
    skip();
    JsonValue value = parse_value();
    skip();
    require(pos_ == text_.size(), "trailing characters after JSON value");
    return value;
  }

 private:
  const std::string& text_;
  size_t pos_ = 0;

  void skip() {
    while (pos_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[pos_]))) {
      ++pos_;
    }
  }

  char peek() const {
    require(pos_ < text_.size(), "unexpected end of JSON");
    return text_[pos_];
  }

  char take() {
    const char c = peek();
    ++pos_;
    return c;
  }

  void expect(char wanted) {
    require(take() == wanted, std::string("expected '") + wanted + "'");
  }

  JsonValue parse_value() {
    skip();
    const char c = peek();
    if (c == '{') {
      return parse_object();
    }
    if (c == '[') {
      return parse_array();
    }
    if (c == '"') {
      return JsonValue(parse_string());
    }
    if (c == 't' || c == 'f') {
      return parse_bool();
    }
    if (c == 'n') {
      parse_null();
      return JsonValue();
    }
    return JsonValue(parse_number());
  }

  JsonValue parse_object() {
    expect('{');
    std::map<std::string, JsonValue> fields;
    skip();
    if (peek() == '}') {
      take();
      return JsonValue::object(std::move(fields));
    }
    while (true) {
      skip();
      const std::string key = parse_string();
      skip();
      expect(':');
      fields.emplace(key, parse_value());
      skip();
      const char c = take();
      if (c == '}') {
        break;
      }
      require(c == ',', "expected ',' or '}' in object");
    }
    return JsonValue::object(std::move(fields));
  }

  JsonValue parse_array() {
    expect('[');
    std::vector<JsonValue> items;
    skip();
    if (peek() == ']') {
      take();
      return JsonValue::array(std::move(items));
    }
    while (true) {
      items.push_back(parse_value());
      skip();
      const char c = take();
      if (c == ']') {
        break;
      }
      require(c == ',', "expected ',' or ']' in array");
    }
    return JsonValue::array(std::move(items));
  }

  std::string parse_string() {
    expect('"');
    std::string out;
    while (true) {
      require(pos_ < text_.size(), "unterminated JSON string");
      const char c = text_[pos_++];
      if (c == '"') {
        break;
      }
      if (c == '\\') {
        require(pos_ < text_.size(), "unterminated JSON escape");
        const char esc = text_[pos_++];
        switch (esc) {
          case '"':
          case '\\':
          case '/':
            out.push_back(esc);
            break;
          case 'b':
            out.push_back('\b');
            break;
          case 'f':
            out.push_back('\f');
            break;
          case 'n':
            out.push_back('\n');
            break;
          case 'r':
            out.push_back('\r');
            break;
          case 't':
            out.push_back('\t');
            break;
          default:
            throw InputError("unsupported JSON escape");
        }
      } else {
        out.push_back(c);
      }
    }
    return out;
  }

  double parse_number() {
    const size_t start = pos_;
    if (peek() == '-') {
      ++pos_;
    }
    require(pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_])),
            "invalid JSON number");
    if (text_[pos_] == '0') {
      ++pos_;
    } else {
      while (pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_]))) {
        ++pos_;
      }
    }
    if (pos_ < text_.size() && text_[pos_] == '.') {
      ++pos_;
      require(pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_])),
              "invalid JSON fraction");
      while (pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_]))) {
        ++pos_;
      }
    }
    if (pos_ < text_.size() && (text_[pos_] == 'e' || text_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < text_.size() && (text_[pos_] == '+' || text_[pos_] == '-')) {
        ++pos_;
      }
      require(pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_])),
              "invalid JSON exponent");
      while (pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_]))) {
        ++pos_;
      }
    }
    const double value = std::stod(text_.substr(start, pos_ - start));
    require(std::isfinite(value), "JSON number must be finite");
    return value;
  }

  JsonValue parse_bool() {
    if (text_.compare(pos_, 4, "true") == 0) {
      pos_ += 4;
      return JsonValue(true);
    }
    if (text_.compare(pos_, 5, "false") == 0) {
      pos_ += 5;
      return JsonValue(false);
    }
    throw InputError("invalid JSON boolean");
  }

  void parse_null() {
    require(text_.compare(pos_, 4, "null") == 0, "invalid JSON null");
    pos_ += 4;
  }
};

}  // namespace

bool JsonValue::as_bool() const {
  require(kind_ == Kind::kBool, "JSON value is not a boolean");
  return bool_;
}

double JsonValue::as_number() const {
  require(kind_ == Kind::kNumber, "JSON value is not a number");
  return number_;
}

const std::string& JsonValue::as_string() const {
  require(kind_ == Kind::kString, "JSON value is not a string");
  return string_;
}

const std::vector<JsonValue>& JsonValue::as_array() const {
  require(kind_ == Kind::kArray, "JSON value is not an array");
  return array_;
}

const std::map<std::string, JsonValue>& JsonValue::as_object() const {
  require(kind_ == Kind::kObject, "JSON value is not an object");
  return object_;
}

bool JsonValue::has(const std::string& key) const {
  return kind_ == Kind::kObject && object_.find(key) != object_.end();
}

const JsonValue& JsonValue::at(const std::string& key) const {
  require(has(key), "missing JSON key: " + key);
  return object_.at(key);
}

double JsonValue::number_or(const std::string& key, double fallback) const {
  if (!has(key)) {
    return fallback;
  }
  return at(key).as_number();
}

std::string JsonValue::string_or(const std::string& key, const std::string& fallback) const {
  if (!has(key)) {
    return fallback;
  }
  return at(key).as_string();
}

bool JsonValue::bool_or(const std::string& key, bool fallback) const {
  if (!has(key)) {
    return fallback;
  }
  return at(key).as_bool();
}

JsonValue JsonValue::parse(const std::string& text) { return Parser(text).parse(); }

JsonValue JsonValue::object(std::map<std::string, JsonValue> fields) {
  JsonValue value;
  value.kind_ = Kind::kObject;
  value.object_ = std::move(fields);
  return value;
}

JsonValue JsonValue::array(std::vector<JsonValue> items) {
  JsonValue value;
  value.kind_ = Kind::kArray;
  value.array_ = std::move(items);
  return value;
}

}  // namespace slosh

#include "hm3d/json.hpp"

#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace hm3d {

namespace {

class Parser {
public:
    explicit Parser(const std::string& s) : s_(s) {}

    JsonValue parse() {
        skip_ws();
        JsonValue v = parse_value();
        skip_ws();
        if (pos_ != s_.size()) {
            throw std::runtime_error("Unexpected trailing characters in JSON");
        }
        return v;
    }

private:
    void skip_ws() {
        while (pos_ < s_.size() && std::isspace(static_cast<unsigned char>(s_[pos_]))) {
            ++pos_;
        }
    }

    char peek() const {
        if (pos_ >= s_.size()) {
            throw std::runtime_error("Unexpected end of JSON");
        }
        return s_[pos_];
    }

    JsonValue parse_value() {
        skip_ws();
        const char c = peek();
        if (c == '{') return parse_object();
        if (c == '[') return parse_array();
        if (c == '"') return JsonValue{parse_string()};
        if (c == 't' || c == 'f') return parse_bool();
        if (c == 'n') return parse_null();
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c))) return parse_number();
        throw std::runtime_error(std::string("Unexpected JSON token: ") + c);
    }

    JsonValue parse_object() {
        ++pos_;  // '{'
        JsonValue::Object obj;
        skip_ws();
        if (peek() == '}') {
            ++pos_;
            return JsonValue{std::move(obj)};
        }
        while (true) {
            skip_ws();
            if (peek() != '"') {
                throw std::runtime_error("Expected string key in JSON object");
            }
            std::string key = parse_string();
            skip_ws();
            if (peek() != ':') {
                throw std::runtime_error("Expected ':' in JSON object");
            }
            ++pos_;
            JsonValue val = parse_value();
            obj.emplace(std::move(key), std::move(val));
            skip_ws();
            const char sep = peek();
            if (sep == '}') {
                ++pos_;
                break;
            }
            if (sep != ',') {
                throw std::runtime_error("Expected ',' or '}' in JSON object");
            }
            ++pos_;
        }
        return JsonValue{std::move(obj)};
    }

    JsonValue parse_array() {
        ++pos_;  // '['
        JsonValue::Array arr;
        skip_ws();
        if (peek() == ']') {
            ++pos_;
            return JsonValue{std::move(arr)};
        }
        while (true) {
            arr.push_back(parse_value());
            skip_ws();
            const char sep = peek();
            if (sep == ']') {
                ++pos_;
                break;
            }
            if (sep != ',') {
                throw std::runtime_error("Expected ',' or ']' in JSON array");
            }
            ++pos_;
        }
        return JsonValue{std::move(arr)};
    }

    std::string parse_string() {
        ++pos_;  // '"'
        std::string out;
        while (pos_ < s_.size()) {
            const char c = s_[pos_++];
            if (c == '"') {
                return out;
            }
            if (c == '\\') {
                if (pos_ >= s_.size()) throw std::runtime_error("Unterminated escape in JSON string");
                const char esc = s_[pos_++];
                switch (esc) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    default: out.push_back(esc); break;
                }
            } else {
                out.push_back(c);
            }
        }
        throw std::runtime_error("Unterminated JSON string");
    }

    JsonValue parse_bool() {
        if (s_.compare(pos_, 4, "true") == 0) {
            pos_ += 4;
            return JsonValue{true};
        }
        if (s_.compare(pos_, 5, "false") == 0) {
            pos_ += 5;
            return JsonValue{false};
        }
        throw std::runtime_error("Invalid boolean literal in JSON");
    }

    JsonValue parse_null() {
        if (s_.compare(pos_, 4, "null") == 0) {
            pos_ += 4;
            return JsonValue{nullptr};
        }
        throw std::runtime_error("Invalid null literal in JSON");
    }

    JsonValue parse_number() {
        const char* start = s_.c_str() + pos_;
        char* end = nullptr;
        const double val = std::strtod(start, &end);
        if (end == start) {
            throw std::runtime_error("Invalid number in JSON");
        }
        pos_ = static_cast<size_t>(end - s_.c_str());
        return JsonValue{val};
    }

    const std::string& s_;
    size_t pos_{0};
};

}  // namespace

JsonValue parse_json(const std::string& text) {
    Parser p(text);
    return p.parse();
}

JsonValue parse_json_file(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs) {
        throw std::runtime_error("Cannot open JSON file: " + path);
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    return parse_json(ss.str());
}

}  // namespace hm3d

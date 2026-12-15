#pragma once

#include <map>
#include <string>
#include <variant>
#include <vector>

namespace hm3d {

struct JsonValue {
    using Object = std::map<std::string, JsonValue>;
    using Array = std::vector<JsonValue>;
    using Storage = std::variant<std::nullptr_t, bool, double, std::string, Array, Object>;

    Storage data{nullptr};

    bool is_null() const { return std::holds_alternative<std::nullptr_t>(data); }
    bool is_bool() const { return std::holds_alternative<bool>(data); }
    bool is_number() const { return std::holds_alternative<double>(data); }
    bool is_string() const { return std::holds_alternative<std::string>(data); }
    bool is_array() const { return std::holds_alternative<Array>(data); }
    bool is_object() const { return std::holds_alternative<Object>(data); }

    bool as_bool() const { return std::get<bool>(data); }
    double as_number() const { return std::get<double>(data); }
    int as_int() const { return static_cast<int>(std::get<double>(data)); }
    const std::string& as_string() const { return std::get<std::string>(data); }
    const Array& as_array() const { return std::get<Array>(data); }
    const Object& as_object() const { return std::get<Object>(data); }

    bool has(const std::string& key) const {
        if (!is_object()) return false;
        const auto& obj = as_object();
        return obj.find(key) != obj.end();
    }

    const JsonValue& at(const std::string& key) const {
        return as_object().at(key);
    }
};

JsonValue parse_json(const std::string& text);
JsonValue parse_json_file(const std::string& path);

}  // namespace hm3d

#pragma once
/// @file json_parser.h
/// @brief Minimal recursive-descent JSON parser (no external dependency).
///
/// Handles the subset of JSON needed by the simulator: objects, arrays,
/// strings, numbers, booleans, and null.

#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

namespace json {

enum class Type { kNull, kBool, kNumber, kString, kArray, kObject };

struct Value {
    Type type = Type::kNull;
    double number = 0.0;
    bool boolean = false;
    std::string str;
    std::vector<Value> array;
    std::vector<std::pair<std::string, Value>> object;

    const Value& operator[](const char* key) const {
        for (const auto& kv : object)
            if (kv.first == key) return kv.second;
        static const Value null_val;
        return null_val;
    }

    const Value& operator[](std::size_t idx) const {
        if (idx < array.size()) return array[idx];
        static const Value null_val;
        return null_val;
    }

    [[nodiscard]] double num(double def = 0.0) const {
        return type == Type::kNumber ? number : def;
    }
    [[nodiscard]] bool bval(bool def = false) const {
        return type == Type::kBool ? boolean : def;
    }
    [[nodiscard]] const std::string& sval() const { return str; }
    [[nodiscard]] std::size_t size() const {
        return type == Type::kArray ? array.size() : 0;
    }
    [[nodiscard]] bool is_null() const { return type == Type::kNull; }
};

class Parser {
public:
    explicit Parser(const std::string& input) : s_(input) {}

    Value parse() {
        skip_ws();
        return parse_value();
    }

private:
    std::string s_;
    std::size_t pos_ = 0;

    char peek() const { return pos_ < s_.size() ? s_[pos_] : '\0'; }
    char next() { return pos_ < s_.size() ? s_[pos_++] : '\0'; }
    void skip_ws() {
        while (pos_ < s_.size() && (s_[pos_] == ' ' || s_[pos_] == '\n' ||
               s_[pos_] == '\r' || s_[pos_] == '\t'))
            pos_++;
    }

    Value parse_value() {
        skip_ws();
        char c = peek();
        if (c == '"') return parse_string();
        if (c == '{') return parse_object();
        if (c == '[') return parse_array();
        if (c == 't' || c == 'f') return parse_bool();
        if (c == 'n') { pos_ += 4; return {}; }
        return parse_number();
    }

    Value parse_string() {
        next(); // skip "
        Value v;
        v.type = Type::kString;
        while (pos_ < s_.size() && s_[pos_] != '"') {
            if (s_[pos_] == '\\') { pos_++; v.str += next(); }
            else v.str += next();
        }
        next(); // skip closing "
        return v;
    }

    Value parse_number() {
        std::size_t start = pos_;
        if (peek() == '-') pos_++;
        while (pos_ < s_.size() && (std::isdigit(static_cast<unsigned char>(s_[pos_])) ||
               s_[pos_] == '.' || s_[pos_] == 'e' || s_[pos_] == 'E' ||
               s_[pos_] == '+' || s_[pos_] == '-'))
            pos_++;
        Value v;
        v.type = Type::kNumber;
        v.number = std::stod(s_.substr(start, pos_ - start));
        return v;
    }

    Value parse_bool() {
        Value v;
        v.type = Type::kBool;
        if (peek() == 't') { v.boolean = true; pos_ += 4; }
        else { v.boolean = false; pos_ += 5; }
        return v;
    }

    Value parse_array() {
        next(); // skip [
        Value v;
        v.type = Type::kArray;
        skip_ws();
        if (peek() == ']') { next(); return v; }
        for (;;) {
            v.array.push_back(parse_value());
            skip_ws();
            if (peek() == ',') { next(); skip_ws(); }
            else break;
        }
        skip_ws();
        next(); // skip ]
        return v;
    }

    Value parse_object() {
        next(); // skip {
        Value v;
        v.type = Type::kObject;
        skip_ws();
        if (peek() == '}') { next(); return v; }
        for (;;) {
            auto key = parse_string();
            skip_ws();
            next(); // skip :
            auto val = parse_value();
            v.object.push_back({key.str, val});
            skip_ws();
            if (peek() == ',') { next(); skip_ws(); }
            else break;
        }
        skip_ws();
        next(); // skip }
        return v;
    }
};

} // namespace json

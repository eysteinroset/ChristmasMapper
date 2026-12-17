// Minimal JSON reader for the recording header and the code plan (no dependencies).
#pragma once
#include <cstdlib>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace m3d {

struct Json {
    enum Type { Null, Bool, Num, Str, Arr, Obj } type = Null;
    bool b = false;
    double num = 0;
    std::string str;
    std::vector<Json> arr;
    std::map<std::string, Json> obj;

    bool has(const std::string &k) const { return type == Obj && obj.count(k); }
    const Json &operator[](const std::string &k) const {
        static const Json null;
        auto it = obj.find(k);
        return it == obj.end() ? null : it->second;
    }
    double number(double def = 0) const { return type == Num ? num : def; }
    std::string text(const std::string &def = "") const {
        if (type == Str) return str;
        if (type == Num) {
            char buf[32];
            snprintf(buf, sizeof buf, "%g", num);
            return buf;
        }
        return def;
    }

    static Json parse(const std::string &s) {
        size_t i = 0;
        Json j = value(s, i);
        return j;
    }

private:
    static void ws(const std::string &s, size_t &i) {
        while (i < s.size() && (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) i++;
    }
    static Json value(const std::string &s, size_t &i) {
        ws(s, i);
        if (i >= s.size()) throw std::runtime_error("json: unexpected end");
        Json j;
        char c = s[i];
        if (c == '{') {
            j.type = Obj;
            i++;
            ws(s, i);
            if (s[i] == '}') { i++; return j; }
            while (true) {
                ws(s, i);
                std::string k = string(s, i);
                ws(s, i);
                if (s[i] != ':') throw std::runtime_error("json: expected :");
                i++;
                j.obj[k] = value(s, i);
                ws(s, i);
                if (s[i] == ',') { i++; continue; }
                if (s[i] == '}') { i++; return j; }
                throw std::runtime_error("json: expected , or }");
            }
        }
        if (c == '[') {
            j.type = Arr;
            i++;
            ws(s, i);
            if (s[i] == ']') { i++; return j; }
            while (true) {
                j.arr.push_back(value(s, i));
                ws(s, i);
                if (s[i] == ',') { i++; continue; }
                if (s[i] == ']') { i++; return j; }
                throw std::runtime_error("json: expected , or ]");
            }
        }
        if (c == '"') {
            j.type = Str;
            j.str = string(s, i);
            return j;
        }
        if (s.compare(i, 4, "true") == 0) { i += 4; j.type = Bool; j.b = true; return j; }
        if (s.compare(i, 5, "false") == 0) { i += 5; j.type = Bool; return j; }
        if (s.compare(i, 4, "null") == 0) { i += 4; return j; }
        char *end;
        j.num = strtod(s.c_str() + i, &end);
        if (end == s.c_str() + i) throw std::runtime_error("json: bad value");
        i = end - s.c_str();
        j.type = Num;
        return j;
    }
    static std::string string(const std::string &s, size_t &i) {
        if (s[i] != '"') throw std::runtime_error("json: expected string");
        i++;
        std::string out;
        while (i < s.size() && s[i] != '"') {
            if (s[i] == '\\' && i + 1 < s.size()) {
                char e = s[++i];
                if (e == 'n') out += '\n';
                else if (e == 't') out += '\t';
                else if (e == 'u') { out += '?'; i += 4; }
                else out += e;
            } else {
                out += s[i];
            }
            i++;
        }
        i++;
        return out;
    }
};

}  // namespace m3d

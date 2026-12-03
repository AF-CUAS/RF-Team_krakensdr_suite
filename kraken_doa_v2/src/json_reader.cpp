#include "json_reader.hpp"

#include <cstdint>
#include <cstdlib>
#include <string>
#include <utility>

namespace geo {

// ---------------------------------------------------------------------------
// JSON
// ---------------------------------------------------------------------------
const Json* Json::get(const std::string& key) const {
    for (const auto& kv : o)
        if (kv.first == key) return &kv.second;
    return nullptr;
}

std::string Json::str(const std::string& key) const {
    const Json* v = get(key);
    return v && v->type == STR ? v->s : std::string();
}

namespace {
struct Parser {
    const std::string& t;
    size_t p = 0;
    int depth = 0;
    void ws() { while (p < t.size() && (t[p] == ' ' || t[p] == '\n' || t[p] == '\r' || t[p] == '\t')) p++; }
    static void utf8(std::string& o, uint32_t c) {
        if (c < 0x80) o += static_cast<char>(c);
        else if (c < 0x800) { o += static_cast<char>(0xC0 | (c >> 6)); o += static_cast<char>(0x80 | (c & 0x3F)); }
        else if (c < 0x10000) {
            o += static_cast<char>(0xE0 | (c >> 12));
            o += static_cast<char>(0x80 | ((c >> 6) & 0x3F));
            o += static_cast<char>(0x80 | (c & 0x3F));
        } else {
            o += static_cast<char>(0xF0 | (c >> 18));
            o += static_cast<char>(0x80 | ((c >> 12) & 0x3F));
            o += static_cast<char>(0x80 | ((c >> 6) & 0x3F));
            o += static_cast<char>(0x80 | (c & 0x3F));
        }
    }
    bool str(std::string& o) {
        if (p >= t.size() || t[p] != '"') return false;
        p++;
        while (p < t.size() && t[p] != '"') {
            if (t[p] == '\\') {
                if (++p >= t.size()) return false;
                char e = t[p++];
                switch (e) {
                    case 'n': o += '\n'; break;
                    case 't': o += '\t'; break;
                    case 'r': o += '\r'; break;
                    case 'b': o += '\b'; break;
                    case 'f': o += '\f'; break;
                    case 'u': {
                        if (p + 4 > t.size()) return false;
                        uint32_t c = static_cast<uint32_t>(strtoul(t.substr(p, 4).c_str(), nullptr, 16));
                        p += 4;
                        if (c >= 0xD800 && c < 0xDC00 && p + 6 <= t.size() && t[p] == '\\' && t[p + 1] == 'u') {
                            uint32_t lo = static_cast<uint32_t>(strtoul(t.substr(p + 2, 4).c_str(), nullptr, 16));
                            p += 6;
                            c = 0x10000 + ((c - 0xD800) << 10) + (lo - 0xDC00);
                        }
                        utf8(o, c);
                        break;
                    }
                    default: o += e;
                }
            } else {
                o += t[p++];
            }
        }
        if (p >= t.size()) return false;
        p++;
        return true;
    }
    bool val(Json& v) {
        if (++depth > 64) return false;
        ws();
        if (p >= t.size()) return false;
        bool ok = true;
        const char c = t[p];
        if (c == '{') {
            v.type = Json::OBJ;
            p++;
            ws();
            if (p < t.size() && t[p] == '}') { p++; depth--; return true; }
            for (;;) {
                ws();
                std::string k;
                if (!str(k)) return false;
                ws();
                if (p >= t.size() || t[p] != ':') return false;
                p++;
                Json x;
                if (!val(x)) return false;
                v.o.emplace_back(std::move(k), std::move(x));
                ws();
                if (p < t.size() && t[p] == ',') { p++; continue; }
                if (p < t.size() && t[p] == '}') { p++; break; }
                return false;
            }
        } else if (c == '[') {
            v.type = Json::ARR;
            p++;
            ws();
            if (p < t.size() && t[p] == ']') { p++; depth--; return true; }
            for (;;) {
                Json x;
                if (!val(x)) return false;
                v.a.push_back(std::move(x));
                ws();
                if (p < t.size() && t[p] == ',') { p++; continue; }
                if (p < t.size() && t[p] == ']') { p++; break; }
                return false;
            }
        } else if (c == '"') {
            v.type = Json::STR;
            ok = str(v.s);
        } else if (t.compare(p, 4, "true") == 0) { v.type = Json::BOOL; v.b = true; p += 4; }
        else if (t.compare(p, 5, "false") == 0) { v.type = Json::BOOL; p += 5; }
        else if (t.compare(p, 4, "null") == 0) { v.type = Json::NUL; p += 4; }
        else {
            char* e = nullptr;
            v.type = Json::NUM;
            v.n = strtod(t.c_str() + p, &e);
            if (!e || e == t.c_str() + p) return false;
            p = static_cast<size_t>(e - t.c_str());
        }
        depth--;
        return ok;
    }
};
}  // namespace

bool json_parse(const std::string& text, Json* out) {
    Parser ps{text};
    *out = Json();
    if (!ps.val(*out)) return false;
    ps.ws();
    return ps.p == text.size();
}

}  // namespace geo

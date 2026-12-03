#pragma once

// A minimal JSON reader (settings files, the AI assistant's tool arguments,
// saved frequencies ...). Namespace geo: it began as the reader of the
// address lookups' answers (removed 2026-12-02 with the incident map).

#include <string>
#include <utility>
#include <vector>

namespace geo {

struct Json {
    enum Type { NUL, BOOL, NUM, STR, ARR, OBJ } type = NUL;
    bool b = false;
    double n = 0;
    std::string s;
    std::vector<Json> a;
    std::vector<std::pair<std::string, Json>> o;
    const Json* get(const std::string& key) const;
    std::string str(const std::string& key) const;   // "" if missing / not a string
};
bool json_parse(const std::string& text, Json* out);

}  // namespace geo

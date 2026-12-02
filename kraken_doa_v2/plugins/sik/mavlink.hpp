#pragma once
// MAVLink 1 / 2 frames inside a byte block (mavlink.io: frame layout, X.25 CRC,
// message definitions). Only frames whose CRC (with the message's CRC_EXTRA)
// passes are returned.
#include "mav_crc.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace mav {

struct Frame {
    int sys = 0, comp = 0;
    uint32_t id = 0;
    std::vector<uint8_t> pl;        // padded to 64 bytes (MAVLink 2 cuts trailing zeros)
};

inline int crc_extra(uint32_t id) {
    for (const CrcExtra& e : CRC_EXTRA)
        if (e.id == id) return e.extra;
    return -1;
}
inline uint16_t crc_x25(const uint8_t* p, size_t n, int extra) {
    uint16_t c = 0xFFFF;
    auto add = [&](uint8_t b) {
        uint8_t t = static_cast<uint8_t>(b ^ (c & 0xFF));
        t = static_cast<uint8_t>(t ^ (t << 4));
        c = static_cast<uint16_t>((c >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4));
    };
    for (size_t i = 0; i < n; i++) add(p[i]);
    add(static_cast<uint8_t>(extra));
    return c;
}

inline std::vector<Frame> find(const uint8_t* b, size_t n) {
    std::vector<Frame> out;
    for (size_t i = 0; i + 8 <= n;) {
        const bool v1 = b[i] == 0xFE, v2 = b[i] == 0xFD;
        const size_t hdr = v2 ? 10 : 6, len = i + 1 < n ? b[i + 1] : 0;
        if ((!v1 && !v2) || i + hdr + len + 2 > n) { i++; continue; }
        const uint8_t* h = b + i;
        const uint32_t id = v2 ? h[7] | h[8] << 8 | static_cast<uint32_t>(h[9]) << 16 : h[5];
        const int ex = crc_extra(id);
        const uint8_t* c = h + hdr + len;
        if (ex < 0 || crc_x25(h + 1, hdr - 1 + len, ex) != (c[0] | c[1] << 8)) { i++; continue; }
        Frame f;
        f.sys = v2 ? h[5] : h[3];
        f.comp = v2 ? h[6] : h[4];
        f.id = id;
        f.pl.assign(h + hdr, h + hdr + len);
        if (f.pl.size() < 64) f.pl.resize(64, 0);
        out.push_back(std::move(f));
        i += hdr + len + 2 + (v2 && (h[2] & 1) ? 13 : 0);   // a signature follows
    }
    return out;
}

struct Info {
    int type = -1, autopilot = -1;
    bool armed = false;
    double lat = NAN, lon = NAN;
    float alt = NAN, height = NAN, speed = NAN, heading = NAN;
    std::string text;
};

inline int32_t i32(const uint8_t* p) { int32_t v; std::memcpy(&v, p, 4); return v; }
inline int16_t i16(const uint8_t* p) { int16_t v; std::memcpy(&v, p, 2); return v; }
inline uint16_t u16(const uint8_t* p) { uint16_t v; std::memcpy(&v, p, 2); return v; }
inline float f32(const uint8_t* p) { float v; std::memcpy(&v, p, 4); return v; }

inline void position(Info& m, int32_t la, int32_t lo) {
    if ((la || lo) && la >= -900000000 && la <= 900000000 && lo >= -1800000000 && lo <= 1800000000) {
        m.lat = la * 1e-7;
        m.lon = lo * 1e-7;
    }
}

inline Info info(const Frame& f) {
    Info m;
    const uint8_t* p = f.pl.data();
    switch (f.id) {
        case 0:                                 // HEARTBEAT
            m.type = p[4];
            m.autopilot = p[5];
            m.armed = (p[6] & 0x80) != 0;
            break;
        case 24:                                // GPS_RAW_INT
            if (p[28] < 2) break;               // no fix
            position(m, i32(p + 8), i32(p + 12));
            m.alt = i32(p + 16) * 1e-3f;
            if (u16(p + 24) != 0xFFFF) m.speed = u16(p + 24) * 0.01f;
            break;
        case 33:                                // GLOBAL_POSITION_INT
            position(m, i32(p + 4), i32(p + 8));
            m.alt = i32(p + 12) * 1e-3f;
            m.height = i32(p + 16) * 1e-3f;
            m.speed = std::hypot(static_cast<float>(i16(p + 20)), static_cast<float>(i16(p + 22))) * 0.01f;
            if (u16(p + 26) < 36000) m.heading = u16(p + 26) * 0.01f;
            break;
        case 74:                                // VFR_HUD
            if (std::isfinite(f32(p + 4))) m.speed = f32(p + 4);
            if (i16(p + 16) >= 0 && i16(p + 16) < 360) m.heading = i16(p + 16);
            break;
        case 253:                               // STATUSTEXT
            m.text.assign(reinterpret_cast<const char*>(p + 1), strnlen(reinterpret_cast<const char*>(p + 1), 50));
            break;
        default: break;
    }
    return m;
}

inline const char* type_name(int t) {
    switch (t) {                                // MAV_TYPE
        case -1: return "";
        case 0: return "generic";
        case 1: return "fixed wing";
        case 2: return "quadcopter";
        case 3: return "coaxial helicopter";
        case 4: return "helicopter";
        case 5: return "antenna tracker";
        case 6: return "ground station";
        case 7: return "airship";
        case 8: return "balloon";
        case 9: return "rocket";
        case 10: return "ground rover";
        case 11: return "boat";
        case 12: return "submarine";
        case 13: return "hexacopter";
        case 14: return "octocopter";
        case 15: return "tricopter";
        case 16: return "flapping wing";
        case 18: return "onboard controller";
        case 19: case 20: case 21: case 22: case 23: case 24: case 25: return "VTOL";
        case 26: return "gimbal";
        case 27: return "ADS-B receiver";
        case 29: return "dodecarotor";
        case 30: return "camera";
        default: return "other";
    }
}
inline const char* autopilot_name(int a) {
    switch (a) {                                // MAV_AUTOPILOT
        case -1: return "";
        case 0: return "generic";
        case 3: return "ArduPilot";
        case 8: return "none (ground station)";
        case 12: return "PX4";
        default: return "other";
    }
}

}  // namespace mav

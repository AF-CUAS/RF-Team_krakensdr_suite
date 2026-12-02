#include "doa_logger.hpp"
#include "playback.hpp"

#include "globals.hpp"
#include "config.hpp"
#include "types.hpp"
#include "channel_manager.hpp"
#include "decimator_manager.hpp"
#include "scanner_manager.hpp"
#include "station_info.hpp"
#include "signal_processing/music_processor.hpp"
#include "signal_processing/fft_processor.hpp"
#include "utils/fs_compat.hpp"
#include "utils/json_escape.hpp"
#include "utils/disk_util.hpp"

#include <sqlite3.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <sys/stat.h>
#include <unistd.h>

using namespace std;

// Single global instance.
DoaLogger doa_logger;

// ---------------------------------------------------------------------------
// Shared DoA capture / formatting (one source of truth with DOA_value.html)
// ---------------------------------------------------------------------------

bool doa_is_calibrating() {
    // "Retune calibration in progress": while the server retunes it pulses the
    // noise source and bearings computed on that data are garbage. Gate ONLY on
    // the noise source (+ a short hold for bursts between polls), matching the
    // DOA_value.html handler. Steady-state DoA reports phase_state 4, so a
    // phase_state test would wrongly freeze everything.
    return scanner_manager.isNoiseRecentlyActive();
}

float vfo_power_dbfs(int tuner_channel, float offset_hz, int bandwidth_hz) {
    const int ch = multi_tuner_mode() ? tuner_channel : active_channel.load(std::memory_order_relaxed);
    return std::clamp(FFTProcessor::get_peak_magnitude_in_range(ch, offset_hz,
                                                                static_cast<float>(bandwidth_hz)),
                      -100.0f, 0.0f);
}

std::vector<DoaRecord> capture_doa_records() {
    std::vector<DoaRecord> out;

    int64_t timestamp = chrono::duration_cast<chrono::milliseconds>(
        chrono::system_clock::now().time_since_epoch()).count();

    // Station identity + effective location (resolved from the selected source).
    StationLocation sl = station_info.resolve();
    double doa_gps_heading = (sl.heading_valid && !sl.from_compass) ? sl.heading : 0.0;
    double doa_compass_heading = (sl.heading_valid && sl.from_compass) ? sl.heading : 0.0;
    const char* doa_heading_sensor = sl.from_compass ? "Compass" : "GPS";

    // CSV-safe callsign: commas/newlines would corrupt the record.
    std::string station_id_csv = sl.id;
    for (char& c : station_id_csv)
        if (c == ',' || c == '\n' || c == '\r') c = ' ';

    auto all_decimators = decimator_manager.getAllDecimators();

    for (const auto& dec : all_decimators) {
        if (!dec || !dec->music_processor || dec->being_deleted.load()) continue;
        if (!dec->music_processor->isEnabled()) continue;
        if (dec->music_processor->isResultStale()) continue;  // bearing from before a retune / VFO move

        auto [bearing, confidence] = dec->music_processor->getPeakAngleWithConfidence();
        if (bearing < 0) continue;

        auto spectrum = dec->music_processor->getPseudospectrum();
        int num_angles = dec->music_processor->getNumAngles();
        if (static_cast<int>(spectrum.size()) != num_angles || num_angles <= 0) continue;

        float eigen_ratio = dec->music_processor->getEigenvalueRatio();
        float power_db = 10.0f * std::log10(std::max(eigen_ratio, 0.001f));

        // Field 4 is the passband's peak in dBFS (V1's value; the Android app
        // maps it to its tone and power trend), not the eigenvalue ratio
        const int active_ch = active_channel.load();
        const float legacy_power_db = vfo_power_dbfs(
            dec->tuner_channel.load(std::memory_order_relaxed), dec->frequency_offset_hz,
            dec->bandwidth_hz.load(std::memory_order_relaxed));

        float center_freq = ChannelManager::get_frequency(active_ch);
        float freq_hz = center_freq + dec->frequency_offset_hz;

        const char* ant_type;
        switch (dec->music_processor->getArrayTopology()) {
            case ArrayTopology::UCA: ant_type = "UCA"; break;
            case ArrayTopology::ULA: ant_type = "ULA"; break;
            default: ant_type = "Custom"; break;
        }

        // Unit-circle -> compass sense, keeping the sub-degree interpolated value
        float app_bearing = 360.0f - bearing;
        if (app_bearing >= 360.0f) app_bearing -= 360.0f;
        if (app_bearing < 0.0f) app_bearing = 0.0f;

        // The legacy DOA_value.html / CSV format is fixed at one value per
        // integer degree (360 total): the KrakenSDR Android app parses exactly
        // 360 spectrum values and breaks on anything else. MUSIC may run at a
        // finer angular resolution (num_angles > 360, e.g. 3600 at 0.1 deg), so
        // resample the pseudospectrum onto the 360-point integer-degree grid.
        // At 1 deg resolution num_angles is already 360 and idx == d, so this is
        // an exact passthrough (output stays byte-identical to before).
        constexpr int LEGACY_ANGLES = 360;
        double max_amp = spectrum.cwiseAbs().maxCoeff();
        std::vector<double> doa_log(LEGACY_ANGLES);
        double min_log = 0.0;
        for (int d = 0; d < LEGACY_ANGLES; d++) {
            int idx = static_cast<int>(std::lround(
                static_cast<double>(d) * num_angles / LEGACY_ANGLES));
            if (idx >= num_angles) idx -= num_angles;  // wrap (360 deg == 0 deg)
            double val = (max_amp > 1e-15) ? (std::abs(spectrum(idx)) / max_amp)
                                           : std::abs(spectrum(idx));
            double log_val = 10.0 * std::log10(std::max(val, 1e-10));
            if (log_val < -100.0) log_val = -100.0;
            doa_log[d] = log_val;
            if (d == 0 || log_val < min_log) min_log = log_val;
        }
        double shift = std::abs(min_log);

        DoaRecord rec;
        rec.timestamp_ms = timestamp;
        rec.source_stamp_ms = dec->music_processor->getResultStampMs();
        rec.decimator_id = dec->id;
        rec.app_bearing = app_bearing;
        rec.confidence = confidence;
        rec.power_db = power_db;
        rec.legacy_power_db = legacy_power_db;
        rec.freq_hz = static_cast<uint64_t>(freq_hz);
        rec.antenna = ant_type;
        rec.station_id_csv = station_id_csv;
        rec.lat = sl.lat;
        rec.lon = sl.lon;
        rec.gps_heading = doa_gps_heading;
        rec.compass_heading = doa_compass_heading;
        rec.heading_sensor = doa_heading_sensor;
        rec.spectrum.resize(LEGACY_ANGLES);
        for (int i = 0; i < LEGACY_ANGLES; i++) rec.spectrum[i] = doa_log[i] + shift;

        out.push_back(std::move(rec));
    }

    return out;
}

std::string format_doa_csv_line(const DoaRecord& rec) {
    // Station location block (positions 9-13): lat, lon, gps_heading,
    // compass_heading, heading_sensor. Lat/lon at 6dp, headings at 1dp.
    std::ostringstream gps_ss;
    gps_ss << std::fixed << std::setprecision(6) << rec.lat << ", " << rec.lon
           << ", " << std::setprecision(1) << rec.gps_heading << ", "
           << rec.compass_heading << ", " << rec.heading_sensor;

    // LEGACY FORMAT LOCK: the KrakenSDR Android app parses this line (served
    // verbatim on DOA_value.html), so the bearing stays an INTEGER degree
    // exactly as the original krakensdr_doa software emitted it. The
    // sub-degree interpolated bearing is preserved in rec.app_bearing and in
    // the SQLite log; only this text format rounds.
    int legacy_bearing = static_cast<int>(std::lround(rec.app_bearing)) % 360;

    // Legacy records identify the source MUSIC frame, not the polling request.
    const int64_t legacy_timestamp =
        rec.source_stamp_ms > 0 ? rec.source_stamp_ms : rec.timestamp_ms;

    std::ostringstream line;
    line << std::fixed;
    line << legacy_timestamp << ", "
         << legacy_bearing << ", "
         << std::setprecision(2) << rec.confidence << ", "
         << std::setprecision(1) << rec.legacy_power_db << ", "
         << rec.freq_hz << ", "
         << rec.antenna << ", 0, " << rec.station_id_csv << ", "
         << gps_ss.str() << ", R, R, R, R";

    for (double v : rec.spectrum) {
        line << ", " << std::setprecision(2) << v;
    }
    line << " \n";
    return line.str();
}

// ---------------------------------------------------------------------------
// Recordings folder management (fixed "doa_recordings/" under the working dir)
// ---------------------------------------------------------------------------

std::string doa_recordings_dir() {
    std::error_code ec;
    std::filesystem::path dir = std::filesystem::current_path(ec) / "doa_recordings";
    std::filesystem::create_directories(dir, ec);
    return dir.string();
}

std::string doa_sanitize_filename(const std::string& name) {
    // Keep only the final path component and reject anything that could escape
    // the recordings folder or create hidden/odd files.
    std::filesystem::path p(name);
    std::string base = p.filename().string();
    if (base.empty() || base == "." || base == "..") return "";
    if (base.find('/') != std::string::npos || base.find('\\') != std::string::npos) return "";
    if (base[0] == '.') return "";  // no hidden files
    // Names reach browsers (the recordings list) and JSON; markup and quote
    // characters in a name were an HTML-injection route into every client.
    for (unsigned char c : base) {
        if (c < 0x20 || c == 0x7f) return "";
        if (std::strchr("\"'<>`&", c)) return "";
    }
    // Windows: no ':' (an alternate data stream), * ? |, trailing '.' / ' '
    // (another spelling of a name) or device names - "NUL" or "COM3" in the
    // folder is still that device. Always true on Linux.
    if (!fs_portable_name(base)) return "";
    return base;
}

std::vector<RecFile> doa_list_recordings() {
    std::vector<RecFile> out;
    std::error_code ec;
    std::filesystem::path dir = doa_recordings_dir();
    auto ends_with = [](const std::string& s, const char* suf) {
        size_t n = std::strlen(suf);
        return s.size() >= n && s.compare(s.size() - n, n, suf) == 0;
    };
    for (std::filesystem::directory_iterator it(dir,
             std::filesystem::directory_options::skip_permission_denied, ec), end;
         it != end; it.increment(ec)) {
        std::error_code fec;
        if (!it->is_regular_file(fec)) continue;
        std::string name = it->path().filename().string();
        // Hide SQLite sidecar / temp files; only the openable recordings show.
        if (ends_with(name, "-wal") || ends_with(name, "-shm") ||
            ends_with(name, "-journal") || ends_with(name, ".tmp")) continue;
        RecFile rf;
        rf.name = name;
        auto sz = it->file_size(fec);
        rf.size = fec ? 0 : static_cast<uint64_t>(sz);
        struct stat stt;
        if (::stat(it->path().string().c_str(), &stt) == 0)   // Windows: path::c_str() is wchar_t
            rf.mtime_ms = static_cast<int64_t>(stt.st_mtime) * 1000;
        out.push_back(std::move(rf));
    }
    std::sort(out.begin(), out.end(),
              [](const RecFile& a, const RecFile& b) { return a.mtime_ms > b.mtime_ms; });  // newest first
    return out;
}

bool doa_delete_recording(const std::string& name) {
    std::string base = doa_sanitize_filename(name);
    if (base.empty()) return false;
    std::error_code ec;
    std::filesystem::path dir = doa_recordings_dir();
    bool removed = std::filesystem::remove(dir / base, ec);
    // Best-effort cleanup of SQLite sidecars.
    std::filesystem::remove(dir / (base + "-wal"), ec);
    std::filesystem::remove(dir / (base + "-shm"), ec);
    return removed;
}

// ---------------------------------------------------------------------------
// Upload of a DoA log into doa_recordings/ (POST /recordings_upload/<name>)
// ---------------------------------------------------------------------------

struct DoaUpload {
    std::string name;              // as asked; the final name is picked at the end
    std::string part;              // hidden ".upload-<ms>-<name>.tmp": never listed or served
    uint64_t length = 0, got = 0;
    FILE* f = nullptr;
    std::mutex mu;
    std::condition_variable cv;
    std::deque<std::string> q;
    uint64_t queued = 0;
    bool finish = false, abort = false, failed = false;
    std::string error;
    std::function<void()> on_drain;
    std::function<void(bool, std::string)> done;
    std::thread th;
};

namespace {
constexpr uint64_t DOA_UP_HIGH = 16u << 20, DOA_UP_LOW = 4u << 20;
std::mutex g_doa_up_name_mu;   // picking a free final name + the rename

bool doa_upload_name_ok(const std::string& n, std::string* base, std::string* ext) {
    if (n.empty() || n.size() > 128 || n[0] == '.' || n[0] == '-') return false;
    for (unsigned char c : n)
        if (!(std::isalnum(c) || c == '.' || c == '_' || c == '-')) return false;
    const size_t dot = n.rfind('.');
    if (dot == std::string::npos || dot == 0) return false;
    std::string e = n.substr(dot);
    for (auto& c : e) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    static const char* const ok[] = {".csv", ".txt", ".log", ".sqlite", ".sqlite3", ".db", ".db3"};
    if (std::find_if(std::begin(ok), std::end(ok), [&](const char* s) { return e == s; }) == std::end(ok)) return false;
    *base = n.substr(0, dot);
    *ext = n.substr(dot);
    return doa_sanitize_filename(n) == n;
}

// What the replay reads: an SQLite database, or text (CSV; UTF-16 with a BOM
// from a spreadsheet's "Unicode text")
bool doa_upload_content_ok(const std::string& path) {
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    unsigned char b[4096];
    const size_t n = std::fread(b, 1, sizeof b, f);
    std::fclose(f);
    if (n >= 16 && std::memcmp(b, "SQLite format 3", 16) == 0) return true;
    if (n >= 2 && ((b[0] == 0xFF && b[1] == 0xFE) || (b[0] == 0xFE && b[1] == 0xFF))) return true;
    if (n == 0) return false;
    return std::memchr(b, 0, n) == nullptr;
}

void doa_upload_main(DoaUpload* u) {
    uint64_t written = 0;
    for (;;) {
        std::string chunk;
        std::function<void()> drain;
        bool fin = false, ab = false;
        {
            std::unique_lock<std::mutex> lk(u->mu);
            u->cv.wait(lk, [&] { return !u->q.empty() || u->finish || u->abort; });
            ab = u->abort;
            if (!ab && !u->q.empty()) {
                chunk = std::move(u->q.front());
                u->q.pop_front();
            } else if (!ab) {
                fin = u->finish;
            }
        }
        if (ab) break;
        if (!chunk.empty()) {
            if (!u->failed && std::fwrite(chunk.data(), 1, chunk.size(), u->f) != chunk.size()) {
                std::lock_guard<std::mutex> lk(u->mu);
                u->failed = true;
                u->error = std::string("writing failed: ") + std::strerror(errno);
            }
            written += chunk.size();
            std::lock_guard<std::mutex> lk(u->mu);
            u->queued -= std::min<uint64_t>(u->queued, chunk.size());
            if (u->on_drain && u->queued < DOA_UP_LOW) drain = std::move(u->on_drain), u->on_drain = nullptr;
        }
        if (drain) drain();
        if (fin) break;
    }
    bool ok = false;
    std::string msg, final_name;
    {
        std::lock_guard<std::mutex> lk(u->mu);
        if (u->abort) msg = "aborted";
        else if (u->failed) msg = u->error;
        else if (written != u->length) msg = "the upload ended after " + std::to_string(written) + " of " + std::to_string(u->length) + " bytes";
    }
    if (u->f) {
        if (msg.empty() && (std::fflush(u->f) != 0 || fdatasync(fileno(u->f)) != 0))
            msg = std::string("writing failed: ") + std::strerror(errno);
        std::fclose(u->f);
        u->f = nullptr;
    }
    if (msg.empty() && !doa_upload_content_ok(u->part))
        msg = "not a DoA log (neither an SQLite database nor CSV text)";
    if (msg.empty()) {
        std::string base, ext;
        doa_upload_name_ok(u->name, &base, &ext);
        const std::filesystem::path dir = doa_recordings_dir();
        std::lock_guard<std::mutex> lk(g_doa_up_name_mu);
        std::error_code ec;
        final_name = u->name;
        for (int k = 2; std::filesystem::exists(dir / final_name, ec) && k < 1000; k++)
            final_name = base + "_" + std::to_string(k) + ext;
        if (std::filesystem::exists(dir / final_name, ec)) msg = "no free name for " + u->name;
        // fs_replace = rename() as on Linux; on Windows it also waits out a
        // virus scanner that still has the just-written file open
        else if (fs_replace(u->part, (dir / final_name).string()) != 0) msg = std::string("can't rename: ") + std::strerror(errno);
        else ok = true;
    }
    if (!ok) { std::error_code ec; std::filesystem::remove(u->part, ec); }
    if (ok) std::cout << "DoA log uploaded: " << final_name << " (" << written << " bytes)" << std::endl;
    else std::cerr << "DoA log upload " << u->name << " failed: " << msg << std::endl;
    auto done = std::move(u->done);
    const bool aborted = u->abort;
    std::thread self = std::move(u->th);
    self.detach();
    delete u;
    if (done && !aborted) done(ok, ok ? final_name : msg);
}
}  // namespace

DoaUpload* doa_upload_begin(const std::string& name, uint64_t length, std::string* status, std::string* err) {
    std::string base, ext;
    if (!doa_upload_name_ok(name, &base, &ext)) {
        *status = "400 Bad Request";
        *err = "only DoA logs (.csv .txt .log .sqlite .sqlite3 .db .db3; letters, digits, _ - .) can be uploaded";
        return nullptr;
    }
    if (length == 0) {
        *status = "411 Length Required";
        *err = "the upload needs a length";
        return nullptr;
    }
    if (length > DOA_UPLOAD_MAX) {
        *status = "413 Payload Too Large";
        *err = "logs up to 1 GB can be replayed";
        return nullptr;
    }
    const std::string dir = doa_recordings_dir();
    uint64_t fr = 0, tot = 0;
    constexpr uint64_t reserve = 512ull << 20;   // as the recorders keep free
    if (diskutil::disk_space(dir, &fr, &tot) && length + reserve > fr) {
        *status = "507 Insufficient Storage";
        *err = "not enough free space (" + std::to_string(fr >> 20) + " MB free, keeping 512 MB)";
        return nullptr;
    }
    auto* u = new DoaUpload;
    u->name = name;
    u->length = length;
    const int64_t ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    u->part = dir + "/.upload-" + std::to_string(ms) + "-" + name + ".tmp";
    u->f = std::fopen(u->part.c_str(), "wb");
    if (!u->f) {
        *status = "500 Internal Server Error";
        *err = std::string("can't create the file: ") + std::strerror(errno);
        delete u;
        return nullptr;
    }
    u->th = std::thread(doa_upload_main, u);
    return u;
}

bool doa_upload_data(DoaUpload* u, std::string_view chunk, bool* pause, std::string* err) {
    std::lock_guard<std::mutex> lk(u->mu);
    if (u->failed) return *err = u->error, false;
    u->got += chunk.size();
    if (u->got > u->length) return *err = "more data than announced", false;
    if (!chunk.empty()) {
        u->q.emplace_back(chunk);
        u->queued += chunk.size();
        u->cv.notify_all();
    }
    *pause = u->queued >= DOA_UP_HIGH;
    return true;
}

void doa_upload_on_drain(DoaUpload* u, std::function<void()> f) {
    bool now = false;
    {
        std::lock_guard<std::mutex> lk(u->mu);
        if (u->queued < DOA_UP_LOW) now = true;
        else u->on_drain = std::move(f);
    }
    if (now && f) f();
}

void doa_upload_finish(DoaUpload* u, std::function<void(bool, std::string)> done) {
    std::lock_guard<std::mutex> lk(u->mu);
    u->done = std::move(done);
    u->finish = true;
    u->cv.notify_all();
}

void doa_upload_abort(DoaUpload* u) {
    std::lock_guard<std::mutex> lk(u->mu);
    u->abort = true;
    u->on_drain = nullptr;
    u->cv.notify_all();
}

// ---------------------------------------------------------------------------
// DoaLogger
// ---------------------------------------------------------------------------

namespace {
    std::string iso8601_utc_now() {
        std::time_t t = std::time(nullptr);
        std::tm tmv{};
        gmtime_r(&t, &tmv);
        char buf[32];
        std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &tmv);
        return std::string(buf);
    }
}

DoaLogger::~DoaLogger() {
    stop();
}

const char* DoaLogger::formatToString(Format fmt) {
    return (fmt == Format::CSV) ? "csv" : "sqlite";
}

void DoaLogger::setIntervalSeconds(double seconds) {
    if (seconds < 0.001) seconds = 0.001;
    if (seconds > 60.0)  seconds = 60.0;
    int ms = static_cast<int>(std::lround(seconds * 1000.0));
    if (ms < 1)     ms = 1;
    if (ms > 60000) ms = 60000;
    interval_ms_.store(ms, std::memory_order_relaxed);
}

void DoaLogger::setFormat(Format fmt) {
    std::lock_guard<std::mutex> lk(state_mtx_);
    format_ = fmt;
}

void DoaLogger::setFormatString(const std::string& s) {
    setFormat((s == "csv") ? Format::CSV : Format::SQLITE);
}

void DoaLogger::setFilename(const std::string& name) {
    std::string base = doa_sanitize_filename(name);  // bare name, "" if invalid
    std::lock_guard<std::mutex> lk(state_mtx_);
    filename_ = base;
}

std::string DoaLogger::filename() const {
    std::lock_guard<std::mutex> lk(state_mtx_);
    return filename_;
}

std::string DoaLogger::activeFilename() const {
    std::lock_guard<std::mutex> lk(state_mtx_);
    return active_filename_;
}

void DoaLogger::setError(const std::string& msg) {
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        last_error_ = msg;
    }
    if (!msg.empty()) cerr << "DoaLogger: " << msg << endl;
}

bool DoaLogger::pairedRunning() const {
    std::lock_guard<std::mutex> lk(state_mtx_);
    return running_.load() && paired_;
}

bool DoaLogger::start(const std::string& folder, const std::string& base) {
    if (running_.load()) return true;

    Format fmt;
    std::string fname;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        fmt = format_;
        fname = filename_;
    }
    const bool paired = !folder.empty();
    if (paired) fname = base + (fmt == Format::CSV ? "_doa.csv" : "_doa.sqlite");
    if (fname.empty()) {
        setError("No recording filename set");
        return false;
    }
    std::string full = paired ? folder + "/" + fname : doa_recordings_dir() + "/" + fname;

    if (!openSink(fmt, full)) return false;  // openSink sets last_error_
    if (paired && fmt == Format::SQLITE) {   // the CSV beside it
        csv_file_ = std::fopen((folder + "/" + base + "_doa.csv").c_str(), "a");
        if (!csv_file_) {
            closeSink();
            setError("Cannot open CSV file for append: " + folder + "/" + base + "_doa.csv");
            return false;
        }
    }

    entry_count_.store(0, std::memory_order_relaxed);
    file_bytes_.store(0, std::memory_order_relaxed);
    last_stamp_.clear();
    last_write_ms_.clear();
    raw_count_.store(0, std::memory_order_relaxed);
    raw_dropped_.store(0, std::memory_order_relaxed);
    spec_count_.store(0, std::memory_order_relaxed);
    spec_dropped_.store(0, std::memory_order_relaxed);
    last_spec_error_ms_ = 0;
    {
        std::lock_guard<std::mutex> lk(spec_mtx_);
        spec_queue_.clear();
        last_spec_ms_ = 0;
    }
    last_drain_ms_ = last_config_ms_ = last_raw_error_ms_ = 0;
    last_config_.clear();
    {
        std::lock_guard<std::mutex> lk(raw_mtx_);
        raw_queue_.clear();
    }
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        active_format_ = fmt;
        active_filename_ = fname;
        active_path_ = full;
        paired_ = paired;
        last_error_.clear();
    }

    running_.store(true);
    raw_active_.store(raw_stmt_ != nullptr, std::memory_order_relaxed);
    spec_active_.store(spec_stmt_ != nullptr, std::memory_order_relaxed);
    logger_thread_ = std::thread(&DoaLogger::loggerThread, this);
    refreshFileBytes();

    cout << "DoaLogger: recording started (" << formatToString(fmt) << ") -> " << full << endl;
    return true;
}

void DoaLogger::stop() {
    if (!running_.exchange(false)) return;
    raw_active_.store(false, std::memory_order_relaxed);
    spec_active_.store(false, std::memory_order_relaxed);
    if (logger_thread_.joinable()) logger_thread_.join();
    closeSink();
    refreshFileBytes();
    cout << "DoaLogger: recording stopped (" << entry_count_.load() << " entries)" << endl;
}

bool DoaLogger::openSink(Format fmt, const std::string& path) {
    // Best-effort: create the parent directory so a typed-but-missing folder
    // still works (the browser usually picks an existing one).
    std::error_code ec;
    std::filesystem::path p(path);
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path(), ec);

    if (fmt == Format::CSV) {
        // Appending CSV text to an existing SQLite recording of the same name
        // corrupts it (the reverse is refused by SQLite itself: "file is not a
        // database"). Check the 16-byte SQLite header first.
        if (std::FILE* probe = std::fopen(path.c_str(), "rb")) {
            char hdr[16] = {};
            const size_t got = std::fread(hdr, 1, sizeof(hdr), probe);
            std::fclose(probe);
            if (got == sizeof(hdr) && std::memcmp(hdr, "SQLite format 3", sizeof(hdr)) == 0) {
                setError("'" + p.filename().string() + "' is an SQLite recording - pick another "
                         "name, or the SQLite format, to add to it");
                return false;
            }
        }
        csv_file_ = std::fopen(path.c_str(), "a");
        if (!csv_file_) {
            setError("Cannot open CSV file for append: " + path);
            return false;
        }
        return true;
    }

    // SQLite
    if (sqlite3_open(path.c_str(), &db_) != SQLITE_OK) {
        setError(std::string("Cannot open SQLite DB: ") + (db_ ? sqlite3_errmsg(db_) : "unknown"));
        if (db_) { sqlite3_close(db_); db_ = nullptr; }
        return false;
    }

    const char* schema =
        "PRAGMA journal_mode=WAL;"
        "PRAGMA synchronous=NORMAL;"
        "PRAGMA temp_store=MEMORY;"
        "CREATE TABLE IF NOT EXISTS meta(key TEXT PRIMARY KEY, value TEXT);"
        "CREATE TABLE IF NOT EXISTS entries("
          "id INTEGER PRIMARY KEY,"
          "ts_ms INTEGER NOT NULL,"
          "decimator_id INTEGER,"
          "bearing_deg REAL,"
          "confidence REAL,"
          "power_db REAL,"
          "freq_hz INTEGER,"
          "antenna TEXT,"
          "station_id TEXT,"
          "lat REAL, lon REAL,"
          "gps_heading REAL, compass_heading REAL, heading_sensor TEXT,"
          "spectrum BLOB, spectrum_len INTEGER, spec_min_db REAL, spec_max_db REAL);"
        "CREATE INDEX IF NOT EXISTS idx_entries_ts ON entries(ts_ms);";

    char* err = nullptr;
    if (sqlite3_exec(db_, schema, nullptr, nullptr, &err) != SQLITE_OK) {
        setError(std::string("SQLite schema error: ") + (err ? err : "unknown"));
        if (err) sqlite3_free(err);
        sqlite3_close(db_);
        db_ = nullptr;
        return false;
    }

    // Meta rows: set once at creation (OR IGNORE keeps created_utc stable on append).
    auto set_meta = [&](const char* k, const std::string& v) {
        sqlite3_stmt* st = nullptr;
        if (sqlite3_prepare_v2(db_, "INSERT OR IGNORE INTO meta(key,value) VALUES(?,?)",
                               -1, &st, nullptr) == SQLITE_OK) {
            sqlite3_bind_text(st, 1, k, -1, SQLITE_TRANSIENT);
            sqlite3_bind_text(st, 2, v.c_str(), -1, SQLITE_TRANSIENT);
            sqlite3_step(st);
            sqlite3_finalize(st);
        }
    };
    set_meta("format_version", "1");
    set_meta("app", "kraken_doa_v2");
    set_meta("created_utc", iso8601_utc_now());

    const char* ins =
        "INSERT INTO entries(ts_ms,decimator_id,bearing_deg,confidence,power_db,freq_hz,"
        "antenna,station_id,lat,lon,gps_heading,compass_heading,heading_sensor,"
        "spectrum,spectrum_len,spec_min_db,spec_max_db) "
        "VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?);";
    if (sqlite3_prepare_v2(db_, ins, -1, &insert_stmt_, nullptr) != SQLITE_OK) {
        setError(std::string("SQLite prepare error: ") + sqlite3_errmsg(db_));
        sqlite3_close(db_);
        db_ = nullptr;
        return false;
    }

    // The spectrum beside the bearings, for the replay. Readers of `entries`
    // ignore it
    if (spec_.load(std::memory_order_relaxed)) {
        const char* spec_schema =
            "CREATE TABLE IF NOT EXISTS spectra("
              "id INTEGER PRIMARY KEY,"
              "ts_ms INTEGER NOT NULL,"
              "center_hz INTEGER,"
              "f0_hz REAL, step_hz REAL,"     // point i at f0_hz + i * step_hz
              "wideband INTEGER,"             // 1 = the stitched wideband scan spectrum
              "level BLOB);"                  // u8 a point: 0..255 = 0..120 dB above the noise floor
            "CREATE INDEX IF NOT EXISTS idx_spectra_ts ON spectra(ts_ms);";
        if (sqlite3_exec(db_, spec_schema, nullptr, nullptr, &err) != SQLITE_OK ||
            sqlite3_prepare_v2(db_,
                "INSERT INTO spectra(ts_ms,center_hz,f0_hz,step_hz,wideband,level) VALUES(?,?,?,?,?,?);",
                -1, &spec_stmt_, nullptr) != SQLITE_OK) {
            setError(std::string("SQLite spectra: ") + (err ? err : sqlite3_errmsg(db_)));
            if (err) sqlite3_free(err);
            closeSink();
            return false;
        }
    }

    if (!raw_.load(std::memory_order_relaxed)) return true;

    // Raw frames: what the bearing tracker gets, one row per MUSIC frame, plus
    // the settings they were made with. Readers of `entries` ignore them.
    const char* raw_schema =
        "CREATE TABLE IF NOT EXISTS frames("
          "id INTEGER PRIMARY KEY,"
          "ts_ms INTEGER NOT NULL,"
          "decimator_id INTEGER,"
          "freq_hz INTEGER,"
          "az_deg REAL,"                     // MUSIC azimuth, counter-clockwise; NULL = no peak
          "confidence REAL,"
          "ratio REAL,"                      // eigenvalue ratio, linear
          "power_db REAL,"                   // the frame's mean power per channel, dBFS
          "sample_a INTEGER, sample_b INTEGER, rate_hz REAL,"  // VFO stream samples [a, b)
          "num_elements INTEGER, cov BLOB,"  // complex64 LE, M x M row-major, trace 1
          "trk_used INTEGER,"                // the live tracker (NULL = off)
          "trk_state TEXT, trk_az REAL, trk_rate REAL, trk_sigma REAL);"
        "CREATE INDEX IF NOT EXISTS idx_frames_ts ON frames(ts_ms);"
        "CREATE TABLE IF NOT EXISTS frame_config("
          "id INTEGER PRIMARY KEY, ts_ms INTEGER NOT NULL, json TEXT);";
    if (sqlite3_exec(db_, raw_schema, nullptr, nullptr, &err) != SQLITE_OK ||
        sqlite3_prepare_v2(db_,
            "INSERT INTO frames(ts_ms,decimator_id,freq_hz,az_deg,confidence,ratio,power_db,"
            "sample_a,sample_b,rate_hz,num_elements,cov,trk_used,trk_state,trk_az,trk_rate,trk_sigma) "
            "VALUES(?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?);",
            -1, &raw_stmt_, nullptr) != SQLITE_OK) {
        setError(std::string("SQLite raw frames: ") + (err ? err : sqlite3_errmsg(db_)));
        if (err) sqlite3_free(err);
        closeSink();
        return false;
    }
    return true;
}

void DoaLogger::closeSink() {
    if (raw_stmt_) { sqlite3_finalize(raw_stmt_); raw_stmt_ = nullptr; }
    if (spec_stmt_) { sqlite3_finalize(spec_stmt_); spec_stmt_ = nullptr; }
    // Final durable flush so a clean Stop leaves a complete, self-contained file.
    if (insert_stmt_) { sqlite3_finalize(insert_stmt_); insert_stmt_ = nullptr; }
    if (db_) {
        // Fold the WAL into the main DB and fsync, so the .sqlite is complete
        // on its own (closing the last connection also checkpoints, but be explicit).
        sqlite3_exec(db_, "PRAGMA wal_checkpoint(TRUNCATE);", nullptr, nullptr, nullptr);
        sqlite3_close(db_);
        db_ = nullptr;
    }
    if (csv_file_) {
        std::fflush(csv_file_);
        ::fsync(::fileno(csv_file_));
        std::fclose(csv_file_);
        csv_file_ = nullptr;
    }
}

// Force everything written so far all the way to the storage medium so a sudden
// power loss can't discard it. CSV -> fsync the file; SQLite -> checkpoint the
// WAL into the main DB (which fsyncs it) and truncate the WAL.
void DoaLogger::syncSink() {
    if (csv_file_) {
        std::fflush(csv_file_);
        ::fsync(::fileno(csv_file_));
    }
    if (db_) {
        sqlite3_exec(db_, "PRAGMA wal_checkpoint(TRUNCATE);", nullptr, nullptr, nullptr);
    }
}

bool DoaLogger::sqliteWriteRecord(const DoaRecord& rec) {
    // Quantize the (already >= 0, min-shifted) spectrum to uint8 over [0, max].
    const int n = static_cast<int>(rec.spectrum.size());
    double maxv = 0.0;
    for (double v : rec.spectrum) if (v > maxv) maxv = v;
    std::vector<uint8_t> blob(n);
    if (maxv > 1e-12) {
        for (int i = 0; i < n; i++) {
            long b = std::lround(rec.spectrum[i] / maxv * 255.0);
            if (b < 0) b = 0;
            if (b > 255) b = 255;
            blob[i] = static_cast<uint8_t>(b);
        }
    }

    sqlite3_stmt* st = insert_stmt_;
    sqlite3_bind_int64 (st, 1,  rec.timestamp_ms);
    sqlite3_bind_int   (st, 2,  rec.decimator_id);
    sqlite3_bind_double(st, 3,  static_cast<double>(rec.app_bearing));
    sqlite3_bind_double(st, 4,  rec.confidence);
    sqlite3_bind_double(st, 5,  rec.power_db);
    sqlite3_bind_int64 (st, 6,  static_cast<sqlite3_int64>(rec.freq_hz));
    sqlite3_bind_text  (st, 7,  rec.antenna.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_text  (st, 8,  rec.station_id_csv.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_double(st, 9,  rec.lat);
    sqlite3_bind_double(st, 10, rec.lon);
    sqlite3_bind_double(st, 11, rec.gps_heading);
    sqlite3_bind_double(st, 12, rec.compass_heading);
    sqlite3_bind_text  (st, 13, rec.heading_sensor.c_str(), -1, SQLITE_TRANSIENT);
    sqlite3_bind_blob  (st, 14, blob.data(), n, SQLITE_TRANSIENT);
    sqlite3_bind_int   (st, 15, n);
    sqlite3_bind_double(st, 16, 0.0);
    sqlite3_bind_double(st, 17, maxv);

    int rc = sqlite3_step(st);
    sqlite3_reset(st);
    sqlite3_clear_bindings(st);
    if (rc != SQLITE_DONE) {
        setError(std::string("SQLite insert failed: ") + sqlite3_errmsg(db_));
        return false;
    }
    return true;
}

bool DoaLogger::writeRecords(const std::vector<DoaRecord>& recs) {
    if (recs.empty()) return true;

    if (active_format_ == Format::CSV) {
        if (!csv_file_) return false;
        for (const auto& r : recs) {
            std::string line = format_doa_csv_line(r);
            if (std::fputs(line.c_str(), csv_file_) == EOF) {
                setError("CSV write failed");
                return false;
            }
        }
        std::fflush(csv_file_);
        return true;
    }

    // SQLite: one transaction per tick.
    if (!db_ || !insert_stmt_) return false;
    char* err = nullptr;
    sqlite3_exec(db_, "BEGIN", nullptr, nullptr, &err);
    if (err) { sqlite3_free(err); err = nullptr; }

    bool ok = true;
    for (const auto& r : recs) {
        if (!sqliteWriteRecord(r)) { ok = false; break; }
    }

    sqlite3_exec(db_, ok ? "COMMIT" : "ROLLBACK", nullptr, nullptr, &err);
    if (err) sqlite3_free(err);
    if (ok && csv_file_) {   // the CSV beside it (paired recording)
        for (const auto& r : recs)
            if (std::fputs(format_doa_csv_line(r).c_str(), csv_file_) == EOF) {
                setError("CSV write failed");
                break;
            }
        std::fflush(csv_file_);
    }
    return ok;
}

// ---- Raw frames (docs/dev/doa-tracking.md "Raw frames") ----

void DoaLogger::pushRaw(DoaRawFrame&& f) {
    std::lock_guard<std::mutex> lk(raw_mtx_);
    if (raw_queue_.size() >= RAW_QUEUE_MAX) {   // the disk can't keep up
        raw_dropped_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    raw_queue_.push_back(std::move(f));
}

bool DoaLogger::writeRawFrames(const std::vector<DoaRawFrame>& frames) {
    sqlite3_stmt* st = raw_stmt_;
    std::vector<float> cov;
    for (const auto& f : frames) {
        sqlite3_bind_int64(st, 1, f.stamp_ms);
        sqlite3_bind_int  (st, 2, f.decimator_id);
        sqlite3_bind_int64(st, 3, f.freq_hz);
        if (f.az_deg >= 0) sqlite3_bind_double(st, 4, f.az_deg);
        sqlite3_bind_double(st, 5, f.confidence);
        sqlite3_bind_double(st, 6, f.ratio);
        if (f.have_cov) {
            const int M = static_cast<int>(f.in.R.rows());
            cov.clear();
            for (int r = 0; r < M; r++)
                for (int c = 0; c < M; c++) {
                    cov.push_back(static_cast<float>(f.in.R(r, c).real()));
                    cov.push_back(static_cast<float>(f.in.R(r, c).imag()));
                }
            sqlite3_bind_double(st, 7, 10.0 * std::log10(std::max(f.in.power, 1e-20)));
            sqlite3_bind_int64 (st, 8, static_cast<sqlite3_int64>(f.in.a));
            sqlite3_bind_int64 (st, 9, static_cast<sqlite3_int64>(f.in.b));
            sqlite3_bind_double(st, 10, f.in.rate_hz);
            sqlite3_bind_int   (st, 11, M);
            sqlite3_bind_blob  (st, 12, cov.data(), static_cast<int>(cov.size() * sizeof(float)), SQLITE_TRANSIENT);
        }
        if (f.tracked) {
            sqlite3_bind_int (st, 13, f.used ? 1 : 0);
            sqlite3_bind_text(st, 14, doatrack::state_name(f.trk.state), -1, SQLITE_STATIC);
            if (f.trk.state != doatrack::State::IDLE) {
                sqlite3_bind_double(st, 15, f.trk.bearing_deg);
                sqlite3_bind_double(st, 16, f.trk.rate_dps);
                sqlite3_bind_double(st, 17, f.trk.sigma_deg);
            }
        }
        const int rc = sqlite3_step(st);
        sqlite3_reset(st);
        sqlite3_clear_bindings(st);
        if (rc != SQLITE_DONE) return false;
    }
    return true;
}

bool DoaLogger::writeRawConfig(int64_t now_ms) {
    std::ostringstream js;
    js << std::setprecision(10);
    js << "{\"uca_angle_sign\":" << uca_angle_sign()
       << ",\"tracker\":{\"profile\":\""
       << doatrack::profile_name(static_cast<doatrack::Profile>(doatrack::g_profile.load())) << "\""
       << ",\"gate\":" << doatrack::g_min_ratio.load()
       << ",\"params\":\"" << json_escape(doatrack::params_string()) << "\"}";
    const StationLocation sl = station_info.resolve();
    js << std::fixed << ",\"station\":{\"lat\":" << std::setprecision(6) << sl.lat << ",\"lon\":" << sl.lon
       << ",\"heading\":" << std::setprecision(1) << sl.heading
       << ",\"heading_valid\":" << (sl.heading_valid ? "true" : "false")
       << ",\"heading_sensor\":\"" << (sl.from_compass ? "Compass" : "GPS") << "\"}";
    js << ",\"gain_db\":[";
    for (int ch = 0; ch < active_num_elements.load(std::memory_order_relaxed); ch++)
        js << (ch ? "," : "") << ChannelManager::get_gain(ch);
    js << "]" << std::defaultfloat << std::setprecision(10) << ",\"vfos\":[";
    bool first = true;
    for (const auto& d : decimator_manager.getAllDecimators()) {
        if (!d || !d->music_processor || d->being_deleted.load()) continue;
        const auto& mp = *d->music_processor;
        const auto topo = mp.getArrayTopology();
        const MUSICConfig cfg = mp.getConfig();
        js << (first ? "" : ",") << "{\"id\":" << d->id
           << ",\"bandwidth_hz\":" << d->bandwidth_hz.load()
           << ",\"topology\":\"" << (topo == ArrayTopology::UCA ? "UCA" : topo == ArrayTopology::ULA ? "ULA" : "Custom")
           << "\",\"num_elements\":" << mp.getNumElements()
           << ",\"radius_mm\":" << mp.getArrayRadius()
           << ",\"spacing_mm\":" << mp.getElementSpacing()
           << ",\"array_offset_deg\":" << mp.getArrayOffset()
           << ",\"calibration\":" << (mp.isCalibrationApplied() ? "true" : "false")
           << ",\"cov_alpha\":" << mp.getCovarianceAveragingAlpha()
           << ",\"sources\":" << mp.getNumSignalSources()
           << ",\"auto_sources\":" << (mp.isAutoNumSources() ? "true" : "false")
           << ",\"fb_averaging\":" << (mp.isFBAveragingEnabled() ? "true" : "false")
           << ",\"half_plane\":" << static_cast<int>(topo == ArrayTopology::ULA    ? mp.getULAOutputMode()
                                                     : topo == ArrayTopology::CUSTOM ? mp.getCustomOutputMode()
                                                                                     : ULAOutputMode::BOTH)
           << ",\"snapshot_length\":" << cfg.snapshot_length
           << ",\"num_snapshots\":" << cfg.num_snapshots
           << ",\"min_snapshots\":" << cfg.min_snapshots
           << ",\"overlap\":" << cfg.overlap_samples;
        std::vector<double> x, y, z;
        if (mp.nominalPositions(&x, &y, &z)) {
            js << ",\"positions_m\":[";
            for (size_t i = 0; i < x.size(); i++)
                js << (i ? "," : "") << "[" << x[i] << "," << y[i] << "," << z[i] << "]";
            js << "]";
        }
        js << "}";
        first = false;
    }
    js << "]}";
    const std::string s = js.str();
    if (s == last_config_) return true;

    sqlite3_stmt* st = nullptr;
    bool ok = sqlite3_prepare_v2(db_, "INSERT INTO frame_config(ts_ms,json) VALUES(?,?)", -1, &st, nullptr) == SQLITE_OK;
    if (ok) {
        sqlite3_bind_int64(st, 1, now_ms);
        sqlite3_bind_text (st, 2, s.c_str(), -1, SQLITE_TRANSIENT);
        ok = sqlite3_step(st) == SQLITE_DONE;
    }
    sqlite3_finalize(st);
    if (ok) last_config_ = s;
    return ok;
}

// Logger thread: what the pipelines queued since the last call, one transaction
void DoaLogger::drainRaw(int64_t now_ms) {
    if (!raw_stmt_) return;
    std::vector<DoaRawFrame> frames;
    {
        std::lock_guard<std::mutex> lk(raw_mtx_);
        frames.swap(raw_queue_);
    }
    if (frames.empty()) return;

    const std::string config_before = last_config_;
    bool ok = sqlite3_exec(db_, "BEGIN", nullptr, nullptr, nullptr) == SQLITE_OK;
    if (ok && now_ms - last_config_ms_ >= RAW_CONFIG_MS) {
        ok = writeRawConfig(frames.front().stamp_ms);
        last_config_ms_ = now_ms;
    }
    ok = ok && writeRawFrames(frames);
    ok = ok && sqlite3_exec(db_, "COMMIT", nullptr, nullptr, nullptr) == SQLITE_OK;
    if (ok) {
        raw_count_.fetch_add(frames.size(), std::memory_order_relaxed);
        dirty_since_sync_ = true;
        return;
    }
    const std::string why = sqlite3_errmsg(db_);
    if (!sqlite3_get_autocommit(db_)) sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    last_config_ = config_before;   // rolled back too
    last_config_ms_ = 0;
    raw_dropped_.fetch_add(frames.size(), std::memory_order_relaxed);
    if (now_ms - last_raw_error_ms_ >= 10000) {
        last_raw_error_ms_ = now_ms;
        setError("raw frames not written: " + why);
    }
}

// ---- Spectra (docs/dev/log-replay.md "Recorded spectrum") ----

void DoaLogger::pushSpectrum(double center_hz, double f0_hz, double step_hz, bool wideband,
                             const std::vector<float>& db) {
    if (!spec_active_.load(std::memory_order_relaxed) || db.size() < 2 || !(step_hz > 0)) return;
    // as the bearings: not during a retune calibration, nor a debug playback
    if (doa_is_calibrating() || playback::active()) return;
    const int64_t now_ms = chrono::duration_cast<chrono::milliseconds>(
        chrono::system_clock::now().time_since_epoch()).count();
    std::lock_guard<std::mutex> lk(spec_mtx_);
    // (the tick is 50 ms: a little early counts; a clock set back too)
    if (now_ms >= last_spec_ms_ && now_ms - last_spec_ms_ < SPEC_INTERVAL_MS - 10) return;
    last_spec_ms_ = now_ms;
    if (spec_queue_.size() >= SPEC_QUEUE_MAX) {   // the disk can't keep up
        spec_dropped_.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    const size_t n = db.size(), pool = (n + SPEC_POINTS_MAX - 1) / SPEC_POINTS_MAX;
    DoaSpectrumRow r;
    r.ts_ms = now_ms;
    r.center_hz = std::llround(center_hz);
    r.step_hz = step_hz * static_cast<double>(pool);
    r.f0_hz = f0_hz + static_cast<double>(pool - 1) * step_hz / 2.0;   // a point sits at its pool's middle
    r.wideband = wideband;
    r.level.reserve((n + pool - 1) / pool);
    for (size_t i = 0; i < n; i += pool) {
        const float mx = *std::max_element(db.begin() + static_cast<std::ptrdiff_t>(i),
                                           db.begin() + static_cast<std::ptrdiff_t>(std::min(i + pool, n)));
        r.level.push_back(static_cast<uint8_t>(std::clamp(mx, 0.0f, 120.0f) * (255.0f / 120.0f) + 0.5f));
    }
    spec_queue_.push_back(std::move(r));
}

// Logger thread: what pushSpectrum queued since the last call, one transaction
void DoaLogger::drainSpectra(int64_t now_ms) {
    if (!spec_stmt_) return;
    std::vector<DoaSpectrumRow> rows;
    {
        std::lock_guard<std::mutex> lk(spec_mtx_);
        rows.swap(spec_queue_);
    }
    if (rows.empty()) return;

    bool ok = sqlite3_exec(db_, "BEGIN", nullptr, nullptr, nullptr) == SQLITE_OK;
    for (const auto& r : rows) {
        if (!ok) break;
        sqlite3_stmt* st = spec_stmt_;
        sqlite3_bind_int64 (st, 1, r.ts_ms);
        sqlite3_bind_int64 (st, 2, r.center_hz);
        sqlite3_bind_double(st, 3, r.f0_hz);
        sqlite3_bind_double(st, 4, r.step_hz);
        sqlite3_bind_int   (st, 5, r.wideband ? 1 : 0);
        sqlite3_bind_blob  (st, 6, r.level.data(), static_cast<int>(r.level.size()), SQLITE_TRANSIENT);
        ok = sqlite3_step(st) == SQLITE_DONE;
        sqlite3_reset(st);
        sqlite3_clear_bindings(st);
    }
    ok = ok && sqlite3_exec(db_, "COMMIT", nullptr, nullptr, nullptr) == SQLITE_OK;
    if (ok) {
        spec_count_.fetch_add(rows.size(), std::memory_order_relaxed);
        dirty_since_sync_ = true;
        return;
    }
    const std::string why = sqlite3_errmsg(db_);
    if (!sqlite3_get_autocommit(db_)) sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
    spec_dropped_.fetch_add(rows.size(), std::memory_order_relaxed);
    if (now_ms - last_spec_error_ms_ >= 10000) {
        last_spec_error_ms_ = now_ms;
        setError("spectra not written: " + why);
    }
}

void DoaLogger::refreshFileBytes() {
    std::string path;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        path = active_path_;
    }
    if (path.empty()) return;

    // SQLite: report the LOGICAL database size (page_count * page_size). That is
    // the size the .sqlite will have once the WAL is checkpointed - i.e. the size
    // of the file you download - and it grows monotonically with the data. The
    // raw on-disk sizes can't be used here: the -wal balloons with page-sized
    // frames and is truncated at every checkpoint (sawtooth), and -shm is a
    // transient index, not part of the recording.
    if (db_) {
        auto pragma_u64 = [&](const char* sql) -> uint64_t {
            uint64_t v = 0;
            sqlite3_stmt* st = nullptr;
            if (sqlite3_prepare_v2(db_, sql, -1, &st, nullptr) == SQLITE_OK) {
                if (sqlite3_step(st) == SQLITE_ROW) v = static_cast<uint64_t>(sqlite3_column_int64(st, 0));
                sqlite3_finalize(st);
            }
            return v;
        };
        uint64_t bytes = pragma_u64("PRAGMA page_count;") * pragma_u64("PRAGMA page_size;");
        if (bytes) { file_bytes_.store(bytes, std::memory_order_relaxed); return; }
    }

    // CSV (or stopped / PRAGMA failed): the actual file on disk is exact. For a
    // stopped SQLite recording the WAL has been folded in, so this is the final size.
    std::error_code ec;
    auto s = std::filesystem::file_size(path, ec);
    if (!ec) file_bytes_.store(static_cast<uint64_t>(s), std::memory_order_relaxed);
}

void DoaLogger::loggerThread() {
    last_sync_ms_ = chrono::duration_cast<chrono::milliseconds>(
        chrono::system_clock::now().time_since_epoch()).count();
    dirty_since_sync_ = false;

    while (running_.load(std::memory_order_relaxed)) {
        int interval_ms = interval_ms_.load(std::memory_order_relaxed);
        // Poll in small slices: keeps Stop prompt and honors sub-frame intervals.
        int sleep_ms = (interval_ms < 5) ? interval_ms : 5;
        if (sleep_ms < 1) sleep_ms = 1;
        std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
        if (!running_.load(std::memory_order_relaxed)) break;

        int64_t now_ms = chrono::duration_cast<chrono::milliseconds>(
            chrono::system_clock::now().time_since_epoch()).count();

        // Periodic durability flush (runs even during calibration / idle gaps so a
        // power cut loses at most SYNC_INTERVAL_MS of already-written data).
        if (dirty_since_sync_ && (now_ms - last_sync_ms_) >= SYNC_INTERVAL_MS) {
            syncSink();
            last_sync_ms_ = now_ms;
            dirty_since_sync_ = false;
        }

        // Raw frames: before the gates below - they are gated in the pipeline
        if (now_ms - last_drain_ms_ >= RAW_DRAIN_MS) {
            drainRaw(now_ms);
            drainSpectra(now_ms);
            last_drain_ms_ = now_ms;
            if (raw_stmt_ || spec_stmt_) refreshFileBytes();
        }

        if (doa_is_calibrating()) continue;  // skip garbage during retune

        // Cheap pre-check before the (heavier) capture: is any decimator due?
        // Due = produced a NEW frame since its last write AND the requested
        // interval has elapsed. This is what makes the effective rate
        // min(requested, data rate) without ever logging a frame twice.
        bool any_due = false;
        for (const auto& d : decimator_manager.getAllDecimators()) {
            if (!d || !d->music_processor || d->being_deleted.load()) continue;
            if (!d->music_processor->isEnabled()) continue;
            int64_t stamp = d->music_processor->getResultStampMs();
            if (stamp == 0) continue;  // nothing computed yet
            int id = d->id;
            auto its = last_stamp_.find(id);
            if (its != last_stamp_.end() && its->second == stamp) continue;  // not new
            auto itw = last_write_ms_.find(id);
            if (itw != last_write_ms_.end() && (now_ms - itw->second) < interval_ms) continue;
            any_due = true;
            break;
        }
        if (!any_due) continue;
        if (playback::active()) continue;   // debug playback: not recorded

        std::vector<DoaRecord> records = capture_doa_records();

        std::vector<DoaRecord> due;
        due.reserve(records.size());
        for (auto& rec : records) {
            int id = rec.decimator_id;
            auto its = last_stamp_.find(id);
            if (its != last_stamp_.end() && its->second == rec.source_stamp_ms) continue;  // dup frame
            auto itw = last_write_ms_.find(id);
            if (itw != last_write_ms_.end() && (now_ms - itw->second) < interval_ms) continue;  // throttle
            due.push_back(std::move(rec));
        }
        if (due.empty()) continue;

        if (writeRecords(due)) {
            for (const auto& rec : due) {
                last_stamp_[rec.decimator_id] = rec.source_stamp_ms;
                last_write_ms_[rec.decimator_id] = now_ms;
            }
            entry_count_.fetch_add(due.size(), std::memory_order_relaxed);
            dirty_since_sync_ = true;   // mark for the next periodic fsync/checkpoint
            refreshFileBytes();
        }
    }
    const int64_t end_ms = chrono::duration_cast<chrono::milliseconds>(
        chrono::system_clock::now().time_since_epoch()).count();   // the tail at Stop
    drainRaw(end_ms);
    drainSpectra(end_ms);
}

void DoaLogger::appendStatusJson(std::string& out) const {
    bool running = running_.load(std::memory_order_relaxed);
    std::string fname, err;
    Format fmt;
    bool paired;
    {
        std::lock_guard<std::mutex> lk(state_mtx_);
        paired = running && paired_;
        fname = running ? active_filename_ : filename_;
        err = last_error_;
        fmt = running ? active_format_ : format_;
    }

    out += "\"recording\":{";
    out += "\"running\":";
    out += running ? "true" : "false";
    out += ",\"format\":\"";
    out += formatToString(fmt);
    out += "\",\"file\":\"";
    out += json_escape(fname);
    out += paired ? "\",\"paired\":true" : "\",\"paired\":false";
    out += ",\"bytes\":";
    out += std::to_string(file_bytes_.load(std::memory_order_relaxed));
    out += ",\"entries\":";
    out += std::to_string(entry_count_.load(std::memory_order_relaxed));
    out += ",\"interval_ms\":";
    out += std::to_string(interval_ms_.load(std::memory_order_relaxed));
    out += ",\"raw\":";
    out += raw_.load(std::memory_order_relaxed) ? "true" : "false";
    out += ",\"frames\":";
    out += std::to_string(raw_count_.load(std::memory_order_relaxed));
    out += ",\"frames_dropped\":";
    out += std::to_string(raw_dropped_.load(std::memory_order_relaxed));
    out += ",\"spectrum\":";
    out += spec_.load(std::memory_order_relaxed) ? "true" : "false";
    out += ",\"spectra\":";
    out += std::to_string(spec_count_.load(std::memory_order_relaxed));
    out += ",\"spectra_dropped\":";
    out += std::to_string(spec_dropped_.load(std::memory_order_relaxed));
    out += ",\"error\":\"";
    out += json_escape(err);
    out += "\"}";
}

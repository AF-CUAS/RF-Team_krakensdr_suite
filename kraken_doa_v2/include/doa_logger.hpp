#pragma once

// Local DoA recording.
//
// Periodically captures the current direction-of-arrival "lobe" data (the same
// payload served by /DOA_value.html) and appends it to a file on the device:
//   - Legacy CSV: byte-identical to DOA_value.html, one capture per line.
//   - SQLite:     a single indexed .sqlite file (peak fields + quantized
//                 pseudospectrum blob) that a downstream map app can open.
//
// The capture/format helpers below are the single source of truth shared with
// the DOA_value.html HTTP handler so the logged CSV can never drift from it.

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <vector>

#include "signal_processing/bearing_tracker.hpp"
#include "signal_processing/music_processor.hpp"

struct sqlite3;
struct sqlite3_stmt;

// One bearing line for one decimator at one instant. Mirrors a DOA_value.html row.
struct DoaRecord {
    int64_t  timestamp_ms = 0;     // capture time; internal logging/record provenance
    // Android Doppler compatibility adjustment (2026): keep source-frame identity.
    int64_t  source_stamp_ms = 0;  // MUSIC frame stamp — legacy freshness + dedup key
    int      decimator_id = 0;
    float    app_bearing = 0;      // 360 - bearing, wrapped to [0,360); sub-degree
                                   // (parabolic-interpolated peak), as in DOA_value.html
    double   confidence = 0.0;
    double   power_db = 0.0;          // Internal MUSIC eigenvalue-derived metric
    double   legacy_power_db = -100.0; // Legacy Android RF-like peak [-100, 0] dB
    uint64_t freq_hz = 0;
    std::string antenna;           // "UCA" / "ULA" / "Custom"
    std::string station_id_csv;    // comma/newline-stripped callsign
    double   lat = 0.0, lon = 0.0;
    double   gps_heading = 0.0, compass_heading = 0.0;
    std::string heading_sensor;    // "GPS" / "Compass"
    std::vector<double> spectrum;  // doa_log[i] + shift (>= 0), one value per angle
};

// One published MUSIC frame as the bearing tracker gets it (the pipeline
// thread, no interval), for offline work on the filter: the SQLite recording's
// `frames` table (LOG_RAW:1, docs/dev/doa-tracking.md "Raw frames").
struct DoaRawFrame {
    int64_t stamp_ms = 0;        // MUSIC result stamp (system_clock ms, when it was published)
    int     decimator_id = 0;
    int64_t freq_hz = 0;
    float   az_deg = -1;         // MUSIC azimuth (counter-clockwise, array offset applied); < 0 = none
    float   confidence = 0;
    float   ratio = 0;           // eigenvalue ratio, linear
    bool    have_cov = false;
    MUSICProcessor::FrameInput in;
    bool    tracked = false;     // the live tracker was on
    bool    used = false;        // ... and accepted the frame
    doatrack::Snapshot trk;      // its state just after
};

// The main spectrum as the page shows it (dB above the noise floor), reduced to
// DoaLogger::SPEC_POINTS_MAX points (max-pooled): the SQLite recording's
// `spectra` table (LOG_SPECTRUM:1, docs/dev/log-replay.md "Recorded spectrum").
struct DoaSpectrumRow {
    int64_t ts_ms = 0;
    int64_t center_hz = 0;
    double  f0_hz = 0, step_hz = 0;   // point i at f0_hz + i * step_hz
    bool    wideband = false;         // the stitched wideband scan spectrum
    std::vector<uint8_t> level;       // 0..255 = 0..120 dB
};

// True while the server is pulsing the noise source for a retune calibration;
// bearings computed then are garbage and must not be logged/served.
bool doa_is_calibrating();

// A VFO's received power as V1 and the Android app report it ("power"): the
// peak of the averaged FFT across the VFO passband in dBFS, clamped to
// [-100, 0] (-100 also = no FFT data yet). Read from the FFT of the VFO's
// tuner - the active channel in coherent mode, its own tuner_channel in
// wideband scan / independent mode, as the FFT squelch does. The one source
// for DOA_value.html field 4 and system_status decimator_squelch[].power_dbfs
// (the app's V2 connection), so both connection methods report one scale.
float vfo_power_dbfs(int tuner_channel, float offset_hz, int bandwidth_hz);

// Snapshot the current bearing rows for all enabled decimators. Caller must
// have already checked doa_is_calibrating() (returns rows regardless).
std::vector<DoaRecord> capture_doa_records();

// Exact DOA_value.html line for one record (", " separators, trailing " \n").
std::string format_doa_csv_line(const DoaRecord& rec);

// All recordings live in a single fixed folder ("doa_recordings/" under the
// app's working directory) so the browser can list/download/delete them without
// ever exposing arbitrary device paths.
struct RecFile {
    std::string name;
    uint64_t    size = 0;
    int64_t     mtime_ms = 0;
};
std::string doa_recordings_dir();                            // absolute path, created on demand
std::string doa_sanitize_filename(const std::string& name); // basename only; "" if invalid
std::vector<RecFile> doa_list_recordings();                 // sorted, sidecar files hidden
bool doa_delete_recording(const std::string& name);         // deletes file (+ -wal/-shm)

// Upload of a DoA log from a browser into doa_recordings/ (POST
// /recordings_upload/<name>), so a log made elsewhere - another receiver, the
// Android app - is listed and replayed like one recorded here. Names
// [A-Za-z0-9._-] with a log extension (.csv .txt .log .sqlite .sqlite3 .db
// .db3), <= DOA_UPLOAD_MAX bytes (the page's replay limit); a clash becomes
// <base>_2.<ext>. Written by a thread of its own into a hidden part file,
// checked at the end (an SQLite header or text) and renamed into place.
// Same contract as rec::upload_*: upload_data says when to pause the socket,
// on_drain runs once (writer thread) when the queue is low again, finish's
// done(ok, final name | error) runs on the writer thread, abort = the
// connection dropped. After finish / abort the pointer is gone.
constexpr uint64_t DOA_UPLOAD_MAX = 1024ull * 1024 * 1024;
struct DoaUpload;
DoaUpload* doa_upload_begin(const std::string& name, uint64_t length, std::string* status, std::string* err);
bool doa_upload_data(DoaUpload* u, std::string_view chunk, bool* pause, std::string* err);
void doa_upload_on_drain(DoaUpload* u, std::function<void()> f);
void doa_upload_finish(DoaUpload* u, std::function<void(bool, std::string)> done);
void doa_upload_abort(DoaUpload* u);

class DoaLogger {
public:
    enum class Format { CSV, SQLITE };

    DoaLogger() = default;
    ~DoaLogger();

    // Config (thread-safe). Interval applies live; format/path take effect on
    // the next start().
    void setIntervalSeconds(double seconds);   // clamped to [0.001, 60]
    void setFormat(Format fmt);
    void setFormatString(const std::string& s); // "csv" | "sqlite"
    void setFilename(const std::string& name);  // bare name; saved under doa_recordings/

    void setRaw(bool on) { raw_.store(on, std::memory_order_relaxed); }  // SQLite only; next start()
    // A recording takes raw frames now. pushRaw (pipeline threads) only queues.
    bool rawActive() const { return raw_active_.load(std::memory_order_relaxed); }
    void pushRaw(DoaRawFrame&& f);

    void setSpectrum(bool on) { spec_.store(on, std::memory_order_relaxed); }  // SQLite only; next start()
    // The uWS loop thread, every spectrum tick: queues a row about every
    // SPEC_INTERVAL_MS while a recording takes spectra. db: one value per bin,
    // bin i at f0_hz + i * step_hz
    void pushSpectrum(double center_hz, double f0_hz, double step_hz, bool wideband, const std::vector<float>& db);

    int  intervalMs() const { return interval_ms_.load(std::memory_order_relaxed); }
    bool isRunning() const  { return running_.load(std::memory_order_relaxed); }
    std::string filename() const;        // configured target filename
    std::string activeFilename() const;  // file currently being written ("" if stopped)
    uint64_t    fileBytes() const { return file_bytes_.load(std::memory_order_relaxed); }  // live size of active file
    uint64_t    entries() const { return entry_count_.load(std::memory_order_relaxed); }   // entries written this session

    // Open the sink and begin recording. Returns false (and sets last_error_)
    // without starting if the path is empty or the file can't be opened.
    // folder / base: next to an IQ recording (recorder.cpp, RECORDER_DOA) -
    // <folder>/<base>_doa.csv always, and with the SQLite format also
    // <base>_doa.sqlite - instead of the configured file.
    bool start(const std::string& folder = "", const std::string& base = "");
    void stop();
    bool pairedRunning() const;   // such a recording runs

    // Append the "recording":{...} object (no leading comma) to a JSON stream,
    // for inclusion in the periodic system_status broadcast.
    void appendStatusJson(std::string& out) const;

private:
    void loggerThread();
    bool openSink(Format fmt, const std::string& path);
    void closeSink();
    bool writeRecords(const std::vector<DoaRecord>& recs);  // CSV append or SQLite tx
    bool sqliteWriteRecord(const DoaRecord& rec);
    bool writeRawFrames(const std::vector<DoaRawFrame>& frames);
    bool writeRawConfig(int64_t now_ms);   // a `frame_config` row when the settings changed
    void drainRaw(int64_t now_ms);
    void drainSpectra(int64_t now_ms);
    void syncSink();          // force durable to disk (fsync / WAL checkpoint)
    void refreshFileBytes();
    void setError(const std::string& msg);
    static const char* formatToString(Format fmt);

    std::atomic<bool> running_{false};
    std::atomic<int>  interval_ms_{1000};          // 1 ms .. 60 s
    std::atomic<uint64_t> entry_count_{0};         // entries written this session
    std::atomic<uint64_t> file_bytes_{0};

    // Raw frames (SQLite): queued by the pipeline threads, written by the logger thread
    static constexpr size_t  RAW_QUEUE_MAX = 8192;
    static constexpr int64_t RAW_DRAIN_MS = 100;
    static constexpr int64_t RAW_CONFIG_MS = 1000;
    std::atomic<bool> raw_{false};                 // configured
    std::atomic<bool> raw_active_{false};          // this recording takes them
    std::atomic<uint64_t> raw_count_{0}, raw_dropped_{0};
    std::mutex raw_mtx_;
    std::vector<DoaRawFrame> raw_queue_;
    // logger thread only
    int64_t last_drain_ms_ = 0, last_config_ms_ = 0, last_raw_error_ms_ = 0;
    std::string last_config_;

    // Spectra (SQLite). At most 1980 points: two rows then fit a 4 KB page
    // (2048 would take a page each, twice the file)
    static constexpr size_t  SPEC_POINTS_MAX = 1980;
    static constexpr int64_t SPEC_INTERVAL_MS = 100;
    static constexpr size_t  SPEC_QUEUE_MAX = 100;   // 10 s
    std::atomic<bool> spec_{true};                 // configured
    std::atomic<bool> spec_active_{false};         // this recording takes them
    std::atomic<uint64_t> spec_count_{0}, spec_dropped_{0};
    std::mutex spec_mtx_;
    std::vector<DoaSpectrumRow> spec_queue_;
    int64_t last_spec_ms_ = 0;                     // under spec_mtx_
    int64_t last_spec_error_ms_ = 0;               // logger thread only

    mutable std::mutex state_mtx_;                  // guards the strings below
    Format       format_ = Format::SQLITE;          // configured
    std::string  filename_;                         // configured (bare name)
    Format       active_format_ = Format::SQLITE;    // currently open
    std::string  active_path_;                       // its path
    bool         paired_ = false;                    // start(folder, base)
    std::string  active_filename_;                   // currently open (bare name)
    std::string  last_error_;

    std::thread logger_thread_;

    // Per-decimator dedup/throttle state (logger thread only).
    std::unordered_map<int, int64_t> last_stamp_;     // last frame stamp written
    std::unordered_map<int, int64_t> last_write_ms_;  // last write wall-clock

    // Durability: fsync / WAL-checkpoint at most this often so a power cut loses
    // only a bounded tail (an app crash never loses flushed data). Logger-thread only.
    static constexpr int64_t SYNC_INTERVAL_MS = 30000;
    int64_t last_sync_ms_ = 0;
    bool    dirty_since_sync_ = false;

    // CSV sink
    FILE* csv_file_ = nullptr;

    // SQLite sink
    sqlite3*      db_ = nullptr;
    sqlite3_stmt* insert_stmt_ = nullptr;
    sqlite3_stmt* raw_stmt_ = nullptr;
    sqlite3_stmt* spec_stmt_ = nullptr;
};

extern DoaLogger doa_logger;

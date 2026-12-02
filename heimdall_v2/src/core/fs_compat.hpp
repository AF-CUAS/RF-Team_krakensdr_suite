#pragma once
// File-system calls the apps share. The same file in
// kraken_doa_v2/include/utils/ and heimdall_v2/src/core/ (fs_compat.cpp next
// to each: identical but for its #include line) - keep them identical.
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

// Executable suffix of the tools the apps start (plugins/<id>/build/decoder,
// lib/build/codecs, transcribe/build/kraken_whisper ...).
inline constexpr const char* FS_EXE_SUFFIX = "";

// rename() over an existing `to` (the write-temp-then-rename pattern).
// 0, or -1 with errno set.
int fs_replace(const char* from, const char* to);
inline int fs_replace(const std::string& from, const std::string& to) { return fs_replace(from.c_str(), to.c_str()); }

// After fs_replace: make the directory entry durable (fsync the directory,
// best effort).
void fs_fsync_dir(const std::string& dir);

// Last modification time in ms since the epoch, 0 when the file is missing.
int64_t fs_mtime_ms(const std::string& path);

// Bytes of RAM available without swapping (Linux: MemAvailable of
// /proc/meminfo); 0 if unknown.
uint64_t fs_mem_available();

// Can `name` be one file name in a folder, unchanged? Always true here
// (callers keep their own checks).
bool fs_portable_name(std::string_view name);

// Do two names in one folder name the same entry? a == b.
bool fs_same_name(std::string_view a, std::string_view b);

// A directory path in the form the apps compare and display: a trailing '/'
// is dropped except for "/".
std::string fs_normalize_dir(std::string dir);

// Is `path` on another machine? Always false here (mounts count as local).
inline bool fs_is_network_path(const std::string&) { return false; }

// A whole file mapped read-only (playback of recordings): mmap +
// MADV_SEQUENTIAL.
class FsMappedFile {
public:
    FsMappedFile() = default;
    FsMappedFile(const FsMappedFile&) = delete;
    FsMappedFile& operator=(const FsMappedFile&) = delete;
    ~FsMappedFile() { close(); }
    // false + *err on failure (also for an empty file)
    bool open(const std::string& path, std::string* err);
    void close();
    const uint8_t* data() const { return data_; }
    uint64_t size() const { return size_; }
    bool is_open() const { return data_ != nullptr; }

private:
    const uint8_t* data_ = nullptr;
    uint64_t size_ = 0;
};

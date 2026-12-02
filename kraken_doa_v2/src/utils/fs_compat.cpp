// See fs_compat.hpp. Identical in kraken_doa_v2/src/utils/ and
// heimdall_v2/src/core/ except for the #include line below.
#include "utils/fs_compat.hpp"

#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>


int fs_replace(const char* from, const char* to) { return ::rename(from, to); }

void fs_fsync_dir(const std::string& dir) {
    const int dfd = ::open(dir.empty() ? "." : dir.c_str(), O_RDONLY | O_DIRECTORY);
    if (dfd >= 0) {
        ::fsync(dfd);
        ::close(dfd);
    }
}

int64_t fs_mtime_ms(const std::string& path) {
    struct stat st{};
    if (stat(path.c_str(), &st) != 0) return 0;
    return static_cast<int64_t>(st.st_mtim.tv_sec) * 1000 + st.st_mtim.tv_nsec / 1000000;
}

uint64_t fs_mem_available() {
    std::ifstream f("/proc/meminfo");
    std::string line;
    while (std::getline(f, line)) {
        if (line.compare(0, 13, "MemAvailable:") == 0) {
            std::istringstream ss(line.substr(13));
            uint64_t kb = 0;
            ss >> kb;
            return kb * 1024;
        }
    }
    return 0;
}

bool fs_portable_name(std::string_view) { return true; }

bool fs_same_name(std::string_view a, std::string_view b) { return a == b; }

std::string fs_normalize_dir(std::string d) {
    while (d.size() > 1 && d.back() == '/') d.pop_back();
    return d;
}

bool FsMappedFile::open(const std::string& path, std::string* err) {
    close();
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
        if (err) *err = std::strerror(errno);
        return false;
    }
    struct stat sb{};
    if (fstat(fd, &sb) != 0 || sb.st_size <= 0) {
        ::close(fd);
        if (err) *err = "empty file";
        return false;
    }
    void* m = mmap(nullptr, static_cast<size_t>(sb.st_size), PROT_READ, MAP_SHARED, fd, 0);
    const int e = errno;
    ::close(fd);   // the mapping keeps the file
    if (m == MAP_FAILED) {
        if (err) *err = "cannot map: " + std::string(std::strerror(e));
        return false;
    }
    madvise(m, static_cast<size_t>(sb.st_size), MADV_SEQUENTIAL);
    data_ = static_cast<const uint8_t*>(m);
    size_ = static_cast<uint64_t>(sb.st_size);
    return true;
}

void FsMappedFile::close() {
    if (data_) munmap(const_cast<uint8_t*>(data_), static_cast<size_t>(size_));
    data_ = nullptr;
    size_ = 0;
}

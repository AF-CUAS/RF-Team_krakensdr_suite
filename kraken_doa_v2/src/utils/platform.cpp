// See platform.hpp. Identical in heimdall_v2/src/core/ and
// kraken_doa_v2/src/utils/ except for the #include line below.
#include "utils/platform.hpp"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <thread>
#include <vector>

#include <climits>
#include <ctime>
#include <fstream>
#include <sstream>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>

namespace platform {

namespace {
// One live process below this one. `start` tells a reused pid from the
// process that had it before (any unit, only compared for equality).
struct ProcCpu {
    int64_t pid;
    uint64_t start;
    uint64_t cpu_ns;
};
bool list_descendants(std::vector<ProcCpu>* out);   // per platform, below; without this process
}  // namespace


void install_stop_handler(void (*on_stop)(int sig)) {
    signal(SIGINT, on_stop);
    signal(SIGTERM, on_stop);
    // SIGHUP too: tmux kill-session (run.sh stop, the systemd unit's stop)
    // and a closed terminal deliver it - without a handler it killed the
    // process outright, skipping its orderly shutdown
    signal(SIGHUP, on_stop);
}

bool stop_is_urgent() { return false; }

void wait_stop_request(int max_ms) { std::this_thread::sleep_for(std::chrono::milliseconds(max_ms)); }

bool stdout_is_terminal() { return isatty(STDOUT_FILENO); }

StdoutKind stdout_kind() { return isatty(STDOUT_FILENO) ? StdoutKind::Console : StdoutKind::Redirected; }

void console_init() {}

void fast_exit(int code) { _Exit(code); }

std::string exe_dir() {
    char buf[PATH_MAX];
    const ssize_t n = readlink("/proc/self/exe", buf, sizeof buf - 1);
    if (n <= 0) return ".";
    std::string p(buf, static_cast<size_t>(n));
    const size_t k = p.find_last_of('/');
    return k == std::string::npos ? std::string(".") : (k == 0 ? std::string("/") : p.substr(0, k));
}

void chdir_to_exe_dir_if_missing(const char*) {}

bool console_enable_vt() { return isatty(STDOUT_FILENO); }

void console_restore() {}

bool console_size(int* cols, int* rows) {
    winsize ws{};
    if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) != 0 || ws.ws_col == 0 || ws.ws_row == 0) return false;
    *cols = ws.ws_col;
    *rows = ws.ws_row;
    return true;
}

bool cpu_times(uint64_t* idle, uint64_t* total) {
    std::ifstream f("/proc/stat");
    std::string cpu;
    uint64_t v[8] = {0, 0, 0, 0, 0, 0, 0, 0};   // user nice system idle iowait irq softirq steal
    if (!(f >> cpu) || cpu != "cpu") return false;
    for (auto& x : v) f >> x;
    if (!f) return false;
    *idle = v[3] + v[4];
    *total = v[0] + v[1] + v[2] + v[3] + v[4] + v[5] + v[6] + v[7];
    return true;
}

bool mem_info(uint64_t* total_bytes, uint64_t* available_bytes) {
    std::ifstream f("/proc/meminfo");
    std::string line;
    uint64_t total_kb = 0, avail_kb = 0;
    bool have_t = false, have_a = false;
    while (std::getline(f, line) && !(have_t && have_a)) {
        std::istringstream ss(line);
        std::string key;
        uint64_t kb = 0;
        ss >> key >> kb;
        if (key == "MemTotal:") { total_kb = kb; have_t = true; }
        else if (key == "MemAvailable:") { avail_kb = kb; have_a = true; }
    }
    if (!have_t) return false;
    *total_bytes = total_kb * 1024;
    *available_bytes = avail_kb * 1024;
    return true;
}

float cpu_temperature_c() {
    std::ifstream f("/sys/class/thermal/thermal_zone0/temp");
    long long milli = 0;
    if (!(f >> milli)) return -1.0f;
    return static_cast<float>(milli) / 1000.0f;
}

namespace {
// /proc/<pid>/stat of every process (a few hundred small reads), then the
// ones below this process by their parent pids. /proc lists processes, not
// threads, and a child's parent is the process, whichever thread started it.
bool list_descendants(std::vector<ProcCpu>* out) {
    struct Row {
        long pid, ppid;
        unsigned long long ticks, start;
        bool taken;
    };
    std::vector<Row> rows;
    DIR* dir = opendir("/proc");
    if (!dir) return false;
    char path[64], buf[1024];
    while (const dirent* e = readdir(dir)) {
        if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
        std::snprintf(path, sizeof path, "/proc/%.20s/stat", e->d_name);
        const int fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) continue;   // exited meanwhile
        const ssize_t n = read(fd, buf, sizeof buf - 1);
        close(fd);
        if (n <= 0) continue;
        buf[n] = '\0';
        // "pid (comm) state ppid pgrp session tty tpgid flags minflt cminflt
        // majflt cmajflt utime stime cutime cstime priority nice threads
        // itrealvalue starttime ..."; comm may hold spaces and ')'
        const char* p = std::strrchr(buf, ')');
        Row r{};
        unsigned long long ut = 0, st = 0;
        if (!p || std::sscanf(p + 1,
                              " %*c %ld %*d %*d %*d %*d %*u %*u %*u %*u %*u %llu %llu %*d %*d %*d %*d %*d %*d %llu",
                              &r.ppid, &ut, &st, &r.start) != 4)
            continue;
        r.pid = std::atol(e->d_name);
        r.ticks = ut + st;
        rows.push_back(r);
    }
    closedir(dir);

    long hz = sysconf(_SC_CLK_TCK);
    if (hz <= 0) hz = 100;
    const long self = getpid();
    std::vector<long> tree{self};
    for (size_t i = 0; i < tree.size(); i++) {
        const long parent = tree[i];
        for (Row& r : rows) {
            if (r.taken || r.ppid != parent || r.pid == self) continue;
            r.taken = true;
            tree.push_back(r.pid);
            out->push_back({r.pid, r.start, r.ticks * 1000000000ull / static_cast<unsigned long long>(hz)});
        }
    }
    return true;
}
}  // namespace

bool process_cpu_ns(uint64_t* ns) {
    timespec ts{};
    if (clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts) != 0) return false;
    *ns = static_cast<uint64_t>(ts.tv_sec) * 1000000000ull + static_cast<uint64_t>(ts.tv_nsec);
    return true;
}

int cpu_count() {
    const long n = sysconf(_SC_NPROCESSORS_ONLN);
    return n > 0 ? static_cast<int>(n) : 1;
}

std::string host_name() {
    char buf[256];
    if (gethostname(buf, sizeof buf) != 0) return {};
    buf[sizeof buf - 1] = '\0';
    return buf;
}

std::string host_fqdn() { return {}; }

void keep_system_awake() {}

void raise_process_priority() {}

const char* os_name() { return "linux"; }


bool process_tree_cpu_ns(uint64_t* ns) {
    static std::mutex mtx;
    static std::vector<ProcCpu> prev;    // the descendants at the previous call, sorted by pid
    static uint64_t descendants_ns = 0;  // what they used between the calls so far
    uint64_t self = 0;
    if (!process_cpu_ns(&self)) return false;
    std::lock_guard<std::mutex> lock(mtx);
    std::vector<ProcCpu> cur;
    if (list_descendants(&cur)) {
        std::sort(cur.begin(), cur.end(), [](const ProcCpu& a, const ProcCpu& b) { return a.pid < b.pid; });
        for (const ProcCpu& c : cur) {
            const auto p = std::lower_bound(prev.begin(), prev.end(), c.pid,
                                            [](const ProcCpu& a, int64_t pid) { return a.pid < pid; });
            // a process seen for the first time only sets its baseline: its
            // whole CPU time so far in one step would show as a spike
            if (p != prev.end() && p->pid == c.pid && p->start == c.start && c.cpu_ns > p->cpu_ns)
                descendants_ns += c.cpu_ns - p->cpu_ns;
        }
        prev = std::move(cur);
    }
    *ns = self + descendants_ns;
    return true;
}

}  // namespace platform

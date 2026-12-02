#pragma once
// Process lifecycle + console. The same file in heimdall_v2/src/core/ and
// kraken_doa_v2/include/utils/ (platform.cpp next to each: identical but for
// its #include line) - keep them identical.
#include <cstdint>
#include <string>

namespace platform {

// Stop requests -> on_stop(sig): SIGINT, SIGTERM, SIGHUP (tmux kill-session / a
// closed terminal). on_stop only records the request (it runs in a signal
// handler).
void install_stop_handler(void (*on_stop)(int sig));

// true once the OS will end the process soon whatever it does. Never on Linux.
bool stop_is_urgent();

// Sleeps max_ms.
void wait_stop_request(int max_ms);

// stdout is an interactive terminal (dashboard / live logs) - not a file or
// pipe.
bool stdout_is_terminal();

// What stdout is, for "discard routine output when logging to a file":
// Console or Redirected (isatty); Pty is never reported.
enum class StdoutKind { Console, Pty, Redirected };
StdoutKind stdout_kind();

// First thing in main(); no-op.
void console_init();

// Ends the process at once, without running destructors (_Exit).
[[noreturn]] void fast_exit(int code);

// Directory of the running executable (UTF-8, no trailing separator).
std::string exe_dir();

// No-op.
void chdir_to_exe_dir_if_missing(const char* marker);

// Console for the dashboard: nothing to set up (false / no-op).
bool console_enable_vt();
void console_restore();

// Visible console window size; false if unknown.
bool console_size(int* cols, int* rows);

// System load for the dashboards / status: cumulative CPU counters (idle,
// total; any unit - use the difference of two calls), RAM in bytes, CPU
// temperature in degrees C (-1 = unknown). Linux: /proc/stat, /proc/meminfo (MemTotal, MemAvailable),
// /sys/class/thermal/thermal_zone0.
bool cpu_times(uint64_t* idle, uint64_t* total);
bool mem_info(uint64_t* total_bytes, uint64_t* available_bytes);
float cpu_temperature_c();

// CPU time the program has used so far (user + kernel, all threads), in
// nanoseconds: cumulative counters like cpu_times - use the difference of
// two calls. Divided by the wall time between the calls times cpu_count()
// it is the program's share of the whole machine, the scale cpu_times'
// busy share has (one full core of four = 25 %).
//  process_cpu_ns:      this process alone
//  process_tree_cpu_ns: this process and every live process below it
//    (kraken_doa: the decoder plugins, the whisper / AI / test-signal helpers
//    and what those start). Each call lists the processes (Linux: every
//    /proc/<pid>/stat)
//    and adds what each descendant used since the previous call, so call it
//    about once a second, not per frame. A descendant counts from the call
//    that first sees it to the last call before it exits: short-lived
//    helpers are under-counted, and an exit never makes the counter jump.
//    Thread-safe.
// cpu_count: logical CPUs online (at least 1).
bool process_cpu_ns(uint64_t* ns);
bool process_tree_cpu_ns(uint64_t* ns);
int cpu_count();

// This machine's host name ("" if unknown). host_fqdn: always "".
std::string host_name();
std::string host_fqdn();

// No-op.
void keep_system_awake();

// "linux"
// (status JSON "platform").
const char* os_name();

// No-op.
void raise_process_priority();

}  // namespace platform

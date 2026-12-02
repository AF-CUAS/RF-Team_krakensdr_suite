#pragma once
// One child-process API for kraken_doa and its plugins (kproc).
// posix_spawn / fork + exec, pipe2(O_CLOEXEC), closefrom(3), poll, waitpid,
// kill / killpg (src/utils/process_posix.cpp).
// No POSIX headers here.
// Thread rules: one thread at a time drives a Process (spawn, I/O, try_wait,
// close); kill(), terminate() and pid() may be called from any thread, also
// while another thread blocks in wait() / read().
// plugins/Makefile compiles the same sources into libkrakendig.a (the TETRA
// codec helpers of plugins/lib/dig_vocoder.cpp).
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace kproc {

// ---- executables / PATH ----------------------------------------------------
inline constexpr const char* EXE_SUFFIX = "";
inline constexpr char PATH_LIST_SEP = ':';

// "plugins/x/build/decoder" -> itself
std::string exe_path(const std::string& path_without_suffix);

// a regular file with access(X_OK)
bool is_executable(const std::string& path);

// execvp-style lookup of a bare name (no '/'): every PATH entry in order.
// "" if not found.
std::string find_in_path(const std::string& name);

// The Python 3 interpreter as an argv prefix: {"python3"} (spawn with
// search_path = true).
const std::vector<std::string>& python_argv();
std::vector<std::string> python_cmd(std::vector<std::string> script_and_args);   // python_argv() + args

// Lower the CALLING process's priority (child side, kraken_whisper):
// setpriority(PRIO_PROCESS, 0, 10)
void lower_own_priority();

// ---- spawning ---------------------------------------------------------------
enum class Stdio : uint8_t {
    Inherit,        // the parent's own stream
    Null,           // /dev/null
    Pipe,           // a pipe to this Process object (parent end non-blocking)
    SameAsStdout,   // stderr only: the very same pipe as stdout (2>&1)
    Handle,         // an end of a PipePair (chaining two children)
};
enum class Stream : uint8_t { Out = 1, Err = 2 };
enum class Priority : uint8_t {
    Normal,
    Below,          // nice 10
    Idle,           // nice 19
};
enum class Console : uint8_t {   // ignored
    Auto,
    Share,
    Hidden,
    None,
};

class PipePair;   // below

struct SpawnOptions {
    std::vector<std::string> argv;            // UTF-8; argv[0] = program (a path, or a bare name with search_path)
    bool search_path = false;                 // posix_spawnp semantics (find_in_path) for a bare argv[0]
    Stdio in = Stdio::Inherit, out = Stdio::Inherit, err = Stdio::Inherit;
    const PipePair* in_pair = nullptr;        // in == Handle: the pair's read end
    const PipePair* out_pair = nullptr;       // out == Handle: the pair's write end
    size_t in_pipe_bytes = 0;                 // stdin pipe buffer: F_SETPIPE_SZ (best effort); 0 = system default
    size_t out_pipe_bytes = 0, err_pipe_bytes = 0;   // not used
    std::vector<std::pair<std::string, std::string>> env_set;   // added / replaced; the rest is inherited
    std::vector<std::string> env_unset;
    std::string cwd;                          // "" = inherit
    Priority priority = Priority::Normal;
    bool kill_tree = false;                   // its own process group, kill()/terminate() signal the group
    Console console = Console::Auto;
};

struct ExitStatus {
    enum class Kind : uint8_t { None, Exited, Signaled };
    Kind kind = Kind::None;
    int code = 0;              // Exited: WEXITSTATUS (0..255)
    int signal = 0;            // Signaled: WTERMSIG
    uint32_t raw = 0;          // waitpid status
    bool killed_by_us = false; // kill() / terminate() was called and the code is the one it set

    bool exited() const { return kind == Kind::Exited; }
    bool signaled() const { return kind == Kind::Signaled; }
    bool ok() const { return exited() && code == 0; }
    int shell_code() const { return exited() ? code : 128 + signal; }   // ai_manager's "exit" event
    // strsignal(signal)
    std::string signal_name() const;
    std::string describe() const;   // "exited with status N" | "crashed (<signal_name>)"
    static ExitStatus from_wait_status(int st);
};

class Process {
public:
    Process();
    ~Process();   // still running: kill() + wait(); then close()
    Process(const Process&) = delete;
    Process& operator=(const Process&) = delete;

    // false + *err (strerror-style: "No such file or directory", "Exec format error", "Argument list too
    // long", "Permission denied") and *err_code (an errno value)
    bool spawn(const SpawnOptions& o, std::string* err, int* err_code = nullptr);
    bool started() const;
    long pid() const;   // for log lines; -1 before spawn

    // ---- pipes (streams spawned as Stdio::Pipe) ----
    // Non-blocking write: > 0 = bytes accepted, 0 = would block (pipe full),
    // -1 = broken pipe / stdin closed
    ptrdiff_t write_some(const void* p, size_t n);
    // Non-blocking read: > 0 bytes, 0 = nothing now, -1 = EOF (everything the child wrote before closing or
    // exiting has been returned; also for a stream that isn't a Pipe), -2 = error
    ptrdiff_t read_some(Stream s, void* p, size_t n);
    // Blocking read: > 0 bytes, 0 = timeout, -1 = EOF, -2 = error; timeout_ms < 0 = forever
    ptrdiff_t read(Stream s, void* p, size_t n, int timeout_ms);
    // Until stdout is readable / at EOF, or (want_write_in) stdin can take more, or ms passed
    // (= poll() on {out POLLIN, in POLLOUT})
    void wait_io(int ms, bool want_read_out, bool want_write_in);
    bool stdin_open() const;
    void close_stdin();   // EOF for the child once it has read everything write_some accepted; never blocks

    // ---- exit ----
    bool try_wait(ExitStatus* st);            // non-blocking reap
    ExitStatus wait();                        // blocking
    bool wait_for(int ms, ExitStatus* st);    // reaped within ms?
    void kill();        // SIGKILL (killpg with kill_tree); no-op once reaped
    void terminate();   // SIGTERM (killpg with kill_tree)
    void close();       // cancel pending I/O, close pipes / process; a child not reaped yet is kill()ed and reaped first (as the
                        //   destructor), so no zombie / orphan is left. spawn() on a used Process close()s it first.

private:
    struct Impl;
    std::unique_ptr<Impl> d_;
};

// Runs argv with stdin = Null, stdout = Pipe (first max_bytes kept, the rest drained), stderr = Null; at
// timeout_ms kill() + wait(). true = finished in time and exited 0 (dig::run_and_capture's rule).
bool run_capture(const std::vector<std::string>& argv, int timeout_ms, std::string* out, ExitStatus* st = nullptr,
                 size_t max_bytes = 1u << 20, bool search_path = false, Console console = Console::None);

// An anonymous pipe whose ends go to two children (TetraCodec: cdecoder's stdout -> sdecoder's stdin).
// close() after both children are spawned.
class PipePair {
public:
    PipePair();
    ~PipePair();
    bool create(size_t buffer_bytes, std::string* err);
    void close();

private:
    friend class Process;
    struct Impl;
    std::unique_ptr<Impl> d_;
};

}  // namespace kproc

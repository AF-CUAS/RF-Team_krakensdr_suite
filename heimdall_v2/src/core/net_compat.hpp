#pragma once
// Socket portability: BSD sockets. Header-only; the SAME
// file in heimdall_v2/src/core/ and kraken_doa_v2/include/utils/ - keep the two
// identical (each app builds on its own). The sock_* calls are the BSD calls
// on Linux - same behaviour as calling them directly.
#include <cerrno>
#include <cstddef>
#include <cstring>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>


inline bool sock_startup() { return true; }
inline int sock_socket(int domain, int type, int protocol) { return ::socket(domain, type, protocol); }
inline int sock_close(int fd) { return ::close(fd); }
inline bool sock_set_nonblocking(int fd, bool on = true) {
    const int fl = fcntl(fd, F_GETFL);
    return fl >= 0 && fcntl(fd, F_SETFL, on ? (fl | O_NONBLOCK) : (fl & ~O_NONBLOCK)) >= 0;
}
inline int sock_accept(int fd, sockaddr* addr, socklen_t* len) { return ::accept(fd, addr, len); }
inline int sock_accept4(int fd, sockaddr* addr, socklen_t* len, int flags) { return ::accept4(fd, addr, len, flags); }
inline int sock_bind(int fd, const sockaddr* addr, socklen_t len) { return ::bind(fd, addr, len); }
inline int sock_listen(int fd, int backlog) { return ::listen(fd, backlog); }
inline int sock_connect(int fd, const sockaddr* addr, socklen_t len) { return ::connect(fd, addr, len); }
inline int sock_shutdown(int fd, int how) { return ::shutdown(fd, how); }
inline ssize_t sock_send(int fd, const void* buf, size_t len, int flags) { return ::send(fd, buf, len, flags); }
inline ssize_t sock_sendto(int fd, const void* buf, size_t len, int flags, const sockaddr* to, socklen_t tolen) {
    return ::sendto(fd, buf, len, flags, to, tolen);
}
inline ssize_t sock_recv(int fd, void* buf, size_t len, int flags) { return ::recv(fd, buf, len, flags); }
inline ssize_t sock_recvfrom(int fd, void* buf, size_t len, int flags, sockaddr* from, socklen_t* fromlen) {
    return ::recvfrom(fd, buf, len, flags, from, fromlen);
}
inline int sock_setsockopt(int fd, int level, int name, const void* val, socklen_t len) {
    return ::setsockopt(fd, level, name, val, len);
}
inline int sock_getsockopt(int fd, int level, int name, void* val, socklen_t* len) {
    return ::getsockopt(fd, level, name, val, len);
}
inline int sock_poll(pollfd* fds, unsigned long n, int timeout_ms) {
    return ::poll(fds, static_cast<nfds_t>(n), timeout_ms);
}
inline int sock_select(int nfds, fd_set* r, fd_set* w, fd_set* e, timeval* tv) { return ::select(nfds, r, w, e, tv); }
inline bool sock_set_keepalive(int fd, int idle_s, int interval_s, int count) {
    int on = 1;
    return setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof on) == 0 &&
           setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle_s, sizeof idle_s) == 0 &&
           setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval_s, sizeof interval_s) == 0 &&
           setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof count) == 0;
}
inline int sock_connect_timeout(int fd, const sockaddr* addr, socklen_t len, int timeout_ms) {
    const int fl = fcntl(fd, F_GETFL);
    fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    int rc = 0;
    if (::connect(fd, addr, len) != 0) {
        if (errno != EINPROGRESS) {
            rc = -1;
        } else {
            pollfd p{fd, POLLOUT, 0};
            const int n = ::poll(&p, 1, timeout_ms);
            if (n == 0) {
                errno = ETIMEDOUT;
                rc = -1;
            } else if (n < 0) {
                rc = -1;
            } else {
                int err = 0;
                socklen_t el = sizeof err;
                getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &el);
                if (err) {
                    errno = err;
                    rc = -1;
                }
            }
        }
    }
    const int e = errno;
    fcntl(fd, F_SETFL, fl);
    errno = e;
    return rc;
}
inline void sock_loopback_fast_refuse(int) {}
inline bool sock_fits_fd_set(int fd, int sockets_in_set) {
    (void)sockets_in_set;
    return fd < FD_SETSIZE;
}

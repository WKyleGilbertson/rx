#define _GNU_SOURCE
#include "l1if_hal.h"

#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>

// =============================================================================
// Networking HAL (UDP Broadcast/Listener & TCP Client)
// =============================================================================

int hal_net_udp_open_broadcast(void) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    int broadcast_enable = 1;
    setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &broadcast_enable, sizeof(broadcast_enable));

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

int hal_net_udp_open_listener(uint16_t port) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(fd);
        return -1;
    }

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

ssize_t hal_net_udp_broadcast(int fd, uint16_t port, const void *buf, size_t len) {
    if (fd < 0 || !buf || len == 0) return -1;
    struct sockaddr_in baddr;
    memset(&baddr, 0, sizeof(baddr));
    baddr.sin_family      = AF_INET;
    baddr.sin_port        = htons(port);
    baddr.sin_addr.s_addr = inet_addr("255.255.255.255");
    return sendto(fd, buf, len, MSG_DONTWAIT, (struct sockaddr *)&baddr, sizeof(baddr));
}

ssize_t hal_net_udp_recv(int fd, void *buf, size_t max_len) {
    if (fd < 0 || !buf || max_len == 0) return -1;
    return recvfrom(fd, buf, max_len, MSG_DONTWAIT, NULL, NULL);
}

int hal_net_tcp_open_listener(uint16_t port) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    int reuse = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family      = AF_INET;
    addr.sin_port        = htons(port);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(fd);
        return -1;
    }
    if (listen(fd, 8) < 0) {
        close(fd);
        return -1;
    }

    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

int hal_net_tcp_accept(int listen_fd) {
    if (listen_fd < 0) return -1;
    int cfd = accept(listen_fd, NULL, NULL);
    if (cfd < 0) return -1;
    int flags = fcntl(cfd, F_GETFL, 0);
    if (flags >= 0) fcntl(cfd, F_SETFL, flags | O_NONBLOCK);
    return cfd;
}

int hal_net_tcp_connect(const char *host, uint16_t port, int timeout_sec) {
    if (!host) return -1;
    struct hostent *he = gethostbyname(host);
    if (!he) return -1;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    struct sockaddr_in srv;
    memset(&srv, 0, sizeof(srv));
    srv.sin_family = AF_INET;
    srv.sin_port   = htons(port);
    memcpy(&srv.sin_addr, he->h_addr_list[0], he->h_length);

    struct timeval tv;
    tv.tv_sec  = timeout_sec;
    tv.tv_usec = 0;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, (const char *)&tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, (const char *)&tv, sizeof(tv));

    if (connect(fd, (struct sockaddr *)&srv, sizeof(srv)) < 0) {
        close(fd);
        return -1;
    }

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

ssize_t hal_net_tcp_send(int fd, const void *buf, size_t len) {
    if (fd < 0 || !buf || len == 0) return -1;
    return send(fd, buf, len, MSG_NOSIGNAL | MSG_DONTWAIT);
}

ssize_t hal_net_tcp_recv(int fd, void *buf, size_t max_len) {
    if (fd < 0 || !buf || max_len == 0) return -1;
    return recv(fd, buf, max_len, MSG_DONTWAIT);
}

void hal_net_close(int fd) {
    if (fd >= 0) close(fd);
}

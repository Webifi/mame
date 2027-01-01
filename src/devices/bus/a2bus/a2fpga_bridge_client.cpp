#include "a2fpga_bridge.h"
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
  #define WIN32_LEAN_AND_MEAN
  #include <winsock2.h>
  #include <ws2tcpip.h>
  typedef SOCKET sock_t;
  #define CLOSESOCK closesocket
#else
  #include <sys/socket.h>
  #include <netinet/in.h>
  #include <netinet/tcp.h>
  #include <arpa/inet.h>
  #include <unistd.h>
  typedef int sock_t;
  #define CLOSESOCK close
#endif

struct a2fpga_client {
    sock_t fd;
};

static int send_all(sock_t fd, const void* buf, size_t n) {
    const uint8_t* p = (const uint8_t*)buf;
    while (n > 0) {
        int w = (int)send(fd, (const char*)p, (int)n, 0);
        if (w <= 0) return -1;
        p += w; n -= (size_t)w;
    }
    return 0;
}

static int recv_all(sock_t fd, void* buf, size_t n) {
    uint8_t* p = (uint8_t*)buf;
    while (n > 0) {
        int r = (int)recv(fd, (char*)p, (int)n, 0);
        if (r <= 0) return -1;
        p += r; n -= (size_t)r;
    }
    return 0;
}

a2fpga_client_t* a2fpga_client_connect(const char* host, uint16_t port) {
#ifdef _WIN32
    static int wsa_inited = 0;
    if (!wsa_inited) { WSADATA w; WSAStartup(MAKEWORD(2,2), &w); wsa_inited = 1; }
#endif
    sock_t fd = socket(AF_INET, SOCK_STREAM, 0);
    if ((int)fd < 0) return NULL;
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port ? port : A2FPGA_DEFAULT_PORT);
    inet_pton(AF_INET, host ? host : "127.0.0.1", &addr.sin_addr);
    if (connect(fd, (struct sockaddr*)&addr, sizeof(addr)) != 0) {
        CLOSESOCK(fd);
        return NULL;
    }
    int nodelay = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, (const char*)&nodelay, sizeof(nodelay));
    a2fpga_client_t* c = (a2fpga_client_t*)malloc(sizeof(a2fpga_client_t));
    c->fd = fd;
    return c;
}

void a2fpga_client_close(a2fpga_client_t* c) {
    if (!c) return;
    CLOSESOCK(c->fd);
    free(c);
}

int a2fpga_client_reset(a2fpga_client_t* c, int reset_cycles) {
    uint8_t cmd = A2FPGA_CMD_RESET;
    int32_t cyc = reset_cycles;
    uint8_t ok = 0;
    if (send_all(c->fd, &cmd, 1) || send_all(c->fd, &cyc, sizeof(cyc)) || recv_all(c->fd, &ok, 1)) return -1;
    return ok;
}

int a2fpga_client_set_mode(a2fpga_client_t* c, a2fpga_timing_mode_t mode, uint32_t max_skew_14m_ticks) {
    uint8_t cmd = A2FPGA_CMD_SETMODE;
    uint32_t p[2] = { (uint32_t)mode, max_skew_14m_ticks };
    uint8_t ok = 0;
    if (send_all(c->fd, &cmd, 1) || send_all(c->fd, p, sizeof(p)) || recv_all(c->fd, &ok, 1)) return -1;
    return ok;
}

int a2fpga_client_bus_cycle(a2fpga_client_t* c, const a2fpga_bus_cycle_t* cyc, a2fpga_bus_result_t* out) {
    uint8_t cmd = A2FPGA_CMD_CYCLE;
    a2fpga_bus_result_t tmp;
    if (send_all(c->fd, &cmd, 1) || send_all(c->fd, cyc, sizeof(*cyc)) || recv_all(c->fd, &tmp, sizeof(tmp))) return -1;
    if (out) *out = tmp;
    return 0;
}

int a2fpga_client_sync(a2fpga_client_t* c, uint64_t target_ticks_14m, a2fpga_bus_result_t* out) {
    uint8_t cmd = A2FPGA_CMD_SYNC;
    a2fpga_bus_result_t tmp;
    if (send_all(c->fd, &cmd, 1) || send_all(c->fd, &target_ticks_14m, sizeof(target_ticks_14m)) || recv_all(c->fd, &tmp, sizeof(tmp))) return -1;
    if (out) *out = tmp;
    return 0;
}

int a2fpga_client_get_frame(a2fpga_client_t* c, uint32_t last_seen_seq,
                            a2fpga_frame_header_t* hdr_out, uint8_t* rgb_out, size_t rgb_cap) {
    uint8_t cmd = A2FPGA_CMD_GET_FRAME;
    a2fpga_frame_header_t hdr;
    if (send_all(c->fd, &cmd, 1) ||
        send_all(c->fd, &last_seen_seq, sizeof(last_seen_seq)) ||
        recv_all(c->fd, &hdr, sizeof(hdr))) {
        return -1;
    }
    if (hdr_out) *hdr_out = hdr;
    if (!hdr.changed) return 0;
    size_t need = (size_t)hdr.width * (size_t)hdr.height * 3;
    if (!rgb_out || rgb_cap < need) {
        // Drain socket so stream stays framed
        uint8_t scratch[4096];
        size_t rem = need;
        while (rem > 0) {
            size_t chunk = rem > sizeof(scratch) ? sizeof(scratch) : rem;
            if (recv_all(c->fd, scratch, chunk)) return -1;
            rem -= chunk;
        }
        return -1;
    }
    if (recv_all(c->fd, rgb_out, need)) return -1;
    return 1;
}

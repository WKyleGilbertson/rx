#include <arpa/inet.h>
#include <cassert>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <vector>

#include "RtkTcpPublisher.hpp"
#include "RxshLink.hpp"

namespace {

int connect_local_tcp(uint16_t port) {
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    assert(fd >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    assert(connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    return fd;
}

void send_local_udp(uint16_t port, const uint8_t* data, size_t len) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    assert(fd >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    const ssize_t n = sendto(fd, data, len, 0, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    assert(n == static_cast<ssize_t>(len));
    close(fd);
}

l1if_rtk_pvt_t sample_rtk_pvt(double tow, uint8_t state, float ratio) {
    l1if_rtk_pvt_t p{};
    p.rtk_state     = state;
    p.num_common_sv = 7U;
    p.ref_prn       = 1U;
    p.base_stid     = 42U;
    p.base_age_ms   = 25U;
    p.tow_sec       = tow;
    p.lat_deg       = 40.015;
    p.lon_deg       = -105.2705;
    p.alt_m         = 1655.2;
    p.enu_e_m       = -7500.5f;
    p.enu_n_m       = -10600.25f;
    p.enu_u_m       = 120.75f;
    p.ratio         = ratio;
    p.sigma_3d_m    = 0.008f;
    return p;
}

bool wait_connected(RxshLink& link, RtkTcpPublisher& pub, const RxshLink::FrameCallback& cb) {
    for (int i = 0; i < 100; ++i) {
        pub.poll();
        link.poll(cb, 1U);
        if (link.is_rtk_tcp_connected() && pub.client_count() >= 1U) return true;
        usleep(5000);
    }
    return false;
}

void test_tcp_stream_and_udp_dedup() {
    RtkTcpPublisher pub;
    assert(pub.start(0U));
    assert(pub.is_listening() && pub.bound_port() > 0U);

    RxshLink link;
    link.set_udp_rx_ports(0U, 0U);
    link.set_rtk_tcp_port(pub.bound_port());
    link.set_rtk_tcp_backoff_ms(20, 100);

    std::vector<std::string> logs;
    std::vector<uint32_t> rx_seqs;
    auto on_frame = [&](const uint8_t*, const RFE_Header_t& hdr, const uint8_t*) {
        if (hdr.pkt_type == PKT_TYPE_RTK_PVT) rx_seqs.push_back(hdr.seq_num);
    };
    assert(link.init("127.0.0.1", true, false, "logs",
                     [&](const std::string& m) { logs.push_back(m); }));
    assert(link.ni_bound_port() > 0U);
    assert(wait_connected(link, pub, on_frame));

    // 1. Publish seq=10 over TCP and verify receipt + GitCI extraction
    const l1if_rtk_pvt_t p1 = sample_rtk_pvt(345600.0, L1IF_RTK_STATE_FIXED, 14.5f);
    uint8_t f1[RtkTcpPublisher::kFramedRtkPvtSize]{};
    const size_t f1_len = RtkTcpPublisher::build_framed_rtk_pvt(p1, 10U, "deadbeefcafe", f1);
    assert(f1_len == 99U);
    assert(pub.publish_frame(f1, f1_len) == 1U);

    for (int i = 0; i < 40 && rx_seqs.empty(); ++i) {
        link.poll(on_frame, 1U);
        usleep(5000);
    }
    assert(rx_seqs.size() == 1U && rx_seqs[0] == 10U);
    assert(link.has_fresh_rtk_pvt());
    l1if_rtk_pvt_t got{};
    assert(link.get_fresh_rtk_pvt(got));
    assert(got.rtk_state == L1IF_RTK_STATE_FIXED && got.base_stid == 42U);
    assert(std::fabs(got.ratio - 14.5f) < 1e-5f);
    assert(link.last_rtkd_git_ci() == "deadbeef");

    // 2. Same seq=10 arrives on UDP 16368 -> must be deduplicated
    send_local_udp(link.ni_bound_port(), f1, sizeof(RFE_Header_t) + sizeof(l1if_rtk_pvt_t));
    for (int i = 0; i < 10; ++i) {
        link.poll(on_frame, 1U);
        usleep(2000);
    }
    assert(rx_seqs.size() == 1U);

    // 3. Next seq=11 arrives on UDP first, then TCP -> delivered once
    const l1if_rtk_pvt_t p2 = sample_rtk_pvt(345601.0, L1IF_RTK_STATE_FLOAT, 2.2f);
    uint8_t f2[RtkTcpPublisher::kFramedRtkPvtSize]{};
    RtkTcpPublisher::build_framed_rtk_pvt(p2, 11U, "12345678abcd", f2);
    send_local_udp(link.ni_bound_port(), f2, sizeof(RFE_Header_t) + sizeof(l1if_rtk_pvt_t));
    for (int i = 0; i < 20 && rx_seqs.size() < 2U; ++i) {
        link.poll(on_frame, 1U);
        usleep(2000);
    }
    assert(rx_seqs.size() == 2U && rx_seqs[1] == 11U);
    assert(pub.publish_frame(f2, sizeof(f2)) == 1U);
    for (int i = 0; i < 10; ++i) {
        link.poll(on_frame, 1U);
        usleep(2000);
    }
    assert(rx_seqs.size() == 2U);
    assert(link.last_rtkd_git_ci() == "12345678");

    // 4. Garbage + bad-CRC + fragmented valid frame on TCP -> resyncs and delivers seq=12
    const l1if_rtk_pvt_t p3 = sample_rtk_pvt(345602.0, L1IF_RTK_STATE_FIXED, 19.0f);
    uint8_t f3[RtkTcpPublisher::kFramedRtkPvtSize]{};
    RtkTcpPublisher::build_framed_rtk_pvt(p3, 12U, "abcdef01", f3);
    uint8_t f3_bad[RtkTcpPublisher::kFramedRtkPvtSize]{};
    std::memcpy(f3_bad, f3, sizeof(f3));
    f3_bad[sizeof(RFE_Header_t)] ^= 0xFFU; // corrupt payload byte

    const uint8_t junk[5] = {0xDE, 0xAD, 0x19, 0x00, 0xFF};
    assert(pub.publish_frame(junk, sizeof(junk)) == 1U);
    assert(pub.publish_frame(f3_bad, sizeof(f3_bad)) == 1U);
    assert(pub.publish_frame(f3, 40U) == 1U);
    link.poll(on_frame, 1U);
    assert(rx_seqs.size() == 2U);
    assert(pub.publish_frame(f3 + 40U, sizeof(f3) - 40U) == 1U);
    for (int i = 0; i < 40 && rx_seqs.size() < 3U; ++i) {
        link.poll(on_frame, 1U);
        usleep(5000);
    }
    assert(rx_seqs.size() == 3U && rx_seqs[2] == 12U);
    assert(logs.empty());
    link.shutdown();
    pub.stop();
}

void test_max_clients_eviction_and_reap() {
    RtkTcpPublisher pub;
    assert(pub.start(0U));
    const uint16_t port = pub.bound_port();

    int c[5] = {-1, -1, -1, -1, -1};
    for (int i = 0; i < 4; ++i) {
        c[i] = connect_local_tcp(port);
        for (int t = 0; t < 20 && pub.client_count() < static_cast<size_t>(i + 1); ++t) {
            pub.poll();
            usleep(2000);
        }
    }
    assert(pub.client_count() == RtkTcpPublisher::kMaxClients);

    // 5th client evicts oldest (c[0]); server retains 4 active clients
    c[4] = connect_local_tcp(port);
    for (int t = 0; t < 20; ++t) {
        pub.poll();
        uint8_t tmp = 0;
        const ssize_t r = recv(c[0], &tmp, 1U, MSG_DONTWAIT);
        if (r == 0) break;
        usleep(2000);
    }
    assert(pub.client_count() == RtkTcpPublisher::kMaxClients);
    uint8_t eof_byte = 0;
    assert(recv(c[0], &eof_byte, 1U, MSG_DONTWAIT) == 0);

    // Close 2 active clients; publisher reaps them cleanly without SIGPIPE
    close(c[1]); c[1] = -1;
    close(c[2]); c[2] = -1;
    for (int t = 0; t < 20 && pub.client_count() > 2U; ++t) {
        pub.poll();
        usleep(2000);
    }
    assert(pub.client_count() == 2U);

    const l1if_rtk_pvt_t p = sample_rtk_pvt(345610.0, L1IF_RTK_STATE_FIXED, 8.0f);
    uint8_t frame[RtkTcpPublisher::kFramedRtkPvtSize]{};
    RtkTcpPublisher::build_framed_rtk_pvt(p, 99U, "01234567", frame);
    assert(pub.publish_frame(frame, sizeof(frame)) == 2U);

    for (int fd : c) {
        if (fd >= 0) close(fd);
    }
    pub.stop();
}

void test_quiet_backoff_and_late_server() {
    // Grab an unused ephemeral port, then close it so connect gets ECONNREFUSED
    RtkTcpPublisher probe;
    assert(probe.start(0U));
    const uint16_t port = probe.bound_port();
    probe.stop();

    RxshLink link;
    link.set_udp_rx_ports(0U, 0U);
    link.set_rtk_tcp_port(port);
    link.set_rtk_tcp_backoff_ms(25, 100);

    std::vector<std::string> logs;
    int rtk_frames = 0;
    auto on_frame = [&](const uint8_t*, const RFE_Header_t& hdr, const uint8_t*) {
        if (hdr.pkt_type == PKT_TYPE_RTK_PVT) ++rtk_frames;
    };
    assert(link.init("127.0.0.1", true, false, "logs",
                     [&](const std::string& m) { logs.push_back(m); }));

    for (int i = 0; i < 20; ++i) {
        link.poll(on_frame, 1U);
        usleep(5000);
    }
    assert(!link.is_rtk_tcp_connected());
    assert(link.rtk_tcp_backoff_ms() > 25); // exponential backoff engaged
    assert(logs.empty());                   // completely quiet when l1ifrtkd is absent

    // Start publisher on that port; link must reconnect quietly and receive 0x19
    RtkTcpPublisher late_pub;
    assert(late_pub.start(port));
    assert(wait_connected(link, late_pub, on_frame));

    const l1if_rtk_pvt_t p = sample_rtk_pvt(345620.0, L1IF_RTK_STATE_FIXED, 11.0f);
    uint8_t frame[RtkTcpPublisher::kFramedRtkPvtSize]{};
    RtkTcpPublisher::build_framed_rtk_pvt(p, 1U, "cafebabe", frame);
    assert(late_pub.publish_frame(frame, sizeof(frame)) == 1U);
    for (int i = 0; i < 40 && rtk_frames == 0; ++i) {
        link.poll(on_frame, 1U);
        usleep(5000);
    }
    assert(rtk_frames == 1);
    assert(link.rtk_tcp_backoff_ms() == 25); // backoff reset on valid frame
    assert(logs.empty());

    // Local implicit-host mode must NOT open TCP 16371
    RxshLink local_link;
    local_link.set_udp_rx_ports(0U, 0U);
    local_link.set_rtk_tcp_port(port);
    assert(local_link.init("127.0.0.1", false, false, "logs", nullptr));
    for (int i = 0; i < 10; ++i) {
        late_pub.poll();
        local_link.poll(nullptr, 1U);
        usleep(2000);
    }
    assert(!local_link.is_rtk_tcp_connected() && !local_link.is_rtk_tcp_connecting());
    assert(late_pub.client_count() == 1U);

    local_link.shutdown();
    link.shutdown();
    late_pub.stop();
}

} // namespace

int main() {
    std::signal(SIGPIPE, SIG_IGN);
    test_tcp_stream_and_udp_dedup();
    test_max_clients_eviction_and_reap();
    test_quiet_backoff_and_late_server();
    std::printf("[PASS] test_rtk_tcp_stream (TCP 16371 publish, non-blocking connect, dedup, eviction, quiet backoff)\n");
    return 0;
}

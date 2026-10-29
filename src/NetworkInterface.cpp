#include "NetworkInterface.hpp"
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>
#include <cstring>
#include <cstdio>

NetworkInterface::NetworkInterface() {
    memset(&broadcast_addr_, 0, sizeof(broadcast_addr_));
}

NetworkInterface::~NetworkInterface() {
    if (udp_fd_ >= 0) {
        close(udp_fd_);
    }
}

bool NetworkInterface::init_udp_broadcast(int port) {
    udp_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_fd_ < 0) return false;

    // Enable broadcasting
    int broadcast_enable = 1;
    setsockopt(udp_fd_, SOL_SOCKET, SO_BROADCAST, &broadcast_enable, sizeof(broadcast_enable));

    // Force non-blocking mode so network stack hiccups never stall the baseband
    int flags = fcntl(udp_fd_, F_GETFL, 0);
    fcntl(udp_fd_, F_SETFL, flags | O_NONBLOCK);

    broadcast_addr_.sin_family = AF_INET;
    broadcast_addr_.sin_port = htons(port);
    broadcast_addr_.sin_addr.s_addr = inet_addr("255.255.255.255");

    return true;
}

void NetworkInterface::broadcast_pvt(const PvtSolution& pvt, int latest_gps_week) {
    if (udp_fd_ < 0 || !pvt.valid) return;

    // Format the EKF Navigation State as a clean JSON payload
    char buf[512];
    int len = snprintf(buf, sizeof(buf),
        "{\"week\":%d,\"tow\":%.3f,\"lat\":%.7f,\"lon\":%.7f,\"alt\":%.2f,"
        "\"vn\":%.3f,\"ve\":%.3f,\"vu\":%.3f,\"clk_bias\":%.3f,\"drift_ppb\":%.1f,\"sats\":%d}",
        latest_gps_week, pvt.rx_tow_sec, pvt.lat_deg, pvt.lon_deg, pvt.alt_m,
        pvt.v_north_mps, pvt.v_east_mps, pvt.v_up_mps, 
        pvt.clock_bias_m, pvt.clock_drift_ppb, pvt.num_sats);

    // Fire and forget
    sendto(udp_fd_, buf, len, 0, (struct sockaddr*)&broadcast_addr_, sizeof(broadcast_addr_));
}
#pragma once

#include <string>
#include <sys/socket.h>
#include <netinet/in.h>
#include "PvtSolver.hpp"

class NetworkInterface {
public:
    NetworkInterface();
    ~NetworkInterface();

    // Initialize UDP broadcast socket
    bool init_udp_broadcast(int port);
    
    // Fire a lightweight JSON datagram with the EKF state
    void broadcast_pvt(const PvtSolution& pvt, int latest_gps_week);

private:
    int udp_fd_ = -1;
    struct sockaddr_in broadcast_addr_;
};
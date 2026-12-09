#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "Ephemeris.h"
#include "NavDecoder.h"
#include "RtcmDecoder.hpp"
#include "RtkSolver.hpp"
#include "l1if_proto.h"

struct RtkNtripConfig {
    bool        enabled    = false;
    std::string host       = "rtk2go.com";
    int         port       = 2101;
    std::string mountpoint = "bldr_SparkFun1";
    std::string user;
    std::string password   = "none";
};

bool load_ntrip_conf(const std::string& path, RtkNtripConfig& out);

class RtkNtripStream {
public:
    RtkNtripStream() = default;
    ~RtkNtripStream() { disconnect(); }

    RtkNtripStream(const RtkNtripStream&) = delete;
    RtkNtripStream& operator=(const RtkNtripStream&) = delete;

    bool connect_caster(const RtkNtripConfig& cfg);
    void disconnect();
    bool is_connected() const { return fd_ >= 0; }
    size_t poll(RtcmDecoder& dec);

private:
    static std::string base64_encode(const std::string& in);

    int         fd_          = -1;
    bool        header_done_ = false;
    std::string header_buf_;
};

class RtkEphemerisBank {
public:
    RtkEphemerisBank();

    void ingest_raw_nav(const l1if_raw_nav_frame_t& raw);
    std::vector<Ephemeris> snapshot() const;
    size_t valid_count() const;

private:
    std::array<std::unique_ptr<NavDecoder>, 33> decoders_;
};

std::vector<RtkRoverObs> sync_obs_to_rover_obs(const l1if_sync_obs_t& obs);
l1if_rtk_pvt_t make_rtk_pvt_packet(const RtkSolution& sol, uint16_t base_stid, double base_tow_sec);
void write_rtk_bin_record(FILE* fp, const l1if_rtk_pvt_t& pkt, uint32_t& seq_num);
int run_rtk_replay(const std::string& nav_bin_path, const std::string& rtcm_path,
                   const std::string& log_path);

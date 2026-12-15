#include "RtkSidecar.hpp"
#include "version.h"
#include "ConstellationManager.hpp"
#include "EphemerisMath.hpp"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fcntl.h>
#include <fstream>
#include <netdb.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

namespace {
#ifdef MSG_NOSIGNAL
constexpr int kTcpSendFlags = MSG_NOSIGNAL;
#else
constexpr int kTcpSendFlags = 0;
#endif

std::string trim_ws(std::string s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) s.erase(s.begin());
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) s.pop_back();
    return s;
}
} // namespace

bool load_ntrip_conf(const std::string& path, RtkNtripConfig& out) {
    std::ifstream fp(path);
    if (!fp.is_open()) return false;
    std::string line;
    while (std::getline(fp, line)) {
        const size_t hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string k = trim_ws(line.substr(0, eq));
        const std::string v = trim_ws(line.substr(eq + 1));
        if (k == "enabled")         out.enabled = (v == "true" || v == "1" || v == "yes");
        else if (k == "host")       out.host = v;
        else if (k == "port")       out.port = std::atoi(v.c_str());
        else if (k == "mountpoint") out.mountpoint = v;
        else if (k == "user")       out.user = v;
        else if (k == "password")   out.password = v;
    }
    return true;
}

std::string RtkNtripStream::base64_encode(const std::string& in) {
    static const char* kB64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string out;
    int val = 0, valb = -6;
    for (uint8_t c : in) {
        val = (val << 8) + c;
        valb += 8;
        while (valb >= 0) { out.push_back(kB64[(val >> valb) & 0x3F]); valb -= 6; }
    }
    if (valb > -6) out.push_back(kB64[((val << 8) >> (valb + 8)) & 0x3F]);
    while (out.size() % 4U) out.push_back('=');
    return out;
}

void RtkNtripStream::disconnect() {
    if (fd_ >= 0) { close(fd_); fd_ = -1; }
    header_done_ = false;
    header_buf_.clear();
}

bool RtkNtripStream::connect_caster(const RtkNtripConfig& cfg) {
    disconnect();
    addrinfo hints{}, *res = nullptr;
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    const std::string port_s = std::to_string(cfg.port);
    if (getaddrinfo(cfg.host.c_str(), port_s.c_str(), &hints, &res) != 0 || !res) return false;
    int fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) { freeaddrinfo(res); return false; }
    int keepalive = 1;
    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));
#ifdef SO_NOSIGPIPE
    int nosigpipe = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &nosigpipe, sizeof(nosigpipe));
#endif
    struct timeval tv{3, 0};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    if (connect(fd, res->ai_addr, res->ai_addrlen) < 0) {
        close(fd);
        freeaddrinfo(res);
        return false;
    }
    freeaddrinfo(res);

    const std::string auth = base64_encode(cfg.user + ":" + cfg.password);
    char req[512];
    const int n = std::snprintf(req, sizeof(req),
        "GET /%s HTTP/1.0\r\n"
        "Host: %s:%d\r\n"
        "User-Agent: NTRIP L1IFCape-RTK/1.0\r\n"
        "Accept: */*\r\n"
        "Authorization: Basic %s\r\n\r\n",
        cfg.mountpoint.c_str(), cfg.host.c_str(), cfg.port, auth.c_str());
    if (n <= 0 || static_cast<size_t>(n) >= sizeof(req)) { close(fd); return false; }
    size_t sent_tot = 0;
    while (sent_tot < static_cast<size_t>(n)) {
        const ssize_t s = send(fd, req + sent_tot, static_cast<size_t>(n) - sent_tot, kTcpSendFlags);
        if (s < 0) {
            if (errno == EINTR) continue;
            close(fd);
            return false;
        }
        if (s == 0) { close(fd); return false; }
        sent_tot += static_cast<size_t>(s);
    }
    const int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    fd_ = fd;
    return true;
}

bool RtkNtripStream::consume_header(RtcmDecoder& dec, size_t& frames) {
    const size_t lf = header_buf_.find('\n');
    if (lf == std::string::npos) {
        if (header_buf_.size() > 1024U) {
            std::fprintf(stderr, "[-] NTRIP header overflow (>1024 B without newline)\n");
            disconnect();
            return false;
        }
        return true;
    }
    std::string status = header_buf_.substr(0, lf);
    if (!status.empty() && status.back() == '\r') status.pop_back();

    // NTRIP v1 casters (e.g., rtk2go/SNIP) reply "ICY 200 OK\r\n" followed immediately by RTCMv3 bytes.
    if (status.rfind("ICY 200", 0) == 0) {
        size_t off = lf + 1U;
        if (off + 2U <= header_buf_.size() &&
            header_buf_[off] == '\r' && header_buf_[off + 1U] == '\n') {
            off += 2U;
        } else if (off + 1U <= header_buf_.size() && header_buf_[off] == '\n') {
            off += 1U;
        }
        header_done_ = true;
        if (off < header_buf_.size()) {
            frames += dec.feed_bytes(
                reinterpret_cast<const uint8_t*>(header_buf_.data() + off),
                header_buf_.size() - off);
        }
        header_buf_.clear();
        return true;
    }
    if (status.rfind("HTTP/", 0) == 0 && status.find(" 200") != std::string::npos) {
        const size_t eoh = header_buf_.find("\r\n\r\n");
        if (eoh == std::string::npos) {
            if (header_buf_.size() > 4096U) {
                std::fprintf(stderr, "[-] NTRIP HTTP header overflow (>4096 B)\n");
                disconnect();
                return false;
            }
            return true;
        }
        header_done_ = true;
        const size_t off = eoh + 4U;
        if (off < header_buf_.size()) {
            frames += dec.feed_bytes(
                reinterpret_cast<const uint8_t*>(header_buf_.data() + off),
                header_buf_.size() - off);
        }
        header_buf_.clear();
        return true;
    }
    std::fprintf(stderr, "[-] NTRIP caster rejected stream: %.80s\n", status.c_str());
    disconnect();
    return false;
}

size_t RtkNtripStream::poll(RtcmDecoder& dec) {
    if (fd_ < 0) return 0;
    uint8_t buf[2048];
    size_t frames = 0;
    while (fd_ >= 0) {
        const ssize_t n = recv(fd_, buf, sizeof(buf), MSG_DONTWAIT);
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            disconnect();
            break;
        }
        if (n == 0) { disconnect(); break; }
        if (!header_done_) {
            header_buf_.append(reinterpret_cast<const char*>(buf), static_cast<size_t>(n));
            if (!consume_header(dec, frames)) break;
        } else {
            frames += dec.feed_bytes(buf, static_cast<size_t>(n));
        }
    }
    return frames;
}

RtkEphemerisBank::RtkEphemerisBank() {
    for (int prn = 1; prn <= 32; ++prn) {
        decoders_[static_cast<size_t>(prn)] = std::make_unique<NavDecoder>(prn);
    }
}

void RtkEphemerisBank::ingest_raw_nav(const l1if_raw_nav_frame_t& raw) {
    if (raw.prn < 1U || raw.prn > 32U || raw.frame_len != 30U) return;
    uint32_t words[10];
    for (int w = 0; w < 10; ++w) {
        words[w] = (static_cast<uint32_t>(raw.data[w * 3 + 0]) << 16) |
                   (static_cast<uint32_t>(raw.data[w * 3 + 1]) << 8)  |
                    static_cast<uint32_t>(raw.data[w * 3 + 2]);
    }
    const int sf_id = static_cast<int>((words[1] >> 2) & 0x07U);
    if (sf_id >= 1 && sf_id <= 5) {
        decoders_[raw.prn]->ingest_stored_subframe(sf_id, words);
    }
}

std::vector<Ephemeris> RtkEphemerisBank::snapshot() const {
    std::vector<Ephemeris> out;
    for (int prn = 1; prn <= 32; ++prn) {
        const auto& d = decoders_[static_cast<size_t>(prn)];
        if (d && d->has_ephemeris()) out.push_back(d->get_ephemeris());
    }
    return out;
}

size_t RtkEphemerisBank::valid_count() const {
    size_t cnt = 0;
    for (int prn = 1; prn <= 32; ++prn) {
        if (decoders_[static_cast<size_t>(prn)] && decoders_[static_cast<size_t>(prn)]->has_ephemeris()) ++cnt;
    }
    return cnt;
}

IonoParams RtkEphemerisBank::iono_params() const {
    return ConstellationManager::getInstance().getIono();
}

std::vector<RtkRoverObs> sync_obs_to_rover_obs(const l1if_sync_obs_t& obs) {
    std::vector<RtkRoverObs> out;
    const int cnt = std::min<int>(obs.num_svs, L1IF_PROTO_MAX_CH);
    for (int i = 0; i < cnt; ++i) {
        const auto& sv = obs.svs[i];
        if (sv.prn < 1U || sv.prn > 32U || (sv.flags & L1IF_OBS_FLAG_IS_SBAS) != 0U) continue;
        if ((sv.flags & L1IF_OBS_FLAG_ADR_VALID) == 0U || sv.pseudorange_m < 1e6) continue;
        RtkRoverObs ro;
        ro.prn               = sv.prn;
        ro.pseudorange_m     = sv.pseudorange_m;
        // SYNC_OBS carrier_phase_cycles integrates +doppler; negate to match RTCM/RINEX +range/lambda sign.
        ro.carrier_phase_cyc = -sv.carrier_phase_cycles;
        ro.cn0_dbhz          = sv.cn0_dbhz;
        ro.cycle_slip        = (sv.flags & L1IF_OBS_FLAG_CYC_SLIP) != 0U;
        ro.half_cycle_amb    = (sv.flags & L1IF_OBS_FLAG_HALF_CYC) != 0U;
        out.push_back(ro);
    }
    return out;
}

l1if_rtk_pvt_t make_rtk_pvt_packet(const RtkSolution& sol, uint16_t base_stid, double base_tow_sec) {
    l1if_rtk_pvt_t p{};
    p.rtk_state     = static_cast<uint8_t>(sol.status);
    p.num_common_sv = static_cast<uint8_t>(std::max(0, sol.num_common_sv));
    p.ref_prn       = sol.ref_prn;
    p.base_stid     = base_stid;
    const double dt_ms = std::fabs(EphemerisMath::wrap_week_crossover(sol.tow_sec - base_tow_sec)) * 1000.0;
    p.base_age_ms   = static_cast<uint16_t>(std::min(dt_ms, 65535.0));
    p.tow_sec       = sol.tow_sec;
    p.lat_deg       = sol.rover_lat_deg;
    p.lon_deg       = sol.rover_lon_deg;
    p.alt_m         = sol.rover_alt_m;
    p.enu_e_m       = static_cast<float>(sol.baseline_enu_m[0]);
    p.enu_n_m       = static_cast<float>(sol.baseline_enu_m[1]);
    p.enu_u_m       = static_cast<float>(sol.baseline_enu_m[2]);
    p.ratio         = static_cast<float>(sol.ratio);
    p.sigma_3d_m    = static_cast<float>(sol.status == RtkStatus::FIXED ? sol.fixed_sigma_3d_m : sol.float_sigma_3d_m);
    return p;
}

void write_rtk_bin_record(FILE* fp, const l1if_rtk_pvt_t& pkt, uint32_t& seq_num) {
    if (!fp) return;
    uint8_t frame[sizeof(RFE_Header_t) + sizeof(l1if_rtk_pvt_t)]{};
    RFE_Header_t hdr{};
    hdr.pkt_type    = PKT_TYPE_RTK_PVT;
    hdr.fs_rate     = 16368000U;
    hdr.unix_time   = static_cast<uint32_t>(std::time(nullptr));
    hdr.seq_num     = seq_num++;
    std::snprintf(hdr.dev_tag, sizeof(hdr.dev_tag), "rtkd:%.8s", CURRENT_HASH);
    hdr.payload_len = static_cast<uint16_t>(sizeof(l1if_rtk_pvt_t));
    std::memcpy(frame, &hdr, sizeof(hdr));
    std::memcpy(frame + sizeof(hdr), &pkt, sizeof(pkt));
    const uint32_t crc = l1if_crc32q(frame, sizeof(frame));
    std::fwrite(frame, 1, sizeof(frame), fp);
    std::fwrite(&crc, 1, sizeof(crc), fp);
}

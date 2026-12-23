#pragma once
#include "PvtSolver.hpp"
#include "nav_pvt_c.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace WaasBeta2Fixture {

constexpr double RX_LAT = 39.9778;
constexpr double RX_LON = -105.1319;
constexpr double RX_ALT = 1626.0;
constexpr double T0     = 200000.0;

void set_bits(uint8_t* f, int s, int n, uint32_t v);
void set_signed(uint8_t* f, int s, int n, int32_t v);
void init_frame(uint8_t* f, uint8_t mt);
void ingest_both(int geo, uint8_t mt, const uint8_t* f, uint8_t inv, double t);

void send_mt1(int geo, const std::vector<int>& prns, uint8_t iodp, double t);
void send_mt2(int geo, size_t n_slots, uint8_t iodf, uint8_t iodp, uint8_t udrei, double t);
void send_mt7(int geo, uint8_t t_lat, uint8_t iodp, const std::vector<uint8_t>& ais, double t);
void send_mt10(int geo, double t, uint8_t inv = 0);
void send_mt25_zero(int geo, size_t n_slots, uint8_t iodp, double t);
void send_mt26(int geo, uint8_t givei, double t);
void send_mt28_diag(int geo, uint8_t iodp, int s0, int s1, uint8_t exp, uint32_t diag, double t);
void seed_beta2_prns(const std::vector<int>& prns, double t,
                     uint8_t udrei = 2, uint8_t cov_exp = 2, uint32_t cov_diag = 8);

SatObservation make_gps_obs(int prn, double az_deg, double el_deg, double t_rx,
                            double rx_x, double rx_y, double rx_z);
SatObservation make_geo_obs(int prn, double t_rx, double rx_x, double rx_y, double rx_z);
l1if_c_prep_epoch_t run_c_waas_weights(const std::vector<SatObservation>& obs,
                                       double rx_x, double rx_y, double rx_z, uint8_t wmode);

} // namespace WaasBeta2Fixture

#ifndef L1IF_EPHEMERIS_MATH_C_H
#define L1IF_EPHEMERIS_MATH_C_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define L1IF_C_MPS       299792458.0
#define L1IF_MU_EARTH    3.986005e14
#define L1IF_OMEGA_E_DOT 7.2921151467e-5
#define L1IF_F_REL       (-4.442807633e-10)
#define L1IF_WGS84_A     6378137.0
#define L1IF_WGS84_E2    0.00669437999014

typedef struct {
    unsigned int toc;
    double af0;
    double af1;
    double af2;
    double tgd;
    unsigned int toe;
    double ecc;
    double sqrta;
    double m0;
    double crs;
    double cuc;
    double dn;
    double cus;
    double i0;
    double omega0;
    double omega;
    double omegaDot;
    double iDot;
    double cic;
    double cis;
    double crc;
} l1if_c_ephem_t;

typedef struct {
    unsigned int toa;
    double x;
    double y;
    double z;
    double vx;
    double vy;
    double vz;
    double af0;
    double af1;
} l1if_c_waas_ephem_t;

typedef struct {
    bool is_valid;
    double alpha[4];
    double beta[4];
} l1if_c_iono_t;

double l1if_c_wrap_week_crossover(double dt);

void l1if_c_compute_sat_pos_clock(const l1if_c_ephem_t *e, double t_tx,
                                  double *sv_x, double *sv_y, double *sv_z,
                                  double *sv_clk_sec);

void l1if_c_compute_waas_pos_clock(const l1if_c_waas_ephem_t *e, double t_tx,
                                   double *sv_x, double *sv_y, double *sv_z,
                                   double *sv_clk_sec);

void l1if_c_lla_to_ecef(double lat_deg, double lon_deg, double alt_m,
                        double *x, double *y, double *z);

void l1if_c_ecef_to_lla(double x, double y, double z,
                        double *lat_deg, double *lon_deg, double *alt_m);

void l1if_c_compute_az_el(double sv_x, double sv_y, double sv_z,
                          double rx_x, double rx_y, double rx_z,
                          double lat_deg, double lon_deg,
                          double *az_deg, double *el_deg);

double l1if_c_saastamoinen_tropo_delay(double el_deg, double alt_m);

double l1if_c_klobuchar_iono_delay(double lat_deg, double lon_deg,
                                   double az_deg, double el_deg,
                                   double t_gps_sec, const l1if_c_iono_t *iono);

bool l1if_c_solve_4x4(double A[4][4], double b[4], double x[4]);

#ifdef __cplusplus
}
#endif

#endif /* L1IF_EPHEMERIS_MATH_C_H */

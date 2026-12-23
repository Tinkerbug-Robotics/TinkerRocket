/* From the GNSS receiver (gnss repo receiver/core/include/gnss/eph.h at 7511d11), with GLONASS added here. */
/*
 * Broadcast ephemeris and ionosphere parameters, and satellite position from them: GPS
 * (IS-GPS-200), and the same Keplerian set for Galileo (OS SIS ICD) and BeiDou MEO/IGSO
 * (BDS-SIS-ICD), each with its own constants and in its own time (GST seconds of week track
 * GPS's; BDT = GPST - 14 s).
 *
 * GLONASS (sys GNSS_SYS_GLO, ICD L1/L2 FDMA 5.1) broadcasts no Keplerian set: its satellite's
 * state at tb in PZ-90.11 (position, velocity and the Moon's and Sun's acceleration), which the
 * position below integrates (fourth-order Runge-Kutta, 60 s steps, the Earth's J2 term; PZ-90.11
 * sits within centimetres of WGS 84). Its set rides in the same struct, in GPS time like the
 * others so a caller treats it as it does GPS: toe = toc = tb as GPS seconds of week (the
 * broadcast's UTC(SU) + 3 h moved by the leap seconds), week the GPS week of tb; af0 = -tau_n
 * and af1 = +gamma_n (RINEX's own signs: the clock is af0 + af1 (t - toc), relativity already in
 * it), af2 = tgd = 0; glo_pos, glo_vel, glo_acc the state; glo_k the frequency number. The
 * Keplerian fields are unused. iode is tb's index in the day (tb / 900 s), as RTCM 1020 and
 * RINEX file an issue.
 */
#ifndef GNSS_EPH_H
#define GNSS_EPH_H

#ifdef __cplusplus
extern "C" {
#endif

#define GPS_MU       3.986005e14         /* m^3/s^2, IS-GPS-200 */
#define GPS_OMEGA_E  7.2921151467e-5     /* rad/s */
#define GPS_PI_ICD   3.1415926535898     /* the value IS-GPS-200 tells receivers to use */
#define GPS_F_REL    -4.442807633e-10    /* s/m^0.5, relativistic clock term */
#define GAL_MU       3.986004418e14      /* m^3/s^2, OS SIS ICD */
#define BDS_MU       3.986004418e14      /* CGCS2000 */
#define BDS_OMEGA_E  7.2921150e-5        /* rad/s */
#define GAL_F_REL    -4.442807309e-10
#define BDT_MINUS_GPST -14.0             /* s */
#define GLO_MU       3.9860044e14        /* m^3/s^2, PZ-90.11 */
#define GLO_OMEGA_E  7.292115e-5         /* rad/s */
#define GLO_AE       6378136.0           /* m, the equatorial radius */
#define GLO_J20      1.08262575e-3       /* the second zonal harmonic */
#define GLO_F1_HZ    1602.0e6            /* L1OF's centre, k = 0 */
#define GLO_DF1_HZ   562.5e3             /* its step per frequency number */
#define GLO_STEP_S   60.0                /* the integration's step */

#define GNSS_MAX_PRN 63                  /* the largest PRN of any system (BeiDou) */

typedef struct {
    int valid;
    int sys;             /* gnss_sys_t; 0 = GPS */
    int prn;
    int week;            /* full GPS week of toe */
    int iodc, iode, health, ura;
    double toe, toc;     /* s of week */
    double sqrt_a, e, i0, omega0, omega, m0, delta_n, idot, omega_dot;  /* rad, rad/s */
    double cuc, cus, crc, crs, cic, cis;
    double af0, af1, af2, tgd;  /* tgd: GPS TGD; Galileo BGD(E1,E5b); BeiDou the B1C group delay */
    /* BeiDou B-CNAV1's rates (BDS-SIS-ICD-B1C 1.0, 7.2.3; 0 for every LNAV-shaped set, D1's among them): the
     * semi-major axis's (m/s; sqrt_a is A0's, at toe) and the mean motion difference's (rad/s^2). And whether
     * the set has them: RTCM 1042 has no field for either, so a B-CNAV1 set read from one is without them
     * (rates 0) until the board's own message brings them (RtcmEphemeris.h decodeBdsRates), and its orbit
     * is metres off within the set's hours. */
    double adot, delta_n_dot;
    int rates;
    /* The L5 band pilot's group delay, where the L1 band's message carries it (has_tgd5): Galileo BGD(E1,E5a),
     * BeiDou T_GDB2ap (B-CNAV1's, from the gnss-sdr-dev board: its 1042's second delay field and, at full range,
     * its own message behind it, RtcmEphemeris.h). GPS has none: its L5 term, ISC_L5Q5, is in CNAV alone. What an
     * L5 band range takes of it: gps_eph_gd5. */
    double tgd5;
    int has_tgd5;
    /* GLONASS only (above): the state at tb, PZ-90.11, m, m/s, m/s^2, and the frequency number (-7..+6) */
    double glo_pos[3], glo_vel[3], glo_acc[3];
    int glo_k;
} gps_eph_t;

typedef struct {
    int valid;
    double alpha[4], beta[4];
} gps_iono_t;

/*
 * How much longer the satellite's own group delays make its L5 band pilot's pseudorange than its L1 band signal's
 * (the one tgd serves, and gps_sat_pos's clk with it), s: 1 with *gd set, 0 where the message does not say (GPS, or
 * a set without tgd5). The gnss repo's function of the same name (receiver/core/nav/eph.c).
 *   Galileo: a single-frequency user of X takes (f1/fX)^2 BGD from its clock (OS SIS ICD 5.1.5), so E5a's clock is
 *     E1's less ((f1/f5)^2 - 1) BGD(E1,E5a), whichever pair the broadcast clock is for, and its range that much
 *     longer.
 *   BeiDou: a B1C pilot takes T_GDB1Cp and a B2a pilot T_GDB2ap from the B3I clock (B1C ICD 7.5, B2a ICD 7.5).
 */
int gps_eph_gd5(const gps_eph_t *e, double *gd);

/*
 * Satellite position (ECEF at the transmit time, m) and clock correction (s,
 * including the relativistic term and minus TGD, so it applies to an L1-band
 * pseudorange) at system time t (s of week in the ephemeris's own system, the
 * satellite's time corrected for its clock). vel may be NULL.
 */
void gps_sat_pos(const gps_eph_t *e, double t, double pos[3], double vel[3], double *clk);

/* Satellite clock correction at the satellite's own transmit time t_sv (s of week), before the
 * position is known: the relativistic term is included by an iteration. */
double gps_sat_clock(const gps_eph_t *e, double t_sv);

/* t1 - t0 wrapped into +-half a week. */
double gps_time_diff(double t1, double t0);

#ifdef __cplusplus
}
#endif

#endif /* GNSS_EPH_H */

/**
 * @file wmm.c
 * @brief World Magnetic Model WMM2025 (see wmm.h). Test equipment, not airborne software.
 *
 * The terms are kept in the order of WMM.COF: degree n = 1..WMM_N_MAX and, for each n, order
 * m = 0..n. Term (n, m) of the Legendre tables is row(n) + m, where row(n) = n (n + 1) / 2 is
 * built by adding n to the previous row, and row(0) = 0 is the degree-0 term; coefficient (n, m)
 * is the same index less one, as WMM.COF starts at n = 1.
 */
#include "wmm.h"

#include <math.h>

#include "phys_params.h"
#include "wmm_params.h"

static const double wmm_g[WMM_N_TERMS] = WMM_G;
static const double wmm_h[WMM_N_TERMS] = WMM_H;
static const double wmm_gdot[WMM_N_TERMS] = WMM_GDOT;
static const double wmm_hdot[WMM_N_TERMS] = WMM_HDOT;

/** Size of the Legendre tables: the degree-0 term and the WMM_N_TERMS others. */
enum { WMM_P_TERMS = WMM_N_TERMS + 1 };

/** Start of each degree's terms in the Legendre tables, row[n] = n (n + 1) / 2. */
static void rows(int row[WMM_N_MAX + 1])
{
    int n;
    row[0] = 0;
    for (n = 1; n <= WMM_N_MAX; n++) {
        row[n] = row[n - 1] + n;
    }
}

/** Schmidt semi-normalised associated Legendre functions P(n, m) of x = sin(geocentric latitude)
    and their derivatives with respect to the latitude (NOAA's MAG_PcupLow): Gauss-normalised
    functions by recursion, then scaled to the Schmidt normalisation. */
static void legendre(double x, const int row[WMM_N_MAX + 1], double p[WMM_P_TERMS],
                     double dp[WMM_P_TERMS])
{
    static double norm[WMM_P_TERMS];
    double z = sqrt((1.0 - x) * (1.0 + x));
    int n, m;

    p[0] = 1.0;
    dp[0] = 0.0;
    for (n = 1; n <= WMM_N_MAX; n++) {
        for (m = 0; m <= n; m++) {
            int i = row[n] + m;
            if (n == m) {
                int i1 = row[n - 1] + m - 1;
                p[i] = z * p[i1];
                dp[i] = z * dp[i1] + x * p[i1];
            } else if (n == 1) {
                int i1 = row[n - 1] + m;
                p[i] = x * p[i1];
                dp[i] = x * dp[i1] - z * p[i1];
            } else {
                int i2 = row[n - 1] + m;
                if (m + 1 >= n) {
                    p[i] = x * p[i2];
                    dp[i] = x * dp[i2] - z * p[i2];
                } else {
                    int i1 = row[n - 1 - 1] + m;
                    double nm1 = (double)(n - 1);
                    double two_n = WMM_LEGENDRE_K * (double)n;
                    double k = (nm1 * nm1 - (double)(m * m)) /
                               ((two_n - 1.0) * (two_n - 1.0 - WMM_LEGENDRE_K));
                    p[i] = x * p[i2] - k * p[i1];
                    dp[i] = x * dp[i2] - z * p[i2] - k * dp[i1];
                }
            }
        }
    }

    norm[0] = 1.0;
    for (n = 1; n <= WMM_N_MAX; n++) {
        norm[row[n]] = norm[row[n - 1]] * (WMM_LEGENDRE_K * (double)n - 1.0) / (double)n;
        for (m = 1; m <= n; m++) {
            double twice = (m == 1) ? WMM_LEGENDRE_K : 1.0;
            norm[row[n] + m] =
                norm[row[n] + m - 1] * sqrt((double)(n - m + 1) * twice / (double)(n + m));
        }
    }
    for (n = 1; n <= WMM_N_MAX; n++) {
        for (m = 0; m <= n; m++) {
            int i = row[n] + m;
            p[i] *= norm[i];
            dp[i] = -dp[i] * norm[i];
        }
    }
}

void wmm_field(double lat_deg, double lon_deg, double height_m, double year, wmm_field_t *out)
{
    static double p[WMM_P_TERMS], dp[WMM_P_TERMS];
    double cos_ml[WMM_N_MAX + 1], sin_ml[WMM_N_MAX + 1], rr[WMM_N_MAX + 1];
    int row[WMM_N_MAX + 1];
    double f = 1.0 / WMM_WGS84_INV_F;
    double e2 = f * (WMM_LEGENDRE_K - f);
    double phi = lat_deg * PHYS_D2R, lam = lon_deg * PHYS_D2R;
    double rc = WMM_WGS84_A_M / sqrt(1.0 - e2 * sin(phi) * sin(phi));
    double xp = (rc + height_m) * cos(phi);
    double zp = (rc * (1.0 - e2) + height_m) * sin(phi);
    double r = sqrt(xp * xp + zp * zp);
    double phic = asin(zp / r);
    double dt = year - WMM_EPOCH;
    double bx = 0.0, by = 0.0, bz = 0.0, cos_phic, psi;
    int n, m;

    rows(row);
    legendre(sin(phic), row, p, dp);
    rr[0] = (WMM_RE_M / r) * (WMM_RE_M / r);
    for (n = 1; n <= WMM_N_MAX; n++) {
        rr[n] = rr[n - 1] * (WMM_RE_M / r);
    }
    for (m = 0; m <= WMM_N_MAX; m++) {
        cos_ml[m] = cos((double)m * lam);
        sin_ml[m] = sin((double)m * lam);
    }

    for (n = 1; n <= WMM_N_MAX; n++) {
        for (m = 0; m <= n; m++) {
            int i = row[n] + m;
            double g = wmm_g[i - 1] + dt * wmm_gdot[i - 1];
            double h = wmm_h[i - 1] + dt * wmm_hdot[i - 1];
            double gc = g * cos_ml[m] + h * sin_ml[m];
            double gs = g * sin_ml[m] - h * cos_ml[m];
            bz -= rr[n] * gc * (double)(n + 1) * p[i];
            by += rr[n] * gs * (double)m * p[i];
            bx -= rr[n] * gc * dp[i];
        }
    }
    cos_phic = cos(phic);
    by /= fmax(cos_phic, WMM_COS_LAT_MIN);

    /* From the geocentric to the geodetic north and down. */
    psi = phic - phi;
    out->x = bx * cos(psi) - bz * sin(psi);
    out->y = by;
    out->z = bx * sin(psi) + bz * cos(psi);
    out->h = sqrt(out->x * out->x + out->y * out->y);
    out->f = sqrt(out->h * out->h + out->z * out->z);
    out->decl = atan2(out->y, out->x);
    out->incl = atan2(out->z, out->h);
}

double wmm_year_of(time_t t)
{
    double year = WMM_UNIX_EPOCH_YEAR + (double)t / WMM_S_PER_YEAR;
    return fmin(fmax(year, WMM_EPOCH), WMM_EPOCH + WMM_VALID_YEARS);
}

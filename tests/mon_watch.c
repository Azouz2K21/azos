/**
 * @file mon_watch.c
 * @brief After every test case: no lane monitor may have tripped unless the case said it expects a
 *        trip (docs/design/lane-monitor.md section 13). With AZOS_MON_STATS=<file> the margins of
 *        the case are appended to the file, one line per case. Also after every case: the engine
 *        torque stayed within its transient allowance (ecu_watch, HLR-ECU-022).
 *
 * Test equipment: not airborne software.
 */
#include <stdio.h>
#include <stdlib.h>

#include "ecu_host.h"
#include "mon_host.h"
#include "mon_watch.h"
#include "ut.h"

static int g_expect;
static int g_ecu_expect;
static double g_ecu_peak, g_ecu_band_s;

static void ecu_watch(const char *name);

void mon_watch_expect(void)
{
    g_expect = 1;
}

/** The hook run after each case (ut_set_after). */
static void after_case(const char *name)
{
    mon_host_stats_t s = mon_host_stats_take();
    const char *path = getenv("AZOS_MON_STATS");
    mon_host_trace_mark(name);
    if (path != NULL && path[0] != '\0') {
        FILE *f = fopen(path, "a");
        if (f != NULL) {
            fprintf(f, "%s\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%.3f\t%u\t%u\t%u\t%u\t%u\t%d\t%s\n", name, s.peak[0], s.peak[1], s.peak[2],
                    s.peak[3], s.rate[0], s.rate[1], s.rate[2], s.rate[3], s.count[0], s.count[1], s.count[2], s.count[3], s.trips, g_expect,
                    s.first);
            fclose(f);
        }
    }
    if (s.trips > 0u && !g_expect) {
        printf("    a lane monitor tripped in a case that expects none: %s\n", s.first);
        ut_fail("no lane monitor trip", __FILE__, __LINE__);
    }
    g_expect = 0;
    ecu_watch(name);
}

/**
 * The engine limits after each case (HLR-ECU-022; docs/design/engine-control-units.md section
 * 10.5): while an engine delivers power its torque may not stay above its active limit plus
 * ECU_TQ_TRANS_BAND for ECU_TQ_TRANS_S (the requirement), nor pass the limit by more than
 * ECU_TQ_TRANS_PEAK (a regression guard taken from what the aircraft does today, not a rating),
 * unless the case said it injects a failure and gave its own bounds (ecu_watch_expect). The active limit is the OEI limit from the
 * moment the other engine stops delivering power (sim/ecu_host.c exceedances()). With AZOS_ECU_EXCEED=<file> the exceedances of the case
 * are appended to the file: for torque, N1 and TOT the largest value above the limit, the longest
 * time above it and the longest time above the transient band; the lanes' exceedance faults
 * (bit 0 torque, 1 N1, 2 TOT); then the case.
 */
static void ecu_watch(const char *name)
{
    ecu_host_exceed_t x = ecu_host_exceed_take();
    const char *path = getenv("AZOS_ECU_EXCEED");
    if (path != NULL && path[0] != '\0') {
        FILE *f = fopen(path, "a");
        if (f != NULL) {
            fprintf(f, "tq %.2f %.3f %.3f n1 %.2f %.3f %.3f tot %.1f %.3f %.3f lanes %u | %s\n", x.over[ECUX_TQ],
                    x.longest_s[ECUX_TQ], x.alert_s[ECUX_TQ], x.over[ECUX_N1], x.longest_s[ECUX_N1], x.alert_s[ECUX_N1],
                    x.over[ECUX_TOT], x.longest_s[ECUX_TOT], x.alert_s[ECUX_TOT], x.lane_faults, name);
            fclose(f);
        }
    }
    if (g_ecu_expect ? ((x.over[ECUX_TQ] > g_ecu_peak) || (x.alert_s[ECUX_TQ] > g_ecu_band_s))
                     : ((x.over[ECUX_TQ] > (double)ECU_TQ_TRANS_PEAK) || (x.alert_s[ECUX_TQ] >= (double)ECU_TQ_TRANS_S))) {
        printf("    engine torque beyond the transient allowance: +%.2f %% over its limit, %.2f s above the band\n",
               x.over[ECUX_TQ], x.alert_s[ECUX_TQ]);
        ut_fail("engine torque within its transient allowance", __FILE__, __LINE__);
    }
    g_ecu_expect = 0;
}

void ecu_watch_expect(double peak_pct, double band_s)
{
    g_ecu_expect = 1;
    g_ecu_peak = peak_pct;
    g_ecu_band_s = band_s;
}

void mon_watch_install(void)
{
    ut_set_after(after_case);
}

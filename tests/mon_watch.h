/**
 * @file mon_watch.h
 * @brief No lane monitor trips in a test case unless the case expects it (mon_watch.c).
 */
#ifndef MON_WATCH_H
#define MON_WATCH_H

/** Run the check after every case of ut_run. */
void mon_watch_install(void);
/** The case now running expects a monitor to trip. */
void mon_watch_expect(void);
/** The case now running injects a failure that drives the engine torque beyond its transient
    allowance: instead of the allowance, the torque may pass its limit by at most peak_pct and stay
    above its limit plus ECU_TQ_TRANS_BAND for at most band_s (set a little above what the case
    does today, so that a regression still fails). */
void ecu_watch_expect(double peak_pct, double band_s);

#endif /* MON_WATCH_H */

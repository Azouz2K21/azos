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
/** The case now running expects an engine torque beyond its transient allowance (a failure of the
    torque limiting is injected). */
void ecu_watch_expect(void);

#endif /* MON_WATCH_H */

/**
 * @file mon_watch.c
 * @brief After every test case: no lane monitor may have tripped unless the case said it expects a
 *        trip (docs/design/lane-monitor.md section 13). With AZOS_MON_STATS=<file> the margins of
 *        the case are appended to the file, one line per case.
 *
 * Test equipment: not airborne software.
 */
#include <stdio.h>
#include <stdlib.h>

#include "mon_host.h"
#include "mon_watch.h"
#include "ut.h"

static int g_expect;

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
}

void mon_watch_install(void)
{
    ut_set_after(after_case);
}

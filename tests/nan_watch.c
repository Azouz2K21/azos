/**
 * @file nan_watch.c
 * @brief After every test case: no lane of the simulator may have recorded a value that is not a
 *        number, at an input of its control law or in a lane's command message, unless the case
 *        said it expects one (docs/design/control-law-design.md section 2.9, review R1-007). The
 *        lanes keep these records for maintenance (FLT_CLAW_INPUT_NAN, FLT_LANE_CMD_NAN); here
 *        they show that no flight of the test suites produces a NaN or an infinity in what the
 *        laws are given or send.
 *
 * Test equipment: not airborne software.
 */
#include <stdio.h>

#include "nan_watch.h"
#include "ut.h"
#include "world.h"

static int g_expect;

void nan_watch_expect(void)
{
    g_expect = 1;
}

/** The hook run after each case (ut_set_after). */
static void after_case(const char *name)
{
    world_nan_stats_t s = world_nan_take();
    (void)name;
    if (s.count > 0u && !g_expect) {
        printf("    a lane recorded a value that is not a number in a case that expects none: %s\n", s.first);
        ut_fail("no value that is not a number", __FILE__, __LINE__);
    }
    g_expect = 0;
}

void nan_watch_install(void)
{
    (void)world_nan_take();
    ut_set_after(after_case);
}

/**
 * @file ut.c
 * @brief Minimal unit-test framework implementation.
 */
#include "ut.h"

static int g_case_failed;
static int g_failures;
static int g_cases;

void ut_fail(const char *expr, const char *file, int line)
{
    if (g_case_failed == 0) {
        g_failures++;
    }
    g_case_failed = 1;
    printf("    FAIL %s:%d: %s\n", file, line, expr);
}

void ut_note_int(const char *what, long long a, long long b)
{
    printf("    %s: got %lld, expected %lld\n", what, a, b);
}

void ut_note_dbl(const char *what, double a, double b)
{
    printf("    %s: got %.6g, expected %.6g\n", what, a, b);
}

int ut_run(const char *suite, const ut_case_t *cases, unsigned n)
{
    unsigned i;
    int failed = 0;
    printf("%s\n", suite);
    for (i = 0; i < n; i++) {
        g_case_failed = 0;
        g_cases++;
        cases[i].fn();
        printf("  %s %s\n", g_case_failed ? "FAIL" : "ok  ", cases[i].name);
        failed += g_case_failed;
    }
    return failed;
}

int ut_total_failures(void)
{
    printf("\n%d cases, %d failed\n", g_cases, g_failures);
    return g_failures;
}

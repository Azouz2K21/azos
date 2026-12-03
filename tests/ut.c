/**
 * @file ut.c
 * @brief Minimal unit-test framework implementation.
 */
#include "ut.h"

#include <stdlib.h>
#include <string.h>

#define UT_MAX_NAMES 64 /* --case options in one command */

#define UT_MAX_AFTER 4 /* checks run after every case */

static int g_case_failed;
static void (*g_after[UT_MAX_AFTER])(const char *name);
static int g_n_after;

void ut_set_after(void (*fn)(const char *name))
{
    if ((fn != NULL) && (g_n_after < UT_MAX_AFTER)) {
        g_after[g_n_after] = fn;
        g_n_after++;
    }
}

static int g_failures;
static int g_cases;

/* Case selection (ut_args). */
static int g_list;               /* --list */
static unsigned g_shard_i;       /* --shard I/N: I in 1..N; N = 0: no sharding */
static unsigned g_shard_n;
static const char *g_names[UT_MAX_NAMES];
static int g_name_hits[UT_MAX_NAMES];
static int g_n_names;
static unsigned g_index;         /* list index of the next case, counted over all suites */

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

static void ut_usage(const char *prog)
{
    printf("usage: %s [--list] [--shard I/N] [--case NAME]...\n"
           "  --list        print the case names, one per line, and run nothing\n"
           "  --shard I/N   run every N-th case starting with the I-th (1 <= I <= N)\n"
           "  --case NAME   run the case with this exact name (repeatable)\n", prog);
}

int ut_args(int argc, char **argv)
{
    int i;
    for (i = 1; i < argc; i++) {
        const char *a = argv[i];
        if (strcmp(a, "--list") == 0) {
            g_list = 1;
        } else if ((strcmp(a, "--shard") == 0) && (i + 1 < argc)) {
            char *end = NULL;
            unsigned long si = strtoul(argv[++i], &end, 10);
            unsigned long sn = (*end == '/') ? strtoul(end + 1, &end, 10) : 0ul;
            if ((*end != '\0') || (si < 1ul) || (sn < 1ul) || (si > sn)) {
                printf("bad --shard %s: expected I/N with 1 <= I <= N\n", argv[i]);
                return 1;
            }
            g_shard_i = (unsigned)si;
            g_shard_n = (unsigned)sn;
        } else if ((strcmp(a, "--case") == 0) && (i + 1 < argc)) {
            if (g_n_names >= UT_MAX_NAMES) {
                printf("too many --case options (at most %d)\n", UT_MAX_NAMES);
                return 1;
            }
            g_names[g_n_names++] = argv[++i];
        } else {
            ut_usage(argv[0]);
            return 1;
        }
    }
    return 0;
}

int ut_listing(void)
{
    return g_list;
}

/** True when the options select the case with list index k and this name. */
static int ut_selected(unsigned k, const char *name)
{
    int j, hit = 0;
    if ((g_shard_n > 0u) && ((k % g_shard_n) != (g_shard_i - 1u))) {
        return 0;
    }
    if (g_n_names == 0) {
        return 1;
    }
    for (j = 0; j < g_n_names; j++) {
        if (strcmp(g_names[j], name) == 0) {
            g_name_hits[j]++;
            hit = 1;
        }
    }
    return hit;
}

int ut_run(const char *suite, const ut_case_t *cases, unsigned n)
{
    unsigned i;
    int failed = 0;
    int header = 0;
    for (i = 0; i < n; i++) {
        unsigned k = g_index++;
        if (!ut_selected(k, cases[i].name)) {
            continue;
        }
        if (g_list) {
            printf("%s\n", cases[i].name);
            continue;
        }
        if (!header) {
            printf("%s\n", suite);
            header = 1;
        }
        g_case_failed = 0;
        g_cases++;
        cases[i].fn();
        {
            int k;
            for (k = 0; k < g_n_after; k++) {
                g_after[k](cases[i].name);
            }
        }
        printf("  %s %s\n", g_case_failed ? "FAIL" : "ok  ", cases[i].name);
        fflush(stdout);
        failed += g_case_failed;
    }
    return failed;
}

int ut_total_failures(void)
{
    int j;
    if (g_list) {
        return 0;
    }
    for (j = 0; j < g_n_names; j++) {
        if (g_name_hits[j] == 0) {
            printf("no case named \"%s\"\n", g_names[j]);
            g_failures++;
        }
    }
    printf("\n%d cases, %d failed\n", g_cases, g_failures);
    return g_failures;
}

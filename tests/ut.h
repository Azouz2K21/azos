/**
 * @file ut.h
 * @brief Minimal unit-test framework used by the AZOS verification suites.
 *
 * Each test case names the requirements it verifies in a comment of the form
 * `@verifies HLR-... LLR-...`; tools/trace.py reads these tags.
 */
#ifndef UT_H
#define UT_H

#include <math.h>
#include <stdio.h>

/** One test case. */
typedef struct {
    const char *name;   /**< Case name. */
    void (*fn)(void);   /**< Case body. */
} ut_case_t;

void ut_fail(const char *expr, const char *file, int line);
void ut_note_int(const char *what, long long a, long long b);
void ut_note_dbl(const char *what, double a, double b);
int ut_run(const char *suite, const ut_case_t *cases, unsigned n);
int ut_total_failures(void);
/** Add a function run after every case (up to 4, in the order added); it may call ut_fail for the
    case just run. */
void ut_set_after(void (*fn)(const char *name));

/**
 * Case selection from the command line, for running a suite in pieces (tools/run_scenarios.py):
 *   --list           print the case names, one per line, and run nothing
 *   --shard I/N      run every N-th case starting with the I-th (1 <= I <= N), in list order
 *   --case NAME      run the case with this exact name (may be repeated)
 * Without options every case runs. Returns 0, or non-zero after printing the usage when the
 * arguments are wrong. A --case name that matches no case counts as a failed case.
 */
int ut_args(int argc, char **argv);

/** True with --list: a suite prints nothing of its own, so the output is only case names. */
int ut_listing(void);

/** Check a condition. */
#define UT_ASSERT(c) do { if (!(c)) { ut_fail(#c, __FILE__, __LINE__); } } while (0)

/** Check two integers are equal. */
#define UT_EQ(a, b) do { long long ut_a = (long long)(a); long long ut_b = (long long)(b); \
    if (ut_a != ut_b) { ut_note_int(#a " == " #b, ut_a, ut_b); ut_fail(#a " == " #b, __FILE__, __LINE__); } } while (0)

/** Check two reals agree within a tolerance. */
#define UT_NEAR(a, b, tol) do { double ut_a = (double)(a); double ut_b = (double)(b); \
    if (!(fabs(ut_a - ut_b) <= (double)(tol))) { ut_note_dbl(#a " ~ " #b, ut_a, ut_b); \
    ut_fail(#a " ~ " #b, __FILE__, __LINE__); } } while (0)

/** Number of elements of an array. */
#define UT_COUNT(arr) ((unsigned)(sizeof(arr) / sizeof((arr)[0])))

#endif /* UT_H */

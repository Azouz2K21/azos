/**
 * @file test_params.c
 * @brief Unit tests of the parameter database and the fault catalogue database: every
 *        generated header is compiled here (params_table.h, faults_table.h) and every
 *        value the compiler sees is compared with the value the generators read from the
 *        database files in params/ and faults/ (docs/design/parameters.md,
 *        docs/design/fault-catalogue.md).
 */
#include <stdio.h>
#include <string.h>

#include "azos/azos.h"
#include "busmon.h"
#include "faults_table.h"
#include "fcs_internal.h"
#include "params_table.h"
#include "ut.h"

/** A catalogue row as an X-macro of a generated fault header gives it. */
typedef struct {
    const char *name;
    unsigned long code;
    int sev;
    const char *text;
} xrow_t;

/** Expand one X() entry of a fault catalogue into an xrow_t. */
#define XROW(name, code, sev, text) { #name, (unsigned long)(code), (int)(sev), (text) },

static const xrow_t k_kernel_x[] = { AZOS_KERNEL_FAULTS(XROW) };
static const xrow_t k_bus_x[] = { BP_FAULTS(XROW) };
static const xrow_t k_fcs_x[] = { FCS_FAULTS(XROW) };

/** A catalogue row as the maintenance X-macro of a generated fault header gives it. */
typedef struct {
    const char *name;
    unsigned long code;
    const char *maint;
} mrow_t;

/** Expand one X() entry of a maintenance X-macro into an mrow_t. */
#define MROW(name, code, maint) { #name, (unsigned long)(code), (maint) },

static const mrow_t k_bus_m[] = { BP_FAULTS_MAINT(MROW) };
static const mrow_t k_fcs_m[] = { FCS_FAULTS_MAINT(MROW) };

/** Compiled value of a parameter equal to the database value (exact, after the type's rounding). */
static int value_ok(const prm_row_t *r)
{
    return r->c_value == r->db_value;
}

/**
 * @verifies HLR-AZOS-060 LLR-PRM-KERNEL-001 LLR-PRM-KERNEL-FAULTS-001 LLR-PRM-HAL-BUS-001
 *   LLR-PRM-FCS-ACT-001 LLR-PRM-FCS-CUE-001 LLR-PRM-FCS-DRIVETRAIN-001 LLR-PRM-FCS-ENVELOPE-001
 *   LLR-PRM-FCS-FILTER-001 LLR-PRM-FCS-FMS-001 LLR-PRM-FCS-GUID-001 LLR-PRM-FCS-NAV-001
 *   LLR-PRM-FCS-CORE-001 LLR-PRM-FCS-ENGINE-001 LLR-PRM-FCS-BIT-001
 *   LLR-PRM-FCS-CLAW-001 LLR-PRM-FCS-HLT-001 LLR-PRM-FCS-LANE-001 LLR-PRM-FCS-MAINT-001
 *   LLR-PRM-FCS-MOD-001 LLR-PRM-FCS-UTL-001 LLR-PRM-FCS-VOT-001
 */
static void t_param_values(void)
{
    unsigned i;
    unsigned bad = 0u;
    UT_EQ(UT_COUNT(k_param_rows), PRM_ROWS);
    for (i = 0u; i < UT_COUNT(k_param_rows); i++) {
        const prm_row_t *r = &k_param_rows[i];
        if (!value_ok(r)) {
            printf("    %s: compiled %.17g, database %.17g\n", r->name, r->c_value, r->db_value);
            bad++;
        }
    }
    UT_EQ(bad, 0);
}

/* @verifies HLR-AZOS-060 */
static void t_param_ranges(void)
{
    unsigned i;
    unsigned bad = 0u;
    for (i = 0u; i < UT_COUNT(k_param_rows); i++) {
        const prm_row_t *r = &k_param_rows[i];
        if (!(r->c_value >= r->min) || !(r->c_value <= r->max)) {
            printf("    %s: %.17g outside %.17g .. %.17g\n", r->name, r->c_value, r->min, r->max);
            bad++;
        }
    }
    UT_EQ(bad, 0);
}

/** Codes of the database equal to the compiled codes, for every catalogue. */
static unsigned codes_bad(void)
{
    unsigned i;
    unsigned bad = 0u;
    for (i = 0u; i < UT_COUNT(k_fault_rows); i++) {
        const flt_row_t *r = &k_fault_rows[i];
        if (r->c_code != r->db_code) {
            printf("    %s %s: compiled %lu, database %lu\n", r->catalogue, r->name, r->c_code,
                   r->db_code);
            bad++;
        }
    }
    return bad;
}

/** Rows of one catalogue against the X-macro of its generated header, in order. */
static unsigned xmacro_bad(const char *catalogue, const xrow_t *x, unsigned n)
{
    unsigned i;
    unsigned k = 0u;
    unsigned bad = 0u;
    for (i = 0u; i < UT_COUNT(k_fault_rows); i++) {
        const flt_row_t *r = &k_fault_rows[i];
        if (strcmp(r->catalogue, catalogue) != 0) {
            continue;
        }
        if ((k >= n) || (strcmp(x[k].name, r->name) != 0) || (x[k].code != r->db_code)
            || (x[k].sev != r->db_sev) || (strcmp(x[k].text, r->db_text) != 0)) {
            printf("    %s %s: X-macro entry %u differs from the database\n", catalogue, r->name, k);
            bad++;
        }
        k++;
    }
    if (k != n) {
        printf("    %s: %u X-macro entries, %u in the database\n", catalogue, n, k);
        bad++;
    }
    return bad;
}

/** Rows of one catalogue against its maintenance X-macro (name, code, message), in order. */
static unsigned maint_bad(const char *catalogue, const mrow_t *m, unsigned n)
{
    unsigned i;
    unsigned k = 0u;
    unsigned bad = 0u;
    for (i = 0u; i < UT_COUNT(k_fault_rows); i++) {
        const flt_row_t *r = &k_fault_rows[i];
        if (strcmp(r->catalogue, catalogue) != 0) {
            continue;
        }
        if ((k >= n) || (strcmp(m[k].name, r->name) != 0) || (m[k].code != r->db_code)
            || (strcmp(m[k].maint, r->db_maint) != 0) || (r->db_maint[0] == '\0')) {
            printf("    %s %s: maintenance X-macro entry %u differs from the database\n", catalogue, r->name, k);
            bad++;
        }
        k++;
    }
    if (k != n) {
        printf("    %s: %u maintenance X-macro entries, %u in the database\n", catalogue, n, k);
        bad++;
    }
    return bad;
}

/** The bus monitor names every HAL bus code by its catalogue maintenance message. */
static unsigned busmon_names_bad(void)
{
    unsigned i;
    unsigned bad = 0u;
    for (i = 0u; i < UT_COUNT(k_bus_m); i++) {
        if (strcmp(busmon_fault_name((uint16_t)k_bus_m[i].code), k_bus_m[i].maint) != 0) {
            printf("    busmon %s: named \"%s\", catalogue \"%s\"\n", k_bus_m[i].name,
                   busmon_fault_name((uint16_t)k_bus_m[i].code), k_bus_m[i].maint);
            bad++;
        }
    }
    return bad;
}

/** The maintenance port names every FCS code by its catalogue maintenance message. */
static unsigned fcs_names_bad(void)
{
    unsigned i;
    unsigned bad = 0u;
    for (i = 0u; i < UT_COUNT(k_fcs_m); i++) {
        if (strcmp(fcs_fault_name((azos_u16)k_fcs_m[i].code), k_fcs_m[i].maint) != 0) {
            printf("    fcs_fault_name %s: \"%s\", catalogue \"%s\"\n", k_fcs_m[i].name,
                   fcs_fault_name((azos_u16)k_fcs_m[i].code), k_fcs_m[i].maint);
            bad++;
        }
    }
    return bad;
}

/** The kernel's own lookup (azos_fault_def) gives each kernel fault the database severity. */
static unsigned kernel_lookup_bad(void)
{
    unsigned i;
    unsigned bad = 0u;
    for (i = 0u; i < UT_COUNT(k_fault_rows); i++) {
        const flt_row_t *r = &k_fault_rows[i];
        const azos_fault_def_t *d;
        if (strcmp(r->catalogue, "kernel") != 0) {
            continue;
        }
        d = azos_fault_def(NULL, (azos_u16)r->db_code);
        if ((d == NULL) || ((int)d->severity != r->db_sev) || (strcmp(d->name, r->name) != 0)) {
            printf("    kernel %s: not found as in the database by azos_fault_def\n", r->name);
            bad++;
        }
    }
    return bad;
}

/**
 * @verifies HLR-AZOS-061 LLR-AZOS-CAT-001 LLR-HAL-CAT-001 LLR-FCS-CAT-001
 */
static void t_fault_catalogues(void)
{
    UT_EQ(UT_COUNT(k_fault_rows), FAULT_ROWS);
    UT_EQ(codes_bad(), 0);
    UT_EQ(xmacro_bad("kernel", k_kernel_x, UT_COUNT(k_kernel_x)), 0);
    UT_EQ(xmacro_bad("hal_bus", k_bus_x, UT_COUNT(k_bus_x)), 0);
    UT_EQ(xmacro_bad("fcs", k_fcs_x, UT_COUNT(k_fcs_x)), 0);
    UT_EQ(kernel_lookup_bad(), 0);
}

/**
 * The maintenance messages of the FCS and HAL catalogues as generated, and the bus monitor's
 * names taken from them (a HAL code added to the catalogue is named without a hand-written list).
 *
 * @verifies HLR-AZOS-061 LLR-HAL-CAT-001 LLR-FCS-CAT-001 LLR-FCS-MNT-005 HLR-FCS-062
 */
static void t_fault_maint_names(void)
{
    UT_EQ(maint_bad("hal_bus", k_bus_m, UT_COUNT(k_bus_m)), 0);
    UT_EQ(maint_bad("fcs", k_fcs_m, UT_COUNT(k_fcs_m)), 0);
    UT_EQ(busmon_names_bad(), 0);
    UT_EQ(fcs_names_bad(), 0);
    UT_ASSERT(strcmp(fcs_fault_name(FLT_ENG_OIL_PRESS), "ENG OIL PRESS") == 0);
    UT_ASSERT(strcmp(fcs_fault_name(FLT_FUEL_SENS_RANGE), "FUEL QTY RANGE") == 0);
    UT_ASSERT(strcmp(fcs_fault_name(0u), "FAULT") == 0);
    UT_ASSERT(strcmp(busmon_fault_name(BP_FLT_BIT_RAM), "RAM test") == 0);
    UT_ASSERT(strcmp(busmon_fault_name(0u), "?") == 0);
}

void suite_params(void);
void suite_params(void)
{
    static const ut_case_t cases[] = {
        { "parameter database: compiled values equal the database", t_param_values },
        { "parameter database: values inside their ranges", t_param_ranges },
        { "fault catalogue database: codes, severities and texts as generated", t_fault_catalogues },
        { "fault catalogue database: maintenance names as generated, bus monitor names", t_fault_maint_names },
    };
    (void)ut_run("Parameter and fault catalogue databases", cases, UT_COUNT(cases));
}

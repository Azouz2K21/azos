/**
 * @file test_gtiles.c
 * @brief Unit tests of the shared Google 3D Tiles budget (sim/gtiles.c): the usage file format
 *        shared with the Unreal IG, pruning, the IG's first format, the caps from
 *        local_config.json (the key in it is never copied) and the HTTP endpoint's answers.
 *        The simulator is test equipment: no requirement IDs.
 */
#include <stdio.h>
#include <string.h>
#include <time.h>
#ifdef _WIN32
#include <direct.h>
#else
#include <unistd.h>
#endif

#include "gtiles.h"
#include "ut.h"

#define TMP_DIR "ut_gtiles_tmp"
#define TMP_USAGE TMP_DIR "/sub/google_tiles_usage.json"
#define TMP_CONFIG TMP_DIR "/local_config.json"
#define FAKE_KEY "AIzaFAKE-unit-test-not-a-key-000000000"

/* 2026-12-01 12:00:00 UTC */
#define T_DEC1 ((time_t)1796126400)

static void write_text(const char *path, const char *text)
{
    FILE *f = fopen(path, "wb");
    UT_ASSERT(f != NULL);
    if (f == NULL) return;
    fputs(text, f);
    fclose(f);
}

static void read_text(const char *path, char *buf, size_t n)
{
    FILE *f = fopen(path, "rb");
    size_t got = 0u;
    buf[0] = '\0';
    UT_ASSERT(f != NULL);
    if (f == NULL) return;
    got = fread(buf, 1u, n - 1u, f);
    buf[got] = '\0';
    fclose(f);
}

static void cleanup(void)
{
    remove(TMP_USAGE);
    remove(TMP_CONFIG);
#ifdef _WIN32
    (void)_rmdir(TMP_DIR "/sub");
    (void)_rmdir(TMP_DIR);
#else
    (void)rmdir(TMP_DIR "/sub");
    (void)rmdir(TMP_DIR);
#endif
}

/** UTC day and month keys. */
static void t_utc_keys(void)
{
    char day[GTILES_KEY_MAX], month[GTILES_KEY_MAX];
    gtiles_utc_keys(T_DEC1, day, month);
    UT_ASSERT(strcmp(day, "2026-12-01") == 0);
    UT_ASSERT(strcmp(month, "2026-12") == 0);
    gtiles_utc_keys(T_DEC1 - 13 * 3600, day, month); /* 2026-11-30 23:00 UTC */
    UT_ASSERT(strcmp(day, "2026-11-30") == 0);
    UT_ASSERT(strcmp(month, "2026-11") == 0);
}

/** Parse, add, format and parse again: the shared format, newest first. */
static void t_format_round_trip(void)
{
    gtiles_usage_t u, v;
    char text[GTILES_FILE_MAX];
    UT_ASSERT(gtiles_parse("{\"version\":1,\"days\":{\"2026-11-30\":40,\"2026-12-01\":5},"
                           "\"months\":{\"2026-11\":700,\"2026-12\":5},\"other\":[1,{\"a\":null}]}",
                           &u));
    UT_EQ(u.n_days, 2);
    UT_ASSERT(strcmp(u.days[0].key, "2026-12-01") == 0);
    UT_NEAR(gtiles_count(&u, "2026-11-30"), 40.0, 0.0);
    UT_NEAR(gtiles_count(&u, "2026-11"), 700.0, 0.0);
    UT_NEAR(gtiles_count(&u, "2026-10"), 0.0, 0.0);
    gtiles_add(&u, "2026-12-01", "2026-12", 7.0);
    UT_NEAR(gtiles_count(&u, "2026-12-01"), 12.0, 0.0);
    UT_NEAR(gtiles_count(&u, "2026-12"), 12.0, 0.0);
    UT_ASSERT(gtiles_format(&u, text, sizeof(text)) > 0u);
    UT_ASSERT(strcmp(text, "{\"version\":1,\"days\":{\"2026-11-30\":40,\"2026-12-01\":12},"
                           "\"months\":{\"2026-11\":700,\"2026-12\":12}}\n") == 0);
    UT_ASSERT(gtiles_parse(text, &v));
    UT_EQ(v.n_months, 2);
    UT_NEAR(gtiles_count(&v, "2026-11"), 700.0, 0.0);
    /* not a usage file */
    UT_ASSERT(!gtiles_parse("{\"days\":", &v));
    UT_ASSERT(!gtiles_parse("[1,2]", &v));
    UT_ASSERT(!gtiles_parse("{\"days\":{\"2026-12-01\":\"x\"}}", &v));
    UT_EQ(v.n_days, 0);
    /* bad keys and negative counts are ignored, not fatal */
    UT_ASSERT(gtiles_parse("{\"days\":{\"yesterday\":3,\"2026-12-01\":-4},\"months\":{\"2026-1\":2}}", &v));
    UT_NEAR(gtiles_count(&v, "2026-12-01"), 0.0, 0.0);
    UT_EQ(v.n_months, 0);
    /* too small a buffer */
    UT_EQ((int)gtiles_format(&u, text, 16u), 0);
}

/** Only the newest 62 days and 24 months are kept. */
static void t_pruning(void)
{
    gtiles_usage_t u;
    char day[GTILES_KEY_MAX], month[GTILES_KEY_MAX];
    int i;
    memset(&u, 0, sizeof(u));
    for (i = 0; i < 1000; i++) {
        gtiles_utc_keys(T_DEC1 - (time_t)i * 86400, day, month);
        gtiles_add(&u, day, month, 1.0);
    }
    UT_EQ(u.n_days, GTILES_KEEP_DAYS);
    UT_EQ(u.n_months, GTILES_KEEP_MONTHS);
    UT_ASSERT(strcmp(u.days[0].key, "2026-12-01") == 0);
    UT_ASSERT(strcmp(u.days[GTILES_KEEP_DAYS - 1].key, "2026-10-01") == 0);
    UT_ASSERT(strcmp(u.months[0].key, "2026-12") == 0);
    UT_ASSERT(strcmp(u.months[GTILES_KEEP_MONTHS - 1].key, "2025-01") == 0);
    UT_NEAR(gtiles_count(&u, "2026-11"), 30.0, 0.0);
    /* an old day added later does not push out a newer one */
    gtiles_add(&u, "2020-01-01", "2020-01", 5.0);
    UT_EQ(u.n_days, GTILES_KEEP_DAYS);
    UT_NEAR(gtiles_count(&u, "2020-01-01"), 0.0, 0.0);
    UT_ASSERT(strcmp(u.days[GTILES_KEEP_DAYS - 1].key, "2026-10-01") == 0);
}

/** The IG's first format is read as that day and (at least) that month. */
static void t_ig_first_format(void)
{
    gtiles_usage_t u;
    UT_ASSERT(gtiles_parse("{\"utcDate\":\"2026-12-01\",\"requests\":321}", &u));
    UT_NEAR(gtiles_count(&u, "2026-12-01"), 321.0, 0.0);
    UT_NEAR(gtiles_count(&u, "2026-12"), 321.0, 0.0);
    UT_ASSERT(gtiles_parse("{}", &u));
    UT_EQ(u.n_days, 0);
}

/** Caps: defaults, values, 0, invalid values; the key is never copied anywhere. */
static void t_caps(void)
{
    gtiles_caps_t c;
    gtiles_caps_parse(NULL, &c);
    UT_EQ(c.monthly, GTILES_MONTHLY_CAP_DEFAULT);
    UT_EQ(c.daily, GTILES_NO_CAP);
    gtiles_caps_parse("{\"googleMapTilesKey\":\"" FAKE_KEY "\"}", &c);
    UT_EQ(c.monthly, 900);
    UT_EQ(c.daily, GTILES_NO_CAP);
    UT_EQ((int)strlen(c.note), 0);
    gtiles_caps_parse("{\"googleMapTilesKey\":\"" FAKE_KEY "\",\"googleTilesMonthlyCap\":500,"
                      "\"googleTilesDailyCap\":50}",
                      &c);
    UT_EQ(c.monthly, 500);
    UT_EQ(c.daily, 50);
    gtiles_caps_parse("{\"googleTilesMonthlyCap\":0,\"googleTilesDailyCap\":0}", &c);
    UT_EQ(c.monthly, 0);
    UT_EQ(c.daily, 0);
    gtiles_caps_parse("{\"googleTilesMonthlyCap\":-3,\"googleTilesDailyCap\":\"10\"}", &c);
    UT_EQ(c.monthly, GTILES_MONTHLY_CAP_DEFAULT);
    UT_EQ(c.daily, GTILES_NO_CAP);
    UT_ASSERT(strstr(c.note, "googleTilesDailyCap") != NULL);
    gtiles_caps_parse("{\"googleMapTilesKey\":\"" FAKE_KEY "\",", &c);
    UT_EQ(c.monthly, GTILES_MONTHLY_CAP_DEFAULT);
    UT_ASSERT(strstr(c.note, "not valid JSON") != NULL);
    UT_ASSERT(strstr(c.note, "AIza") == NULL);
}

/** The endpoint: GET, POST adds to the day and the month, errors; the file on disk. */
static void t_endpoint(void)
{
    char out[GTILES_REPLY_MAX];
    char text[GTILES_FILE_MAX];
    cleanup();
    gtiles_set_path(TMP_USAGE);
    UT_ASSERT(strcmp(gtiles_path(), TMP_USAGE) == 0);
    /* no file, no settings: zero counts, default caps; GET writes nothing */
    UT_EQ(gtiles_http("GET", "", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_OK);
    UT_ASSERT(strstr(out, "\"utcDay\":\"2026-12-01\",\"utcMonth\":\"2026-12\",\"day\":0,\"month\":0,"
                          "\"dailyCap\":null,\"monthlyCap\":900") != NULL);
    {
        FILE *f = fopen(TMP_USAGE, "rb");
        UT_ASSERT(f == NULL);
        if (f != NULL) fclose(f);
    }
    /* POST creates the folder and the file */
    UT_EQ(gtiles_http("POST", "{\"delta\":12}", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_OK);
    UT_ASSERT(strstr(out, "\"day\":12,\"month\":12") != NULL);
    UT_EQ(gtiles_http("POST", " { \"delta\" : 3 } ", TMP_CONFIG, T_DEC1 + 60, out, sizeof(out)), GTILES_HTTP_OK);
    UT_ASSERT(strstr(out, "\"day\":15,\"month\":15") != NULL);
    read_text(TMP_USAGE, text, sizeof(text));
    UT_ASSERT(strcmp(text, "{\"version\":1,\"days\":{\"2026-12-01\":15},\"months\":{\"2026-12\":15}}\n") == 0);
    /* another program (the IG) added to the same file */
    write_text(TMP_USAGE, "{\"version\":1,\"days\":{\"2026-12-01\":100},\"months\":{\"2026-11\":9,\"2026-12\":400}}");
    write_text(TMP_CONFIG, "{\"googleMapTilesKey\":\"" FAKE_KEY "\",\"googleTilesMonthlyCap\":450,"
                           "\"googleTilesDailyCap\":120}");
    UT_EQ(gtiles_http("POST", "{\"delta\":1}", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_OK);
    UT_ASSERT(strstr(out, "\"day\":101,\"month\":401,\"dailyCap\":120,\"monthlyCap\":450") != NULL);
    UT_ASSERT(strstr(out, "AIza") == NULL);
    /* a new UTC day and month start from zero; the old ones stay */
    UT_EQ(gtiles_http("POST", "{\"delta\":2}", TMP_CONFIG, T_DEC1 + 31 * 86400, out, sizeof(out)), GTILES_HTTP_OK);
    UT_ASSERT(strstr(out, "\"utcDay\":\"2027-01-01\",\"utcMonth\":\"2027-01\",\"day\":2,\"month\":2") != NULL);
    read_text(TMP_USAGE, text, sizeof(text));
    UT_ASSERT(strstr(text, "\"2026-12\":401") != NULL);
    /* zero delta: a read */
    UT_EQ(gtiles_http("POST", "{\"delta\":0}", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_OK);
    UT_ASSERT(strstr(out, "\"day\":101") != NULL);
    /* bad requests change nothing */
    UT_EQ(gtiles_http("POST", "{\"delta\":-5}", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_BAD_REQUEST);
    UT_EQ(gtiles_http("POST", "{\"delta\":1.5}", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_BAD_REQUEST);
    UT_EQ(gtiles_http("POST", "delta=1", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_BAD_REQUEST);
    UT_EQ(gtiles_http("POST", NULL, TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_BAD_REQUEST);
    UT_EQ(gtiles_http("PUT", "{\"delta\":1}", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_NOT_ALLOWED);
    UT_EQ(gtiles_http("GET", "", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_OK);
    UT_ASSERT(strstr(out, "\"day\":101,\"month\":401") != NULL);
    /* a damaged usage file is not overwritten */
    write_text(TMP_USAGE, "{\"days\":{\"2026-12-01\":");
    UT_EQ(gtiles_http("POST", "{\"delta\":1}", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_UNAVAILABLE);
    UT_ASSERT(strstr(out, "\"stored\":false") != NULL);
    read_text(TMP_USAGE, text, sizeof(text));
    UT_ASSERT(strcmp(text, "{\"days\":{\"2026-12-01\":") == 0);
    /* no folder known */
    gtiles_set_path("");
    UT_EQ(gtiles_http("POST", "{\"delta\":1}", TMP_CONFIG, T_DEC1, out, sizeof(out)), GTILES_HTTP_UNAVAILABLE);
    gtiles_set_path(NULL);
    UT_ASSERT(strstr(gtiles_path(), GTILES_FILE_NAME) != NULL);
    cleanup();
}

void suite_gtiles(void);
void suite_gtiles(void)
{
    static const ut_case_t cases[] = {
        { "UTC day and month", t_utc_keys },
        { "usage file format round trip", t_format_round_trip },
        { "62 days and 24 months kept", t_pruning },
        { "the IG's first format", t_ig_first_format },
        { "caps from local_config.json", t_caps },
        { "endpoint: GET, POST, errors, shared file", t_endpoint },
    };
    (void)ut_run("Google 3D Tiles budget", cases, UT_COUNT(cases));
}

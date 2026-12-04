/**
 * @file test_bus_faults.c
 * @brief Closed-loop bus tests: the three lanes fly the helicopter with every sensor, actuator,
 *        engine and cross-lane message carried as wire frames by the simulator bus models
 *        (sim/devices). The nominal case checks the decoded values, the absence of false alarms
 *        and the bus loads; each fault case injects one bus fault the way the ground station
 *        does (`bus <bus> <lane> <fault> [value]`) and checks that the lane's HAL reports the
 *        fault's own code, that the CBIT test covering it fails, that the flight software sees
 *        the data invalid where it should, that the other lanes are unaffected and that the
 *        aircraft stays under control.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "busmon.h"
#include "commands.h"
#include "fcs_ccdl.h"
#include "fcs_internal.h"
#include "hdlc.h"
#include "ut.h"
#include "world.h"

static world_t W;

#define LANE_B 1
#define SELF 0x2u      /* detected by lane B */
#define PARTNERS 0x5u  /* detected by lanes A and C (B's transmitter is faulty) */
#define NO_CBIT 0xFFu
#define NO_GROUP 0xFFu

/** Check inside a loop of sub-cases: count the failure and remember it for the diagnostics. */
#define CHECK(c) do { if (!(c)) { bad = true; ut_fail(#c, __FILE__, __LINE__); } } while (0)

static void run(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
    }
}

static uint16_t count(int lane, uint16_t code)
{
    return hal_sitl_fault_count(&W.lane[lane].io.drv, code);
}

static const hal_sitl_cbit_t *cbit(int lane, uint8_t id)
{
    return &W.lane[lane].io.drv.cbit[id];
}

static int relays(void)
{
    int i, n = 0;
    for (i = 0; i < (int)HAL_LANES; i++) {
        n += W.lane[i].relay ? 1 : 0;
    }
    return n;
}

/** Fly for s seconds; give the largest bank or pitch angle, deg. */
static double fly(double s)
{
    double worst = 0.0;
    int k, n = (int)(s * 10.0 + 0.5);
    for (k = 0; k < n; k++) {
        double a;
        run(0.1);
        a = fmax(fabs(W.heli.phi), fabs(W.heli.theta)) * 180.0 / 3.14159265358979323846;
        if (a > worst) worst = a;
    }
    return worst;
}

/** Run s seconds step by step; give the number of engage-relay changes of all lanes. */
static unsigned relay_changes(double s)
{
    uint64_t n = (uint64_t)(s * WORLD_STEPS_PER_S + 0.5);
    bool last[HAL_LANES];
    unsigned i, changes = 0u;
    for (i = 0; i < HAL_LANES; i++) last[i] = W.lane[i].relay;
    while (n-- > 0u) {
        world_step(&W);
        sim_tick(&W);
        for (i = 0; i < HAL_LANES; i++) {
            changes += (W.lane[i].relay != last[i]) ? 1u : 0u;
            last[i] = W.lane[i].relay;
        }
    }
    return changes;
}

static void boot_hover(void)
{
    world_init(&W, "");
    world_reset(&W, HELI_RESET_HOVER);
    run(3.0);
}

/** Print the HAL fault counters of a lane (diagnostics of a failed case). */
static void dump(int lane)
{
    unsigned g;
    const hal_sitl_drv_t *d = &W.lane[lane].io.drv;
    printf("      lane %c:", 'A' + lane);
    for (g = 0; g < BP_FLT_SLOTS; g++) {
        if (d->flt_count[g] != 0u) {
            uint16_t code = (uint16_t)(((g / BP_FLT_GROUP_SLOTS) << 8) | (g % BP_FLT_GROUP_SLOTS));
            printf(" %s=%u", busmon_fault_name(code), d->flt_count[g]);
        }
    }
    printf("\n");
}

/* @verifies HLR-HAL-020 HLR-HAL-022 HLR-HAL-024 HLR-HAL-025 HLR-HAL-026 HLR-HAL-027 HLR-HAL-028 HLR-HAL-030 HLR-HAL-031 HLR-HAL-032 HLR-HAL-033 HLR-HAL-036 HLR-HAL-039 HLR-HAL-060 HLR-HAL-063 HLR-HAL-064 HLR-FCS-210 LLR-FCS-INP-003 LLR-HAL-BUS-105 LLR-HAL-BUS-108 LLR-HAL-BUS-119 LLR-HAL-BUS-122 LLR-HAL-BUS-123 LLR-HAL-BUS-176 LLR-HAL-BUS-177 LLR-HAL-BUS-183 LLR-HAL-BUS-126 LLR-HAL-BUS-129 LLR-HAL-BUS-131 LLR-HAL-BUS-142 LLR-HAL-BUS-143 LLR-HAL-BUS-144 LLR-HAL-BUS-145 LLR-HAL-BUS-146 LLR-HAL-BUS-147 LLR-HAL-BUS-150 LLR-HAL-BUS-151 LLR-HAL-BUS-154 LLR-HAL-BUS-155 LLR-HAL-BUS-106 LLR-HAL-BUS-107 LLR-HAL-BUS-109 LLR-HAL-BUS-110 LLR-HAL-BUS-111 LLR-HAL-BUS-112 LLR-HAL-BUS-113 LLR-HAL-BUS-115 LLR-HAL-BUS-117 LLR-HAL-BUS-135 LLR-HAL-BUS-149 LLR-HAL-BUS-156 LLR-HAL-BUS-157 LLR-HAL-BUS-161 LLR-HAL-BUS-163 */
static void b_nominal(void)
{
    int i;
    unsigned g, t;
    azos_fault_status_t fs;
    const azos_site_t site = { 0u, (azos_u16)__LINE__, "b_nominal" };
    boot_hover();
    /* an AZOS fault on lane B (a budget overrun, as on a loaded host): the kernel keeps it in its
     * NVM window through the processor port, which is no FRAM corruption for the NVM CBIT */
    UT_ASSERT(azos_fault_raise(&W.lane[1].os, AZOS_FLT_BUDGET, 0, &site));
    /* the MCE channels see a fresh command every frame: no relay chatter */
    UT_EQ(relay_changes(2.0), 0);
    UT_ASSERT(fly(8.0) < 10.0);
    UT_EQ(relays(), 3);
    UT_EQ(azos_fault_status(&W.lane[1].os, &fs), AZOS_OK);
    UT_ASSERT(fs.nvm_records > 0u);
    for (i = 0; i < (int)HAL_LANES; i++) {
        const sim_lane_t *L = &W.lane[i];
        const ccdl_sensor_msg_t *s = &L->fcs.p0.own_sens;
        const dev_lane_t *d = &W.bus.lane[i];
        bool clean = true;
        /* every group read valid from its frames, every link up */
        UT_EQ(s->valid, (1u << SG_COUNT) - 1u);
        UT_EQ(L->fcs.p0.ccdl_ok, 7);
        /* no false alarm: no bus fault and no CBIT failure in 10 s of flight */
        for (g = 0; g < BP_FLT_SLOTS; g++) {
            clean = clean && (L->io.drv.flt_count[g] == 0u);
        }
        UT_ASSERT(clean);
        if (!clean) dump(i);
        for (t = 0; t < BP_CB_N; t++) {
            UT_EQ(cbit(i, (uint8_t)t)->fails, 0);
            UT_ASSERT(cbit(i, (uint8_t)t)->runs > 0u);
        }
        /* the values decoded from the frames agree with the devices within resolution and
         * one transmit interval */
        UT_NEAR(s->ahrs.theta, L->io.ahrs.theta, 0.01);
        UT_NEAR(s->ahrs.phi, L->io.ahrs.phi, 0.01);
        /* the flight software computes air data from the raw pressures (fcs_cond.c): check the
         * decoded raw labels against the air data computer model */
        UT_NEAR(s->air.p_static, L->io.air.p_static, 10.0);
        UT_NEAR(s->air.p_total, L->io.air.p_total, 10.0);
        UT_NEAR(s->air.tat, L->io.air.tat, 0.5);
        UT_NEAR(s->imu.temp, L->io.imu.temp, 0.2);
        UT_NEAR(s->radalt.height, L->io.radalt.height, 0.5);
        UT_EQ(s->gnss.pos.lat, L->io.gnss.pos.lat); /* the position codes arrive bit for bit */
        UT_EQ(s->gnss.pos.lon, L->io.gnss.pos.lon);
        UT_NEAR(s->eng[0].n1, L->io.eng[0].n1, 0.5);
        UT_NEAR(L->fcs.p0.cond.tot_x[1], L->io.eng[1].tot, 2.0); /* TOT before its lag compensation */
        UT_NEAR(s->rotor.nr, L->io.rotor.nr, 0.2);
        UT_NEAR(s->inc.coll, L->io.inc.coll, 0.005);
        UT_NEAR(s->act_pos[0], L->io.act_fb.pos[0], 0.01);
        /* bus loads within their budgets (design limit 50 %) */
        UT_ASSERT(d->st[BUS_CAN].load > 0.05 && d->st[BUS_CAN].load < 0.5);
        UT_ASSERT(d->st[BUS_CANB].load > 0.05 && d->st[BUS_CANB].load < 0.5);
        UT_ASSERT(d->st[BUS_CANE].load > 0.05 && d->st[BUS_CANE].load < 0.5);
        UT_ASSERT(d->st[BUS_CCDL].load > 0.02 && d->st[BUS_CCDL].load < 0.7);
        if (i == 0) {
            printf("    bus load lane A: CAN-A %.1f %%, CAN-B %.1f %%, CAN-E %.1f %%, CCDL %.1f %%, AHRS %.1f %%, ADC %.1f %%, RA %.1f %%, GNSS %.1f %%\n",
                   100.0 * d->st[BUS_CAN].load, 100.0 * d->st[BUS_CANB].load, 100.0 * d->st[BUS_CANE].load,
                   100.0 * d->st[BUS_CCDL].load,
                   100.0 * d->st[BUS_AHRS].load,
                   100.0 * d->st[BUS_ADC].load, 100.0 * d->st[BUS_RA].load, 100.0 * d->st[BUS_GNSS].load);
        }
        UT_ASSERT(d->st[BUS_AHRS].load > 0.01 && d->st[BUS_AHRS].load < 0.5);
        UT_EQ(L->io.hw.can[BP_CAN_A].tec, 0);
        UT_EQ(L->io.hw.can[BP_CAN_A].rec, 0);
        UT_EQ(L->io.hw.can[BP_CAN_B].tec, 0);
        UT_EQ(L->io.hw.can[BP_CAN_B].rec, 0);
        UT_EQ(L->io.hw.can[BP_CAN_E].tec, 0);
        UT_EQ(L->io.hw.can[BP_CAN_E].rec, 0);
    }
    /* the engines are commanded through the EIU: rotor speed governed */
    UT_ASSERT(heli_nr(&W.heli) > 98.0 && heli_nr(&W.heli) < 102.0);
}

/** One injected bus fault and what must be detected. */
typedef struct {
    const char *cmd;    /* ground-station command */
    double secs;        /* flight time after the injection */
    uint16_t code;      /* HAL fault code that must be reported (0: none at HAL level) */
    uint8_t where;      /* lanes that must report it */
    uint8_t cbit_id;    /* CBIT test that must fail, or NO_CBIT */
    uint16_t cbit_code; /* CBIT fault code reported with it */
    uint8_t group;      /* sensor group lane B must read invalid, or NO_GROUP */
    bool link_down;     /* A and C must stop using B's CCDL link */
} bus_case_t;

static const bus_case_t k_cases[] = {
    /* ARINC 429 */
    { "bus ahrs B ber 0.01", 4.0, BP_FLT_A429_PARITY, SELF, BP_CB_A429_PARITY, BP_FLT_CB_A429_PARITY, NO_GROUP, false },
    { "bus ahrs B off", 4.0, BP_FLT_A429_TIMEOUT, SELF, BP_CB_A429_REFRESH, BP_FLT_CB_A429_REFRESH, SG_AHRS, false },
    { "bus ahrs B label", 4.0, BP_FLT_A429_LABEL, SELF, BP_CB_A429_REFRESH, BP_FLT_CB_A429_REFRESH, SG_AHRS, false },
    { "bus adc B drop 1", 4.0, BP_FLT_A429_TIMEOUT, SELF, BP_CB_A429_REFRESH, BP_FLT_CB_A429_REFRESH, SG_AIR, false },
    { "bus adc B babble", 4.0, BP_FLT_A429_LABEL, SELF, NO_CBIT, 0u, NO_GROUP, false },
    { "bus ra B ssm", 4.0, BP_FLT_A429_SSM, SELF, BP_CB_A429_SSM, BP_FLT_CB_A429_SSM, SG_RADALT, false },
    { "bus gnss B sdi", 4.0, BP_FLT_A429_SDI, SELF, BP_CB_A429_REFRESH, BP_FLT_CB_A429_REFRESH, SG_GNSS, false },
    { "bus wrap B off", 4.0, BP_FLT_CB_A429_WRAP, SELF, BP_CB_A429_WRAP, BP_FLT_CB_A429_WRAP, NO_GROUP, false },
    /* CAN-A / ARINC 825: the lane's MCE channels (servo commands, MCE status) */
    { "bus can B ber 0.001", 4.0, BP_FLT_CAN_BUSERR, SELF, NO_CBIT, 0u, NO_GROUP, false },
    { "bus can B drop 0.5", 4.0, BP_FLT_CAN_E2E_LOST, SELF, BP_CB_CAN_E2E, BP_FLT_CB_CAN_E2E, NO_GROUP, false },
    /* CAN-A carries about 22 % in the hover: a node winning 75 % of the arbitrations takes it above
       the 70 % CBIT limit (the default 50 % only doubles it) */
    { "bus can B babble 0.75", 4.0, BP_FLT_CAN_ID, SELF, BP_CB_CAN_LOAD, BP_FLT_CB_CAN_LOAD, NO_GROUP, false },
    { "bus can B stuck", 4.0, BP_FLT_CAN_E2E_REP, SELF, BP_CB_CAN_E2E, BP_FLT_CB_CAN_E2E, SG_LVDT, false },
    { "bus can B crc", 4.0, BP_FLT_CAN_E2E_CRC, SELF, BP_CB_CAN_E2E, BP_FLT_CB_CAN_E2E, SG_LVDT, false },
    { "bus can B rci", 4.0, BP_FLT_CAN_RCI, SELF, BP_CB_CAN_REFRESH, BP_FLT_CB_CAN_REFRESH, SG_LVDT, false },
    { "bus can B dlc", 4.0, BP_FLT_CAN_DLC, SELF, BP_CB_CAN_REFRESH, BP_FLT_CB_CAN_REFRESH, SG_LVDT, false },
    { "bus can B busoff", 4.0, BP_FLT_CAN_BUSOFF, SELF, BP_CB_CAN_STATE, BP_FLT_CB_CAN_BUSOFF, SG_LVDT, false },
    { "bus can B off", 4.0, BP_FLT_CAN_TIMEOUT, SELF, BP_CB_CAN_REFRESH, BP_FLT_CB_CAN_REFRESH, SG_LVDT, false },
    { "bus can B echo", 4.0, BP_FLT_CB_CAN_WRAP, SELF, BP_CB_CAN_WRAP, BP_FLT_CB_CAN_WRAP, NO_GROUP, false },
    /* CAN-B / ARINC 825: EIU, DMU, FQU and MDL (engines, drive train, fuel, route) */
    { "bus canb B ber 0.001", 4.0, BP_FLT_CAN_BUSERR, SELF, NO_CBIT, 0u, NO_GROUP, false },
    { "bus canb B babble", 4.0, BP_FLT_CAN_ID, SELF, BP_CB_CAN_LOAD, BP_FLT_CB_CAN_LOAD, NO_GROUP, false },
    { "bus canb B stuck", 4.0, BP_FLT_CAN_E2E_REP, SELF, BP_CB_CAN_E2E, BP_FLT_CB_CAN_E2E, SG_ENG1, false },
    { "bus canb B crc", 4.0, BP_FLT_CAN_E2E_CRC, SELF, BP_CB_CAN_E2E, BP_FLT_CB_CAN_E2E, SG_ENG1, false },
    { "bus canb B rci", 4.0, BP_FLT_CAN_RCI, SELF, BP_CB_CAN_REFRESH, BP_FLT_CB_CAN_REFRESH, SG_ENG2, false },
    { "bus canb B busoff", 4.0, BP_FLT_CAN_BUSOFF, SELF, BP_CB_CAN_STATE, BP_FLT_CB_CAN_BUSOFF, SG_ENG1, false },
    { "bus canb B off", 4.0, BP_FLT_CAN_TIMEOUT, SELF, BP_CB_CAN_REFRESH, BP_FLT_CB_CAN_REFRESH, SG_ENG1, false },
    /* CCDL: B's transmitter is faulty, A and C detect it */
    { "bus ccdl B ber 0.0001", 4.0, BP_FLT_CCDL_FCS, PARTNERS, BP_CB_CCDL, BP_FLT_CB_CCDL, NO_GROUP, false },
    { "bus ccdl B babble", 4.0, BP_FLT_CCDL_ABORT, PARTNERS, BP_CB_CCDL, BP_FLT_CB_CCDL, NO_GROUP, true },
    { "bus ccdl B off", 4.0, 0u, PARTNERS, NO_CBIT, 0u, NO_GROUP, true },
    /* SPI */
    { "bus imu B ber 0.01", 4.0, BP_FLT_IMU_SUM, SELF, BP_CB_SPI_IMU, BP_FLT_CB_IMU, SG_IMU, false },
    { "bus imu B stuck", 4.0, BP_FLT_IMU_STALE, SELF, NO_CBIT, 0u, SG_IMU, false },
    { "bus imu B off", 4.0, BP_FLT_IMU_XFER, SELF, BP_CB_SPI_IMU, BP_FLT_CB_IMU, SG_IMU, false },
    { "bus ain B ber 0.01", 4.0, BP_FLT_AIN_CRC, SELF, BP_CB_SPI_AIN, BP_FLT_CB_AIN, SG_INCEPT, false },
    { "bus ain B off", 4.0, BP_FLT_AIN_XFER, SELF, BP_CB_SPI_AIN, BP_FLT_CB_AIN, SG_INCEPT, false },
    { "bus mag B ber 0.01", 4.0, BP_FLT_MAG_CRC, SELF, BP_CB_SPI_MAG, BP_FLT_CB_MAG, NO_GROUP, false },
    { "bus mag B off", 4.0, BP_FLT_MAG_XFER, SELF, BP_CB_SPI_MAG, BP_FLT_CB_MAG, NO_GROUP, false },
    /* I2C and board */
    { "bus i2c B nack", 4.0, BP_FLT_I2C_NACK, SELF, BP_CB_I2C, BP_FLT_CB_I2C, NO_GROUP, false },
    { "bus i2c B ber 0.05", 4.0, BP_FLT_I2C_AGREE, SELF, NO_CBIT, 0u, NO_GROUP, false },
    { "bus board B temp 90", 4.0, BP_FLT_CB_TEMP_WARN, SELF, BP_CB_BRD_TEMP, BP_FLT_CB_TEMP_WARN, NO_GROUP, false },
    { "bus board B temp 110", 4.0, BP_FLT_CB_TEMP_FAIL, SELF, BP_CB_BRD_TEMP, BP_FLT_CB_TEMP_FAIL, NO_GROUP, false },
    { "bus board B volt 23", 4.0, BP_FLT_CB_VOLT_WARN, SELF, BP_CB_BRD_POWER, BP_FLT_CB_VOLT_WARN, NO_GROUP, false },
    { "bus board B volt 20", 4.0, BP_FLT_CB_VOLT_FAIL, SELF, BP_CB_BRD_POWER, BP_FLT_CB_VOLT_FAIL, NO_GROUP, false },
    { "bus board B current 2.7", 4.0, BP_FLT_CB_CUR_WARN, SELF, BP_CB_BRD_POWER, BP_FLT_CB_CUR_WARN, NO_GROUP, false },
    { "bus board B current 3.5", 4.0, BP_FLT_CB_CUR_FAIL, SELF, BP_CB_BRD_POWER, BP_FLT_CB_CUR_FAIL, NO_GROUP, false },
    { "bus board B fram", 10.0, BP_FLT_CB_NVM, SELF, BP_CB_NVM_CRC, BP_FLT_CB_NVM, NO_GROUP, false },
    /* discretes */
    { "bus din B switch 1", 4.0, BP_FLT_DIN_SWITCH, SELF, NO_CBIT, 0u, NO_GROUP, false },
};

/* @verifies HLR-HAL-021 HLR-HAL-023 HLR-HAL-024 HLR-HAL-025 HLR-HAL-026 HLR-HAL-027 HLR-HAL-028 HLR-HAL-029 HLR-HAL-031 HLR-HAL-035 HLR-HAL-036 HLR-HAL-037 HLR-HAL-038 HLR-HAL-060 HLR-HAL-061 HLR-HAL-067 LLR-HAL-BUS-170 LLR-HAL-BUS-101 LLR-HAL-BUS-102 LLR-HAL-BUS-114 LLR-HAL-BUS-116 LLR-HAL-BUS-118 LLR-HAL-BUS-120 LLR-HAL-BUS-121 LLR-HAL-BUS-125 LLR-HAL-BUS-127 LLR-HAL-BUS-128 LLR-HAL-BUS-130 LLR-HAL-BUS-132 LLR-HAL-BUS-133 LLR-HAL-BUS-134 LLR-HAL-BUS-136 LLR-HAL-BUS-137 LLR-HAL-BUS-138 LLR-HAL-BUS-139 LLR-HAL-BUS-140 LLR-HAL-BUS-141 LLR-HAL-BUS-148 LLR-HAL-BUS-152 LLR-HAL-BUS-153 */
static void b_fault_injection(void)
{
    unsigned c;
    for (c = 0; c < UT_COUNT(k_cases); c++) {
        const bus_case_t *k = &k_cases[c];
        int i;
        bool bad = false;
        double worst;
        boot_hover();
        UT_ASSERT(sim_command(&W, k->cmd));
        worst = fly(k->secs);
        for (i = 0; i < (int)HAL_LANES; i++) {
            bool here = ((k->where >> i) & 1u) != 0u;
            if (k->code != 0u) {
                /* reported by the lanes that receive the faulty frames, and only by them */
                if (here) {
                    CHECK(count(i, k->code) > 0u);
                } else {
                    CHECK((count(i, k->code)) == 0);
                }
            }
            if (k->cbit_id != NO_CBIT) {
                if (here) {
                    CHECK(cbit(i, k->cbit_id)->fails > 0u);
                    CHECK(count(i, k->cbit_code) > 0u);
                } else {
                    CHECK((cbit(i, k->cbit_id)->fails) == 0);
                }
            }
        }
        if (k->group != NO_GROUP) {
            CHECK((W.lane[LANE_B].fcs.p0.own_sens.valid & (1u << k->group)) == 0);
            CHECK((W.lane[0].fcs.p0.own_sens.valid & (1u << k->group)) != 0u);
        }
        if (k->link_down) {
            /* the flight software of A and C no longer uses B's link */
            CHECK((W.lane[0].fcs.p0.ccdl_ok & 2u) == 0);
            CHECK((W.lane[2].fcs.p0.ccdl_ok & 2u) == 0);
        }
        /* the aircraft stays under control with at least two lanes engaged */
        CHECK(!W.heli.crashed);
        CHECK(worst < 10.0);
        CHECK(relays() >= 2);
        CHECK(W.lane[0].relay && W.lane[2].relay);
        if (bad) {
            printf("    case \"%s\":\n", k->cmd);
            for (i = 0; i < (int)HAL_LANES; i++) dump(i);
        }
    }
}

/** A fault with this code and detail was tracked by the health partition of the lane. */
static bool fcs_seen(int lane, fcs_fault_t code, uint8_t detail)
{
    const fcs_p2_t *p2 = &W.lane[lane].fcs.p2;
    uint8_t i;
    for (i = 0u; i < p2->n_faults; i++) {
        if ((p2->faults[i].code == (uint16_t)code) && (p2->faults[i].detail == detail)) return true;
    }
    return false;
}

/** Recompute the CRC-32 trailer of a serialised CCDL message. */
static void reseal(uint8_t *b, uint16_t len)
{
    uint32_t c = azos_crc32(0u, b, (azos_size)(len - FCS_CCDL_CRC_BYTES));
    b[len - 4u] = (uint8_t)c;
    b[len - 3u] = (uint8_t)(c >> 8);
    b[len - 2u] = (uint8_t)(c >> 16);
    b[len - 1u] = (uint8_t)(c >> 24);
}

/** Lane A's CCDL receiver gets a well-framed HDLC frame from lane B carrying this message,
 *  queued right behind B's own frames of a minor frame (still in lane A's receive FIFO), so that
 *  it is the latest one when lane A reads the link; repeated at B's next frames (at most 3 times)
 *  until lane A has rejected it. */
static void inject_to_a(uint8_t ch, const uint8_t *msg, uint16_t len)
{
    uint8_t wire[BP_HDLC_WIRE_MAX];
    uint16_t n = hdlc_encode((uint8_t)(BP_HDLC_ADDR_BASE + LANE_B), ch, msg, len, wire, (uint16_t)sizeof(wire));
    uint16_t i;
    int k, t;
    for (t = 0; (t < 3) && (W.lane[0].fcs.p0.ccdl_rej[LANE_B][ch] == 0u); t++) {
        run(1.0 / WORLD_STEPS_PER_S);
        for (k = 0; (k < 100) && (W.lane[0].io.hw.ccdl_rx[LANE_B].n == 0u); k++) run(1.0 / WORLD_STEPS_PER_S);
        for (i = 0; i < n; i++) (void)hal_sitl_fifo_push(&W.lane[0].io.hw.ccdl_rx[LANE_B], wire[i]);
        for (k = 0; (k < (int)(AZOS_MINOR_US / WORLD_STEP_US)) && (W.lane[0].fcs.p0.ccdl_rej[LANE_B][ch] == 0u); k++) {
            run(1.0 / WORLD_STEPS_PER_S);
        }
    }
}

/* Messages that pass the link's frame check but not the lanes' message checks: each check has its
 * own fault, with the channel and sending lane, at the receiving lane only; the link stays in use.
 * @verifies HLR-FCS-210 HLR-FCS-211 LLR-FCS-CCD-001 LLR-FCS-CCD-003 LLR-FCS-OUT-603 LLR-FCS-HLT-602
 *           LLR-FCS-HLT-603 LLR-FCS-INP-004 */
static void b_ccdl_message_checks(void)
{
    static const fcs_fault_t k_code[] = { FLT_CCDL_LENGTH, FLT_CCDL_CRC, FLT_CCDL_VERSION, FLT_CCDL_TYPE,
                                          FLT_CCDL_LANE };
    const uint8_t detail = (uint8_t)(CCDL_CH_SENSORS * FCS_CCDL_DETAIL_STRIDE + LANE_B);
    unsigned c, j;
    boot_hover();
    for (c = 0; c < UT_COUNT(k_code); c++) {
        static ccdl_sensor_msg_t m;
        uint8_t w[FCS_CCDL_SENS_BYTES];
        uint16_t n;
        bool bad = false;
        int i;
        m = W.lane[LANE_B].fcs.p0.own_sens;
        n = fcs_ccdl_sens_encode(&m, w);
        switch (k_code[c]) {
        case FLT_CCDL_LENGTH: n = (uint16_t)(n - 1u); break;
        case FLT_CCDL_CRC: w[20] ^= 0x04u; break;
        case FLT_CCDL_VERSION: w[FCS_CCDL_OFF_VERSION] = (uint8_t)(FCS_CCDL_VERSION + 1u); reseal(w, n); break;
        case FLT_CCDL_TYPE: w[FCS_CCDL_OFF_TYPE] = FCS_CCDL_TYPE_COMMANDS; reseal(w, n); break;
        default: w[FCS_CCDL_OFF_LANE] = 2u; reseal(w, n); break;
        }
        inject_to_a(CCDL_CH_SENSORS, w, n);
        run(0.3);
        CHECK(fcs_seen(0, k_code[c], detail));
        for (j = 0; j <= c; j++) {
            CHECK(!fcs_seen(2, k_code[j], detail));
        }
        for (j = c + 1u; j < UT_COUNT(k_code); j++) {
            CHECK(!fcs_seen(0, k_code[j], detail));
        }
        /* no HAL frame error: the frame itself was sound */
        CHECK(count(0, BP_FLT_CCDL_FCS) == 0u);
        CHECK((W.lane[0].fcs.p0.ccdl_ok & 2u) != 0u);
        CHECK(relays() == 3);
        if (bad) {
            printf("    case %u:\n", c);
            for (i = 0; i < (int)HAL_LANES; i++) dump(i);
        }
    }
    UT_ASSERT(!W.heli.crashed);
}

/* @verifies HLR-HAL-022 HLR-HAL-024 HLR-HAL-030 HLR-HAL-032 HLR-HAL-035 HLR-HAL-036 LLR-HAL-BUS-126 LLR-HAL-BUS-127 LLR-HAL-BUS-129 LLR-HAL-BUS-137 LLR-HAL-BUS-151 */
static void b_busoff_recovery(void)
{
    boot_hover();
    UT_ASSERT(sim_command(&W, "bus can B busoff"));
    (void)fly(2.0);
    UT_ASSERT(W.lane[LANE_B].io.hw.can[BP_CAN_A].bus_off);
    UT_ASSERT(!W.lane[LANE_B].io.hw.can[BP_CAN_B].bus_off);
    UT_EQ(cbit(LANE_B, BP_CB_CAN_STATE)->level, BP_CB_LEVEL_FAIL);
    /* lane B cannot command its MCE channels: they time out and it disengages */
    UT_ASSERT(!W.lane[LANE_B].relay);
    UT_ASSERT(W.lane[0].relay && W.lane[2].relay);
    UT_ASSERT(sim_command(&W, "bus clear"));
    (void)fly(3.0);
    /* 128 x 11 recessive bits, then the controller rejoins and the data is valid again */
    UT_ASSERT(!W.lane[LANE_B].io.hw.can[BP_CAN_A].bus_off);
    UT_EQ(W.lane[LANE_B].io.hw.can[BP_CAN_A].tec, 0);
    UT_EQ(cbit(LANE_B, BP_CB_CAN_STATE)->level, BP_CB_LEVEL_PASS);
    UT_ASSERT((W.lane[LANE_B].fcs.p0.own_sens.valid & (1u << SG_LVDT)) != 0u);
    UT_ASSERT((W.lane[LANE_B].fcs.p0.own_sens.valid & (1u << SG_ENG1)) != 0u);
    UT_ASSERT(!W.heli.crashed);
}

/* @verifies HLR-HAL-035 LLR-HAL-BUS-100 LLR-HAL-BUS-101 LLR-HAL-BUS-103 LLR-HAL-BUS-104 */
static void b_fault_log_records(void)
{
    const hal_sitl_drv_t *d;
    const hal_sitl_fault_t *f;
    char buf[8192];
    size_t n;
    boot_hover();
    UT_ASSERT(sim_command(&W, "bus ahrs B ber 0.01"));
    UT_ASSERT(sim_command(&W, "bus watch B"));
    (void)fly(2.0);
    d = &W.lane[LANE_B].io.drv;
    UT_ASSERT(d->log_count > 0u);
    /* every record carries time, code, severity, source, file, function, line and detail */
    f = &d->log[(d->log_head + BP_FLT_LOG - 1u) % BP_FLT_LOG];
    UT_ASSERT(f->code != 0u);
    UT_ASSERT(f->file != NULL && strstr(f->file, "hal_sitl_bus.c") != NULL);
    UT_ASSERT(f->func != NULL && f->func[0] != '\0');
    UT_ASSERT(f->line > 0u);
    UT_ASSERT(f->t_us > 0u);
    /* a repeated code is counted every time but logged at most every 100 ms */
    UT_ASSERT(count(LANE_B, BP_FLT_A429_PARITY) > d->log_count);
    UT_ASSERT(strcmp(hal_sitl_cbit_name(BP_CB_CAN_LOAD), "CAN bus load") == 0);
    UT_EQ(hal_sitl_cbit_period(BP_CB_A429_REFRESH), BP_CB_MED_US);
    UT_EQ(hal_sitl_cbit_period(BP_CB_N), 0);
    /* the bus monitor message and the CBIT table of the status message */
    n = busmon_cbit_json(&W, buf, sizeof(buf));
    UT_ASSERT(n > 0u && strstr(buf, "\"A429 parity rate\"") != NULL);
    {
        static char mon[DP_JSON_CAP];
        n = busmon_json(&W, mon, sizeof(mon));
        UT_ASSERT(n > 0u);
        UT_ASSERT(strstr(mon, "\"type\":\"bus\"") != NULL);
        UT_ASSERT(strstr(mon, "A429 parity") != NULL);
        UT_ASSERT(strstr(mon, "pressure altitude") != NULL);
        UT_ASSERT(strstr(mon, "MCE status 1") != NULL);
        /* both CAN controllers and the status of every label and message */
        UT_ASSERT(strstr(mon, "\"name\":\"CAN-B\"") != NULL);
        UT_ASSERT(strstr(mon, "\"msgs\":[[\"ahrs\",\"324\"") != NULL);
        UT_ASSERT(strstr(mon, "\"engine data 3, ENG 2\",\"rx\"") != NULL);
        UT_ASSERT(strstr(mon, "\"route segment\",\"rx\"") != NULL);
    }
    UT_ASSERT(sim_command(&W, "bus watch off"));
    UT_EQ(busmon_json(&W, buf, sizeof(buf)), 0);
    /* commands the simulator refuses */
    UT_ASSERT(!sim_command(&W, "bus ahrs B busoff"));
    UT_ASSERT(!sim_command(&W, "bus nosuch B off"));
    UT_ASSERT(!sim_command(&W, "bus can D off"));
    UT_ASSERT(!sim_command(&W, "bus can B ber -1"));
}

void suite_bus_faults(void);
void suite_bus_faults(void)
{
    static const ut_case_t cases[] = {
        { "buses: nominal frames decoded, no false alarm, loads in budget", b_nominal },
        { "buses: every injected bus fault detected by the lane's software", b_fault_injection },
        { "buses: CAN bus-off disengages the lane, recovery after the fault", b_busoff_recovery },
        { "buses: fault records, CBIT table and bus monitor", b_fault_log_records },
        { "buses: CCDL message checks (length, CRC, version, type, lane) end to end", b_ccdl_message_checks },
    };
    (void)ut_run("Avionics buses in the loop", cases, UT_COUNT(cases));
}

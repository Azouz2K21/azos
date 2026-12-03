/**
 * @file fcs_lane.c
 * @brief Lane configuration: partitions, schedule, ports and health-monitor rules.
 */
#include <string.h>

#include "fcs_fault_log.h"
#include "fcs_internal.h"
#include "fcs_lane_params.h"

/** Health-monitor rules for errors not attributed to a partition. */
static const azos_hm_rule_t k_module_hm[AZOS_ERR_COUNT] = {
    { AZOS_ACT_LOG, 0u },          /* BUDGET */
    { AZOS_ACT_LOG, 0u },          /* FRAME_OVERRUN */
    { AZOS_ACT_LOG, 0u },          /* ACCESS */
    { AZOS_ACT_LOG, 0u },          /* PORT_OVERFLOW */
    { AZOS_ACT_RESET_MODULE, LNP_HM_SEQUENCE_RESET }, /* SEQUENCE */
    { AZOS_ACT_LOG, 0u },          /* APPLICATION */
    { AZOS_ACT_LOG, 0u },          /* NUMERIC */
    { AZOS_ACT_RESET_MODULE, 0u }, /* HARDWARE */
    { AZOS_ACT_RESET_MODULE, 0u }, /* CONFIG_CRC */
    { AZOS_ACT_LOG, 0u },          /* MEMORY */
    { AZOS_ACT_LOG, 0u },          /* STACK */
    { AZOS_ACT_RESET_MODULE, 0u }  /* IMAGE */
};

/** Rules for the flight-critical partitions P0 and P1: fail-stop on integrity errors. */
static const azos_hm_rule_t k_critical_hm[AZOS_ERR_COUNT] = {
    { AZOS_ACT_LOG, 0u },          /* BUDGET: execution time on a host is not deterministic */
    { AZOS_ACT_LOG, 0u },          /* FRAME_OVERRUN */
    { AZOS_ACT_RESET_MODULE, 0u }, /* ACCESS */
    { AZOS_ACT_LOG, 0u },          /* PORT_OVERFLOW */
    { AZOS_ACT_RESET_MODULE, LNP_HM_SEQUENCE_RESET }, /* SEQUENCE */
    { AZOS_ACT_LOG, 0u },          /* APPLICATION */
    { AZOS_ACT_LOG, 0u },          /* NUMERIC */
    { AZOS_ACT_RESET_MODULE, 0u }, /* HARDWARE */
    { AZOS_ACT_RESET_MODULE, 0u }, /* CONFIG_CRC */
    { AZOS_ACT_RESET_MODULE, 0u }, /* MEMORY */
    { AZOS_ACT_LOG, 0u },          /* STACK: host stack use depends on the compiler options */
    { AZOS_ACT_RESET_MODULE, 0u }  /* IMAGE */
};

/** Rules for P2 and P3: restart the partition. */
static const azos_hm_rule_t k_support_hm[AZOS_ERR_COUNT] = {
    { AZOS_ACT_LOG, 0u },                /* BUDGET */
    { AZOS_ACT_LOG, 0u },                /* FRAME_OVERRUN */
    { AZOS_ACT_RESTART_PARTITION, 0u },  /* ACCESS */
    { AZOS_ACT_LOG, 0u },                /* PORT_OVERFLOW */
    { AZOS_ACT_LOG, 0u },                /* SEQUENCE */
    { AZOS_ACT_RESTART_PARTITION, LNP_HM_APPLICATION_RESTART }, /* APPLICATION */
    { AZOS_ACT_LOG, 0u },                /* NUMERIC */
    { AZOS_ACT_RESET_MODULE, 0u },       /* HARDWARE */
    { AZOS_ACT_RESET_MODULE, 0u },       /* CONFIG_CRC */
    { AZOS_ACT_RESTART_PARTITION, 0u },  /* MEMORY */
    { AZOS_ACT_LOG, 0u },                /* STACK */
    { AZOS_ACT_RESET_MODULE, 0u }        /* IMAGE */
};

/** Every schedule-table entry of the lane. */
#define ALL_PROCS ((azos_u64)((AZOS_PROC_BIT(PROC_COUNT)) - 1u))

/**
 * Module schedules. FLIGHT is active from power-up; P2 selects MAINT while maintenance mode is
 * active. MAINT releases the same processes for now: it is where ground-only functions are to
 * be added without changing the flight schedule.
 */
static const azos_schedule_cfg_t k_schedules[SCHED_COUNT] = {
    { "FLIGHT", ALL_PROCS, 0x0001u, NULL, 0u },
    { "MAINT", ALL_PROCS, 0x0001u, NULL, 0u }
};

/** Every minor frame (160 Hz). */
#define ALL ((azos_u16)((1u << AZOS_MINORS_PER_MAJOR) - 1u))
/** Even minor frames (80 Hz). */
#define EVEN ((azos_u16)(LNP_MASK_EVEN & ALL))
/** Odd minor frames (80 Hz). */
#define ODD ((azos_u16)(LNP_MASK_ODD & ALL))
/** First minor frame of the major frame only (40 Hz, a major-frame process). */
#define MAJOR 0x0001u

/**
 * @brief Fill one schedule-table entry.
 *
 * @llr LLR-FCS-LAN-001 set_proc shall fill a process entry with the given name, partition,
 *      entry point, lane argument, minor mask, tick, budget and criticality, released every
 *      major frame.
 * @llr LLR-FCS-LAN-401 set_proc shall give every process a stack budget of LNP_PROC_STACK_BYTES.
 * @trace HLR-FCS-001, HLR-AZOS-040
 */
static void set_proc(fcs_lane_t *l, azos_u8 idx, const azos_char *name, azos_u8 part,
                     azos_process_fn fn, azos_u16 mask, azos_u8 tick, azos_u32 budget, azos_bool critical)
{
    azos_process_cfg_t *p = &l->procs[idx];
    p->name = name;
    p->partition = part;
    p->entry = fn;
    p->arg = l;
    p->minor_mask = mask;
    p->tick = tick;
    p->major_period = 1u;
    p->major_phase = 0u;
    p->budget_us = budget;
    p->critical = critical;
    p->stack_bytes = LNP_PROC_STACK_BYTES;
}

/**
 * @brief Fill one memory region entry: the data of one partition.
 *
 * @llr LLR-FCS-LAN-402 set_region shall fill a region entry with the given name, base, size and
 *      owning partition, readable by no other partition.
 * @trace HLR-FCS-001, HLR-AZOS-035
 */
static void set_region(fcs_lane_t *l, azos_u8 part, const azos_char *name, void *base, azos_u32 size)
{
    azos_region_cfg_t *r = &l->regions[part];
    r->name = name;
    r->base = base;
    r->size = size;
    r->owner = part;
    r->readers = 0u;
}

/**
 * @brief Fill one port entry.
 *
 * @llr LLR-FCS-LAN-002 set_port shall fill a port entry with the given name, kind, source,
 *      destination, message size, depth and refresh period.
 * @trace HLR-FCS-001
 */
static void set_port(fcs_lane_t *l, azos_u8 idx, const azos_char *name, azos_port_kind_t kind,
                     azos_u8 src, azos_u8 dst, azos_u32 size, azos_u16 depth, azos_u32 refresh)
{
    azos_port_cfg_t *p = &l->ports[idx];
    p->name = name;
    p->kind = kind;
    p->src_partition = src;
    p->dst_partition = dst;
    p->msg_size = (azos_u16)size;
    p->depth = depth;
    p->refresh_us = refresh;
}

/**
 * @brief Control-law implementation of a lane.
 *
 * @llr LLR-FCS-LAN-003 fcs_claw_for_lane shall return implementation A for lane 0,
 *      implementation B for lane 1 and implementation C for any other lane.
 * @trace HLR-FCS-002
 */
const fcs_claw_ops_t *fcs_claw_for_lane(azos_u8 lane)
{
    const fcs_claw_ops_t *ops = &fcs_claw_c;
    if (lane == 0u) {
        ops = &fcs_claw_a;
    } else if (lane == 1u) {
        ops = &fcs_claw_b;
    } else {
        /* lane C */
    }
    return ops;
}

/**
 * @brief Build a lane's AZOS configuration and initialise AZOS with it.
 *
 * @llr LLR-FCS-LAN-004 fcs_lane_init shall return AZOS_E_PARAM for a NULL argument.
 * @llr LLR-FCS-LAN-005 fcs_lane_init shall clear the lane, record the HAL, AZOS instance,
 *      simplex flag and the lane identity read from the HAL (limited to 0..2).
 * @llr LLR-FCS-LAN-006 fcs_lane_init shall configure four partitions: P0 FCS (DAL A, ticks
 *      0-4), P1 ENGINE (DAL A, ticks 5-6), P2 HEALTH (DAL B, ticks 7-8) and P3 IO (DAL D,
 *      tick 9), with fail-stop health-monitor rules for P0 and P1 and partition-restart rules
 *      for P2 and P3.
 * @llr LLR-FCS-LAN-007 fcs_lane_init shall configure the schedule: input (tick 0), vote and
 *      navigation (tick 1), modes and guidance (tick 2), control law (tick 3) and output
 *      (tick 4) every minor frame; engine control (tick 5) every minor frame; engine
 *      monitoring (tick 6), continuous BIT (tick 7) and telemetry (tick 9) in even minor
 *      frames; fault management (tick 7) and maintenance I/O (tick 9) in odd minor frames; BIT
 *      and maintenance (tick 8) every minor frame; and the OS health check (tick 7) once per
 *      major frame, in its first minor frame. The P0 and P1 control processes shall be critical.
 * @llr LLR-FCS-LAN-201 fcs_lane_init shall schedule the flight-management process in P0 at
 *      tick 0 after the input process, once per major frame in its first minor frame (40 Hz),
 *      with a budget of 300 us; it shall be critical.
 *      The execution budgets of the processes sharing a tick shall add up to no more than
 *      AZOS_TICK_US (625 us).
 * @llr LLR-FCS-LAN-008 fcs_lane_init shall configure the inter-partition sampling and queuing
 *      ports listed in fcs_lane.h and the slack process of P2.
 * @llr LLR-FCS-LAN-403 fcs_lane_init shall identify the configuration as AZOS_CONFIG_FORMAT
 *      with part number "AZOS-FCS-CFG" and the FCS version; configure the module schedules
 *      FLIGHT (initial) and MAINT, which may be changed by P2 only; give each partition its
 *      data (p0 to p3) as a memory region it alone may access; select every CBIT test; give the
 *      lane number as the module identity of fault records; and let P2 clear and erase faults.
 * @llr LLR-FCS-LAN-701 fcs_lane_init shall give AZOS the FCS fault catalogue
 *      (fcs_fault_catalogue) as the application catalogue of the lane's configuration.
 * @llr LLR-FCS-LAN-009 fcs_lane_init shall return the result of azos_init with this
 *      configuration.
 * @trace HLR-FCS-001, HLR-FCS-002, HLR-FCS-120, HLR-FCS-215, HLR-AZOS-030, HLR-AZOS-035, HLR-AZOS-044,
 *        HLR-AZOS-050
 */
azos_status_t fcs_lane_init(fcs_lane_t *l, azos_t *os, const azos_port_t *port, const hal_t *hal,
                            azos_bool simplex)
{
    azos_status_t st;
    if ((l == NULL) || (os == NULL) || (port == NULL) || (hal == NULL) || (hal->ops == NULL)) {
        /* no AZOS instance is initialised yet, so there is no fault log to write: the start-up
         * code that called this halts the lane on the status (sim/world.c lane_boot) */
        st = AZOS_E_PARAM; /* rules: allow FAULT -- no fault log exists before azos_init */
    } else {
        azos_u8 id;
        (void)memset(l, 0, sizeof(*l));
        l->hal = hal;
        l->os = os;
        l->simplex = simplex;
        id = hal->ops->lane_id(hal->ctx);
        l->lane = (id < HAL_LANES) ? id : (azos_u8)(HAL_LANES - 1u);

        l->parts[PART_FCS] = (azos_partition_cfg_t){ "FCS", 'A', LNP_P0_TICKS, fcs_p0_init, l, k_critical_hm };
        l->parts[PART_ENGINE] = (azos_partition_cfg_t){ "ENGINE", 'A', LNP_P1_TICKS, fcs_p1_init, l, k_critical_hm };
        l->parts[PART_HEALTH] = (azos_partition_cfg_t){ "HEALTH", 'B', LNP_P2_TICKS, fcs_p2_init, l, k_support_hm };
        l->parts[PART_IO] = (azos_partition_cfg_t){ "IO", 'D', LNP_P3_TICKS, fcs_p3_init, l, k_support_hm };

        set_proc(l, PROC_INPUT, "input", PART_FCS, fcs_proc_input, ALL, LNP_TICK_INPUT, LNP_BUDGET_INPUT_US, true);
        set_proc(l, PROC_FMS, "fms", PART_FCS, fcs_proc_fms, MAJOR, LNP_TICK_INPUT, FMS_BUDGET_US, true);
        set_proc(l, PROC_VOTE, "vote", PART_FCS, fcs_proc_vote, ALL, LNP_TICK_VOTE, LNP_BUDGET_VOTE_US, true);
        set_proc(l, PROC_NAV, "nav", PART_FCS, fcs_proc_nav, ALL, LNP_TICK_NAV, LNP_BUDGET_NAV_US, true);
        set_proc(l, PROC_MODES, "modes", PART_FCS, fcs_proc_modes, ALL, LNP_TICK_MODES, LNP_BUDGET_MODES_US, true);
        set_proc(l, PROC_GUIDANCE, "guidance", PART_FCS, fcs_proc_guidance, ALL, LNP_TICK_GUIDANCE, LNP_BUDGET_GUIDANCE_US, true);
        set_proc(l, PROC_CLAW, "claw", PART_FCS, fcs_proc_claw, ALL, LNP_TICK_CLAW, LNP_BUDGET_CLAW_US, true);
        set_proc(l, PROC_OUTPUT, "output", PART_FCS, fcs_proc_output, ALL, LNP_TICK_OUTPUT, LNP_BUDGET_OUTPUT_US, true);
        set_proc(l, PROC_ENGINE, "engine", PART_ENGINE, fcs_proc_engine, ALL, LNP_TICK_ENGINE, LNP_BUDGET_ENGINE_US, true);
        set_proc(l, PROC_ENG_MON, "eng_mon", PART_ENGINE, fcs_proc_eng_monitor, EVEN, LNP_TICK_ENG_MON, LNP_BUDGET_ENG_MON_US, false);
        set_proc(l, PROC_CBIT, "cbit", PART_HEALTH, fcs_proc_cbit, EVEN, LNP_TICK_HEALTH, LNP_BUDGET_CBIT_US, false);
        set_proc(l, PROC_FAULTS, "faults", PART_HEALTH, fcs_proc_faults, ODD, LNP_TICK_HEALTH, LNP_BUDGET_FAULTS_US, false);
        set_proc(l, PROC_BIT, "bit_maint", PART_HEALTH, fcs_proc_bit, ALL, LNP_TICK_BIT, LNP_BUDGET_BIT_US, false);
        set_proc(l, PROC_TELEMETRY, "telemetry", PART_IO, fcs_proc_telemetry, EVEN, LNP_TICK_IO, LNP_BUDGET_IO_US, false);
        set_proc(l, PROC_MAINT_IO, "maint_io", PART_IO, fcs_proc_maint_io, ODD, LNP_TICK_IO, LNP_BUDGET_IO_US, false);
        set_proc(l, PROC_OS_HEALTH, "os_health", PART_HEALTH, fcs_proc_os_health, MAJOR, LNP_TICK_HEALTH, LNP_BUDGET_OS_HEALTH_US, false);

        set_port(l, PORT_FCS_TO_ENG, "fcs_to_eng", AZOS_PORT_SAMPLING, PART_FCS, PART_ENGINE,
                 sizeof(msg_fcs_to_eng_t), 0u, LNP_REFRESH_CTRL_US);
        set_port(l, PORT_ENG_TO_FCS, "eng_to_fcs", AZOS_PORT_SAMPLING, PART_ENGINE, PART_FCS,
                 sizeof(msg_eng_to_fcs_t), 0u, LNP_REFRESH_CTRL_US);
        set_port(l, PORT_FCS_STATUS, "fcs_status", AZOS_PORT_SAMPLING, PART_FCS, PART_HEALTH,
                 sizeof(msg_fcs_status_t), 0u, LNP_REFRESH_STATUS_US);
        set_port(l, PORT_ENG_STATUS, "eng_status", AZOS_PORT_SAMPLING, PART_ENGINE, PART_HEALTH,
                 sizeof(msg_eng_status_t), 0u, LNP_REFRESH_STATUS_US);
        set_port(l, PORT_HEALTH_TO_FCS, "health_to_fcs", AZOS_PORT_SAMPLING, PART_HEALTH, PART_FCS,
                 sizeof(msg_health_to_fcs_t), 0u, LNP_REFRESH_STATUS_US);
        set_port(l, PORT_HEALTH_TO_ENG, "health_to_eng", AZOS_PORT_SAMPLING, PART_HEALTH, PART_ENGINE,
                 sizeof(msg_health_to_eng_t), 0u, LNP_REFRESH_STATUS_US);
        set_port(l, PORT_TLM_FCS, "tlm_fcs", AZOS_PORT_SAMPLING, PART_FCS, PART_IO,
                 sizeof(msg_tlm_fcs_t), 0u, LNP_REFRESH_STATUS_US);
        set_port(l, PORT_TLM_ENG, "tlm_eng", AZOS_PORT_SAMPLING, PART_ENGINE, PART_IO,
                 sizeof(msg_tlm_eng_t), 0u, LNP_REFRESH_STATUS_US);
        set_port(l, PORT_TLM_HEALTH, "tlm_health", AZOS_PORT_SAMPLING, PART_HEALTH, PART_IO,
                 sizeof(msg_tlm_health_t), 0u, LNP_REFRESH_TLM_HEALTH_US);
        set_port(l, PORT_MAINT_REQ, "maint_req", AZOS_PORT_QUEUING, PART_IO, PART_HEALTH,
                 sizeof(msg_maint_line_t), LNP_MAINT_REQ_DEPTH, 0u);
        set_port(l, PORT_MAINT_RSP, "maint_rsp", AZOS_PORT_QUEUING, PART_HEALTH, PART_IO,
                 sizeof(msg_maint_line_t), LNP_MAINT_RSP_DEPTH, 0u);

        l->slack[0] = (azos_slack_cfg_t){ "health_slack", PART_HEALTH, fcs_slack_health, l };

        l->cfg.partitions = l->parts;
        l->cfg.n_partitions = PART_COUNT;
        l->cfg.processes = l->procs;
        l->cfg.n_processes = PROC_COUNT;
        l->cfg.slack = l->slack;
        l->cfg.n_slack = 1u;
        l->cfg.ports = l->ports;
        l->cfg.n_ports = PORT_COUNT;
        l->cfg.module_hm = k_module_hm;
        l->cfg.hm_callback = NULL;
        l->cfg.hm_arg = NULL;

        set_region(l, PART_FCS, "p0", &l->p0, (azos_u32)sizeof(l->p0));
        set_region(l, PART_ENGINE, "p1", &l->p1, (azos_u32)sizeof(l->p1));
        set_region(l, PART_HEALTH, "p2", &l->p2, (azos_u32)sizeof(l->p2));
        set_region(l, PART_IO, "p3", &l->p3, (azos_u32)sizeof(l->p3));
        l->cfg.format = AZOS_CONFIG_FORMAT;
        l->cfg.ident = "AZOS-FCS-CFG " FCS_VERSION;
        l->cfg.schedules = k_schedules;
        l->cfg.n_schedules = SCHED_COUNT;
        l->cfg.initial_schedule = SCHED_FLIGHT;
        l->cfg.schedule_authority = (azos_u16)(1u << PART_HEALTH);
        l->cfg.regions = l->regions;
        l->cfg.n_regions = PART_COUNT;
        l->cfg.cbit = AZOS_CBIT_MASK_ALL;
        l->cfg.module_id = l->lane;
        l->cfg.fault_authority = (azos_u16)(1u << PART_HEALTH);
        l->cfg.faults = fcs_fault_catalogue(&l->cfg.n_faults);

        st = azos_init(os, &l->cfg, port);
    }
    return st;
}

/** Crew-alerting messages, indexed by fcs_cas_t. */
static const fcs_cas_def_t k_cas[CAS_COUNT] = {
    { "ENG 1 FAIL", CAS_WARNING },        { "ENG 2 FAIL", CAS_WARNING },
    { "ROTOR LOW", CAS_WARNING },         { "ROTOR HIGH", CAS_WARNING },
    { "FCS DIRECT", CAS_WARNING },        { "DUAL ENG OUT", CAS_WARNING },
    { "FCS DEGRADED", CAS_CAUTION },      { "FCC LANE A", CAS_CAUTION },
    { "FCC LANE B", CAS_CAUTION },        { "FCC LANE C", CAS_CAUTION },
    { "HYD 1 PRESS", CAS_CAUTION },       { "HYD 2 PRESS", CAS_CAUTION },
    { "OEI", CAS_CAUTION },               { "ENG 1 TOT HIGH", CAS_CAUTION },
    { "ENG 2 TOT HIGH", CAS_CAUTION },    { "ENG 1 OVERTORQUE", CAS_CAUTION },
    { "ENG 2 OVERTORQUE", CAS_CAUTION },  { "ACTUATOR", CAS_CAUTION },
    { "AHRS FAIL", CAS_CAUTION },         { "IMU FAIL", CAS_CAUTION },
    { "ENG 1 START ABORT", CAS_CAUTION }, { "ENG 2 START ABORT", CAS_CAUTION },
    { "FCC POWER", CAS_CAUTION },         { "GNSS FAIL", CAS_ADVISORY },
    { "RADALT FAIL", CAS_ADVISORY },      { "AIR DATA FAIL", CAS_ADVISORY },
    { "SENSOR DEGRADED", CAS_ADVISORY },  { "MAINT MODE", CAS_ADVISORY },
    { "IBIT IN PROGRESS", CAS_ADVISORY }, { "ENG 1 STARTING", CAS_ADVISORY },
    { "ENG 2 STARTING", CAS_ADVISORY },   { "AP DISCONNECT", CAS_ADVISORY },
    { "FCC FAULT LOGGED", CAS_ADVISORY }, { "ENG 1 RELIGHT", CAS_ADVISORY },
    { "ENG 2 RELIGHT", CAS_ADVISORY },
    { "ENG 1 OIL PRESS", CAS_WARNING },   { "ENG 2 OIL PRESS", CAS_WARNING },
    { "MGB OIL PRESS", CAS_WARNING },     { "MGB OIL TEMP", CAS_WARNING },
    { "ENG 1 OVERSPEED", CAS_WARNING },   { "ENG 2 OVERSPEED", CAS_WARNING },
    { "ENG 1 OIL TEMP", CAS_CAUTION },    { "ENG 2 OIL TEMP", CAS_CAUTION },
    { "ENG 1 CHIP", CAS_CAUTION },        { "ENG 2 CHIP", CAS_CAUTION },
    { "MGB CHIP", CAS_CAUTION },          { "TGB CHIP", CAS_CAUTION },
    { "TGB OIL TEMP", CAS_CAUTION },      { "FUEL LOW", CAS_CAUTION },
    { "FUEL 1 PRESS", CAS_CAUTION },      { "FUEL 2 PRESS", CAS_CAUTION },
    { "FUEL 1 FILTER", CAS_CAUTION },     { "FUEL 2 FILTER", CAS_CAUTION },
    { "FUEL 1 PUMP", CAS_CAUTION },       { "FUEL 2 PUMP", CAS_CAUTION },
    { "XFER PUMP", CAS_CAUTION },         { "FUEL LEAK", CAS_CAUTION },
    { "VIBRATION", CAS_CAUTION },
    { "ACT FWD FAIL", CAS_WARNING },      { "ACT LEFT FAIL", CAS_WARNING },
    { "ACT RIGHT FAIL", CAS_WARNING },    { "ACT TAIL FAIL", CAS_WARNING },
    { "ACT FWD DEGRADED", CAS_CAUTION },  { "ACT LEFT DEGRADED", CAS_CAUTION },
    { "ACT RIGHT DEGRADED", CAS_CAUTION }, { "ACT TAIL DEGRADED", CAS_CAUTION },
    { "FMS DISAGREE", CAS_CAUTION },      { "OBSTACLE", CAS_CAUTION },
    { "FMS NO PATH", CAS_CAUTION },       { "FCS GND SPEED", CAS_ADVISORY },
    { "GEN 1 DISCON", CAS_CAUTION },      { "GEN 2 DISCON", CAS_CAUTION },
    { "DC BUS 1 OFF", CAS_CAUTION },      { "DC BUS 2 OFF", CAS_CAUTION },
    { "ESS BUS OFF", CAS_CAUTION },       { "BATT ONLY", CAS_WARNING },
    { "BATT LOW", CAS_WARNING },          { "BATT DISCON", CAS_CAUTION },
    { "BATT DISCH", CAS_CAUTION },        { "BUS TIE OPEN", CAS_ADVISORY },
    { "BELOW MSA", CAS_CAUTION },
    { "TAIL ROTOR", CAS_WARNING },        { "HOVER UNAVAIL", CAS_ADVISORY },
    { "AUTOROT LAND", CAS_CAUTION },
    { "BACKUP FCS", CAS_WARNING },        { "BACKUP FCS FAIL", CAS_CAUTION },
    { "BACKUP FCS DEGR", CAS_ADVISORY },
    { "DEST FUEL LOW", CAS_CAUTION },
    { "OBSTACLE AHEAD", CAS_CAUTION },    { "VISION FAIL", CAS_CAUTION },
    { "MON TRIP", CAS_CAUTION },          { "MON FAIL", CAS_CAUTION },
    { "FMS GA STRAIGHT", CAS_CAUTION },
    { "HEIGHT INVALID", CAS_CAUTION },
    { "LIDAR FAIL", CAS_CAUTION },
    { "ENG 1 FUEL REV", CAS_CAUTION },    { "ENG 2 FUEL REV", CAS_CAUTION },
    { "ENG 1 REV FAIL", CAS_CAUTION },    { "ENG 2 REV FAIL", CAS_CAUTION },
    { "ENG 1 ECU", CAS_CAUTION },         { "ENG 2 ECU", CAS_CAUTION },
    { "ENG 1 REV UNTESTED", CAS_ADVISORY }, { "ENG 2 REV UNTESTED", CAS_ADVISORY }
};

/**
 * @brief Crew-alerting message table.
 *
 * @llr LLR-FCS-CAS-001 fcs_cas_table shall return the table of CAS_COUNT message texts and
 *      levels indexed by fcs_cas_t.
 * @llr LLR-FCS-CAS-602 The table shall hold ACT FWD, LEFT, RIGHT and TAIL FAIL as warnings and
 *      ACT FWD, LEFT, RIGHT and TAIL DEGRADED as cautions, in actuator order.
 * @llr LLR-FCS-CAS-801 The table shall hold GEN 1 DISCON, GEN 2 DISCON, DC BUS 1 OFF, DC BUS 2 OFF,
 *      ESS BUS OFF, BATT DISCON and BATT DISCH as cautions, BATT ONLY and BATT LOW as warnings
 *      and BUS TIE OPEN as an advisory.
 * @llr LLR-FCS-CAS-811 The table shall hold BACKUP FCS as a warning and BACKUP FCS FAIL as a caution.
 * @llr LLR-FCS-CAS-813 The table shall hold BACKUP FCS DEGR as an advisory.
 * @llr LLR-FCS-CAS-841 The table shall hold MON TRIP and MON FAIL as cautions.
 * @llr LLR-FCS-CAS-353 The table shall hold HEIGHT INVALID as a caution.
 * @llr LLR-FCS-CAS-851 The table shall hold ENG 1 and ENG 2 FUEL REV, REV FAIL and ECU as cautions
 *      and ENG 1 and ENG 2 REV UNTESTED as advisories, in engine order.
 * @trace HLR-FCS-072, HLR-FCS-180, HLR-FCS-181, HLR-FCS-277, HLR-FCS-279, HLR-FCS-280, HLR-FCS-330, HLR-FCS-331,
 *        HLR-FCS-352, HLR-FCS-402, HLR-FCS-403, HLR-FCS-404, HLR-FCS-405, HLR-FCS-450
 */
const fcs_cas_def_t *fcs_cas_table(void)
{
    return k_cas;
}

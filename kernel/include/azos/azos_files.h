/**
 * @file azos_files.h
 * @brief Central table of source files, for the file field of fault records.
 *
 * Every airborne C file that records faults declares its identity once, after its includes:
 *
 * @code
 * #define AZOS_FILE_ID AZOS_FILE_FCS_ENGINE
 * @endcode
 *
 * AZOS_FAULT() then records that identity with the function and line of the call, and
 * azos_file_name() gives the path back. A new file gets the next free number of its range:
 *
 * | Range         | Component                    |
 * |---------------|------------------------------|
 * | 0x0001-0x001F | kernel (`kernel/src`)        |
 * | 0x0020-0x002F | processor ports (`ports/`)   |
 * | 0x0030-0x003F | HAL (`hal/`)                 |
 * | 0x0040-0x007F | flight software (`apps/fcs`) |
 * | 0x0080-0x008F | verification (`tests/`)      |
 * | 0x0090-0x009F | vision computer (`apps/vision`) |
 *
 * The list is an X-macro: each entry is X(name, id, path). It is expanded into an enumeration
 * here and into the name table in azos_faults.c, so the two cannot disagree.
 */
#ifndef AZOS_FILES_H
#define AZOS_FILES_H

#include "azos/azos_types.h"

/** Source files: X(enumeration name, file ID, path from the repository root). */
#define AZOS_FILE_TABLE(X)                                                \
    X(AZOS_FILE_UNKNOWN, 0x0000u, "?")                                     \
    X(AZOS_FILE_KERNEL_CORE, 0x0001u, "kernel/src/azos_core.c")            \
    X(AZOS_FILE_KERNEL_HM, 0x0002u, "kernel/src/azos_hm.c")                \
    X(AZOS_FILE_KERNEL_INTEGRITY, 0x0003u, "kernel/src/azos_integrity.c")  \
    X(AZOS_FILE_KERNEL_PARTITION, 0x0004u, "kernel/src/azos_partition.c")  \
    X(AZOS_FILE_KERNEL_PORTS, 0x0005u, "kernel/src/azos_ports.c")          \
    X(AZOS_FILE_KERNEL_SCHEDULE, 0x0006u, "kernel/src/azos_schedule.c")    \
    X(AZOS_FILE_KERNEL_MEMORY, 0x0007u, "kernel/src/azos_memory.c")        \
    X(AZOS_FILE_KERNEL_FAULTS, 0x0008u, "kernel/src/azos_faults.c")        \
    X(AZOS_FILE_KERNEL_CBIT, 0x0009u, "kernel/src/azos_cbit.c")            \
    X(AZOS_FILE_PORT_HOST, 0x0020u, "ports/host/azos_port_host.c")         \
    X(AZOS_FILE_HAL_SITL, 0x0030u, "hal/sitl/hal_sitl.c")                  \
    X(AZOS_FILE_FCS_BIT, 0x0040u, "apps/fcs/src/fcs_bit.c")                \
    X(AZOS_FILE_FCS_CONTROL, 0x0041u, "apps/fcs/src/fcs_control.c")        \
    X(AZOS_FILE_FCS_ENGINE, 0x0042u, "apps/fcs/src/fcs_engine.c")          \
    X(AZOS_FILE_FCS_GUIDANCE, 0x0043u, "apps/fcs/src/fcs_guidance.c")      \
    X(AZOS_FILE_FCS_HEALTH, 0x0044u, "apps/fcs/src/fcs_health.c")          \
    X(AZOS_FILE_FCS_IO, 0x0045u, "apps/fcs/src/fcs_io.c")                  \
    X(AZOS_FILE_FCS_LANE, 0x0046u, "apps/fcs/src/fcs_lane.c")              \
    X(AZOS_FILE_FCS_MAINT, 0x0047u, "apps/fcs/src/fcs_maint.c")            \
    X(AZOS_FILE_FCS_MODES, 0x0048u, "apps/fcs/src/fcs_modes.c")            \
    X(AZOS_FILE_FCS_NAV, 0x0049u, "apps/fcs/src/fcs_nav.c")                \
    X(AZOS_FILE_FCS_P0_IO, 0x004Au, "apps/fcs/src/fcs_p0_io.c")            \
    X(AZOS_FILE_FCS_UTIL, 0x004Bu, "apps/fcs/src/fcs_util.c")              \
    X(AZOS_FILE_FCS_VOTE, 0x004Cu, "apps/fcs/src/fcs_vote.c")              \
    X(AZOS_FILE_FCS_ACT, 0x004Du, "apps/fcs/src/fcs_act.c")                \
    X(AZOS_FILE_FCS_ACT_HEALTH, 0x004Eu, "apps/fcs/src/fcs_act_health.c")  \
    X(AZOS_FILE_FCS_CCDL, 0x004Fu, "apps/fcs/src/fcs_ccdl.c")              \
    X(AZOS_FILE_FCS_COND, 0x0050u, "apps/fcs/src/fcs_cond.c")              \
    X(AZOS_FILE_FCS_CUE, 0x0051u, "apps/fcs/src/fcs_cue.c")                \
    X(AZOS_FILE_FCS_DRIVETRAIN, 0x0052u, "apps/fcs/src/fcs_drivetrain.c")  \
    X(AZOS_FILE_FCS_FMS, 0x0053u, "apps/fcs/src/fcs_fms.c")                \
    X(AZOS_FILE_FCS_SER, 0x0054u, "apps/fcs/src/fcs_ser.c")                \
    X(AZOS_FILE_FCS_ELEC, 0x0058u, "apps/fcs/src/fcs_elec.c")              \
    X(AZOS_FILE_FCS_TAIL, 0x005Au, "apps/fcs/src/fcs_tail.c")              \
    X(AZOS_FILE_FCS_CLAW_A, 0x0060u, "apps/fcs/lanes/claw_a.c")            \
    X(AZOS_FILE_FCS_CLAW_B, 0x0061u, "apps/fcs/lanes/claw_b.c")            \
    X(AZOS_FILE_FCS_CLAW_C, 0x0062u, "apps/fcs/lanes/claw_c.c")            \
    X(AZOS_FILE_TEST_AZOS_OS, 0x0080u, "tests/unit/test_azos_os.c")        \
    X(AZOS_FILE_TEST_FCS_FAULTS, 0x0081u, "tests/unit/test_fcs_faults.c")      X(AZOS_FILE_VIS_APP, 0x0090u, "apps/vision/src/vis_app.c")

/** Expand a file table entry into an enumeration constant. */
#define AZOS_FILE_ENUM(name, id, path) name = (id),
/** Expand a file table entry into an azos_file_def_t initialiser. */
#define AZOS_FILE_ROW(name, id, path) { (id), (path) },

/** One entry of the file table. */
typedef struct {
    azos_u16 id;            /**< File ID. */
    const azos_char *path;  /**< Path from the repository root. */
} azos_file_def_t;

/** File identities. */
enum { AZOS_FILE_TABLE(AZOS_FILE_ENUM) AZOS_FILE_END_ };

#endif /* AZOS_FILES_H */

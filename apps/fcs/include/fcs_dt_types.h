/**
 * @file fcs_dt_types.h
 * @brief Drive-train, engine-oil and fuel monitoring: detections and the data partition P1
 *        publishes to P0 (fuel state), P2 (detections) and P3 (telemetry). Requirements:
 *        HLR-FCS-150 to HLR-FCS-169.
 */
#ifndef FCS_DT_TYPES_H
#define FCS_DT_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "hal.h"

/** Per-engine detections: bit numbers of fcs_dt_status_t::eng. Each has its own fault code. */
typedef enum {
    DTE_OIL_PRESS = 0, /**< Engine oil pressure low while running. */
    DTE_OIL_TEMP,      /**< Engine oil temperature high. */
    DTE_CHIP,          /**< Engine chip detector bridged. */
    DTE_N2_HIGH,       /**< N2 above the overspeed alert limit. */
    DTE_OSP_TRIP,      /**< N2 overspeed trip: the engine was shut down. */
    DTE_FREEWHEEL,     /**< N2 above the rotor speed while running: freewheel slipping. */
    DTE_FUEL_PRESS,    /**< Engine-inlet fuel pressure low while running. */
    DTE_FUEL_FILTER,   /**< Fuel filter impending bypass. */
    DTE_FUEL_PUMP,     /**< Supply-tank boost pump of this side not delivering. */
    DTE_XFER_PUMP,     /**< Transfer pump of this side not delivering with fuel in the main tank. */
    DTE_LOW_LEVEL,     /**< Supply-tank low-level switch of this side closed. */
    DTE_SENS_INVALID,  /**< Engine monitoring sensors reported invalid. */
    DTE_SENS_RANGE,    /**< Engine monitoring reading out of range. */
    DTE_COUNT
} fcs_dt_eng_det_t;

/** Aircraft detections: bit numbers of fcs_dt_status_t::sys. Each has its own fault code. */
typedef enum {
    DTS_MGB_OIL_PRESS = 0, /**< Main gearbox oil pressure low with the rotor driven. */
    DTS_MGB_OIL_TEMP,      /**< Main gearbox oil temperature high. */
    DTS_MGB_CHIP,          /**< Main gearbox chip detector bridged. */
    DTS_TGB_CHIP,          /**< Tail gearbox chip detector bridged. */
    DTS_TGB_OIL_TEMP,      /**< Tail gearbox oil temperature high. */
    DTS_VIB_1R,            /**< Main rotor once-per-revolution vibration high. */
    DTS_VIB_NR,            /**< Main rotor blade-passage vibration high. */
    DTS_VIB_TR,            /**< Tail drive shaft vibration high. */
    DTS_FUEL_LOW,          /**< Fuel on board below the low-fuel quantity. */
    DTS_FUEL_LEAK,         /**< Fuel on board falling faster than the engines burn it. */
    DTS_DT_SENS_INVALID,   /**< Transmission sensors reported invalid. */
    DTS_DT_SENS_RANGE,     /**< Transmission reading out of range. */
    DTS_FUEL_SENS_INVALID, /**< Fuel system sensors reported invalid. */
    DTS_FUEL_SENS_RANGE,   /**< Fuel quantity reading out of range. */
    DTS_COUNT
} fcs_dt_sys_det_t;

/** Fuel state for the displays and the flight management (P1 to P0, P2 and P3). */
typedef struct {
    float qty_kg;         /**< Fuel on board, kg (sum of the tanks, filtered). */
    float burn_kgh;       /**< Fuel flow of both engines, kg/h (filtered). */
    float endurance_min;  /**< Usable fuel at the present burn, min (0 when not computed). */
    bool valid;           /**< Quantity valid. */
    bool endurance_ok;    /**< Endurance computed: quantity and flows valid, burn above the minimum. */
    bool low;             /**< FUEL LOW: quantity low or a supply-tank low-level switch closed. */
    uint8_t pad;          /**< Alignment. */
} fcs_fuel_state_t;

/** Drive-train monitoring result (P1 to P2). */
typedef struct {
    uint16_t eng[HAL_ENGINES];  /**< Confirmed detections per engine, bits (1 << DTE_*). */
    uint16_t sys;               /**< Confirmed aircraft detections, bits (1 << DTS_*). */
    uint16_t pad;               /**< Alignment. */
    fcs_fuel_state_t fuel;      /**< Fuel state. */
} fcs_dt_status_t;

/** Discrete bits of fcs_dt_tlm_t::discretes. */
enum {
    DTD_CHIP_ENG1 = 1u << 0,  /**< Engine 1 chip detector. */
    DTD_CHIP_ENG2 = 1u << 1,  /**< Engine 2 chip detector. */
    DTD_CHIP_MGB = 1u << 2,   /**< Main gearbox chip detector. */
    DTD_CHIP_TGB = 1u << 3,   /**< Tail gearbox chip detector. */
    DTD_BYPASS1 = 1u << 4,    /**< Engine 1 fuel filter impending bypass. */
    DTD_BYPASS2 = 1u << 5,    /**< Engine 2 fuel filter impending bypass. */
    DTD_BOOST1 = 1u << 6,     /**< Boost pump 1 delivering. */
    DTD_BOOST2 = 1u << 7,     /**< Boost pump 2 delivering. */
    DTD_XFER1 = 1u << 8,      /**< Transfer pump 1 delivering. */
    DTD_XFER2 = 1u << 9,      /**< Transfer pump 2 delivering. */
    DTD_LOW1 = 1u << 10,      /**< Supply tank 1 low-level switch. */
    DTD_LOW2 = 1u << 11       /**< Supply tank 2 low-level switch. */
};

/** Drive-train and fuel telemetry (P1 to P3): the last valid readings; the sensor detections
    (DTE_SENS_*, DTS_*_SENS_*) tell when they are not valid. */
typedef struct {
    float n2[HAL_ENGINES];          /**< Power-turbine speed, %. */
    float fuel_flow[HAL_ENGINES];   /**< Fuel flow, kg/h. */
    float fuel_press[HAL_ENGINES];  /**< Engine-inlet fuel pressure, bar. */
    float oil_press[HAL_ENGINES];   /**< Engine oil pressure (voted), bar. */
    float oil_temp[HAL_ENGINES];    /**< Engine oil temperature, deg C. */
    float mgb_press;                /**< Main gearbox oil pressure, bar. */
    float mgb_temp;                 /**< Main gearbox oil temperature, deg C. */
    float tgb_temp;                 /**< Tail gearbox oil temperature, deg C. */
    float mgb_tq;                   /**< Main gearbox torque, %. */
    float vib[3];                   /**< Vibration 1/rev, 4/rev and tail shaft, in/s. */
    float qty[HAL_FUEL_TANKS];      /**< Fuel per tank (HAL_TANK_*), kg. */
    uint16_t discretes;             /**< Bits DTD_*. */
    uint16_t pad;                   /**< Alignment. */
    fcs_dt_status_t st;             /**< Detections and fuel state. */
} fcs_dt_tlm_t;

/** Drive-train monitoring state of partition P1. */
typedef struct {
    hal_engine_mon_t mon[HAL_ENGINES];        /**< Engine monitoring sensors, last valid reading. */
    bool mon_ok[HAL_ENGINES];                 /**< Engine monitoring read valid this frame. */
    hal_drivetrain_t dt;                      /**< Transmission sensors, last valid reading. */
    bool dt_ok;                               /**< Transmission read valid this frame. */
    hal_fuel_t fuel;                          /**< Fuel sensors, last valid reading. */
    bool fuel_ok;                             /**< Fuel read valid this frame. */
    uint16_t eng_cnt[HAL_ENGINES][DTE_COUNT]; /**< Persistence counters, half-rate frames. */
    uint16_t sys_cnt[DTS_COUNT];              /**< Persistence counters, half-rate frames. */
    uint16_t osp_cnt[HAL_ENGINES];            /**< Overspeed persistence, full-rate frames. */
    bool osp_trip[HAL_ENGINES];               /**< Overspeed trip latched until the engine is OFF. */
    float qty_f;                              /**< Filtered fuel on board, kg. */
    float burn_f;                             /**< Filtered fuel flow of both engines, kg/h. */
    bool fuel_init;                           /**< Quantity filter holds a value. */
    bool burn_init;                           /**< Burn filter holds a value. */
    float leak_q0;                            /**< Filtered fuel at the start of the leak window, kg. */
    float leak_burn;                          /**< Fuel measured burned in the window, kg. */
    float leak_t;                             /**< Time into the window, s. */
    uint8_t leak_n;                           /**< Windows in a row with an excess loss. */
    fcs_dt_status_t st;                       /**< Latest result. */
} fcs_dt_t;

/** Engine context of the monitors, from the engine control of P1. */
typedef struct {
    bool running[HAL_ENGINES];   /**< Engine in IDLE, FLY or OEI. */
    float n1[HAL_ENGINES];       /**< Voted N1, %. */
    float oil_press[HAL_ENGINES];/**< Voted engine oil pressure, bar. */
    bool eng_ok[HAL_ENGINES];    /**< Voted engine data valid. */
    float nr;                    /**< Rotor speed, %. */
    bool nr_ok;                  /**< Rotor speed valid. */
} fcs_dt_ctx_t;

#endif /* FCS_DT_TYPES_H */

/*
 * can_params.h
 *
 * Shared CAN parameter protocol definitions for Master (slave_driver)
 * and Slave (foc_lib) runtime configuration over Classic CAN (8-byte frames).
 */

#ifndef INC_CAN_PARAMS_H_
#define INC_CAN_PARAMS_H_

#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    CAN_PARAM_FLOAT  = 0,
    CAN_PARAM_UINT32 = 1,
    CAN_PARAM_BOOL   = 2
} CAN_ParamType_t;

typedef enum
{
    CAN_PARAM_OK               = 0,
    CAN_PARAM_ERR_INVALID_ID   = 1,
    CAN_PARAM_ERR_NOT_IDLE     = 2,
    CAN_PARAM_ERR_OUT_OF_RANGE = 3,
    CAN_PARAM_ERR_TYPE         = 4,
    CAN_PARAM_ERR_HW           = 5,
    CAN_PARAM_ERR_TIMEOUT      = 6
} CAN_ParamStatus_t;

typedef enum
{
    CAN_CONFIG_CMD_APPLY         = 1,
    CAN_CONFIG_CMD_LOAD_DEFAULTS = 2,
    CAN_CONFIG_CMD_SAVE_FLASH    = 3 // Reserved for future NVM support
} CAN_ConfigCmd_t;

#define CAN_PARAM_FLAG_NONE  0x00U
#define CAN_PARAM_FLAG_APPLY 0x01U

/**
 * @brief Parameter IDs matching ControllerConfig_t in foc_lib.
 */
typedef enum
{
    /* Motor & Encoder (0x0100..) */
    CAN_PARAM_ENCODER_TYPE          = 0x0100, // u32: 0=AS5048A_ABSOLUTE, 1=INCREMENTAL
    CAN_PARAM_MOTOR_POLE_PAIRS      = 0x0101, // u32
    CAN_PARAM_MOTOR_KT              = 0x0102, // float [Nm/A]
    CAN_PARAM_MOTOR_KV              = 0x0103, // float [RPM/V]
    CAN_PARAM_MOTOR_ALIGN_VOLTAGE   = 0x0104, // float [V]

    /* Control Gains (0x0200..) */
    CAN_PARAM_GAIN_KP_ID            = 0x0200, // float
    CAN_PARAM_GAIN_KI_ID            = 0x0201, // float
    CAN_PARAM_GAIN_KP_IQ            = 0x0202, // float
    CAN_PARAM_GAIN_KI_IQ            = 0x0203, // float
    CAN_PARAM_GAIN_KP_SPEED         = 0x0204, // float
    CAN_PARAM_GAIN_KI_SPEED         = 0x0205, // float
    CAN_PARAM_GAIN_KP_POS           = 0x0206, // float
    CAN_PARAM_GAIN_KI_POS           = 0x0207, // float
    CAN_PARAM_GAIN_POS_LIMIT_RAD_S  = 0x0208, // float [rad/s]
    CAN_PARAM_GAIN_KP_FW            = 0x0209, // float
    CAN_PARAM_GAIN_KI_FW            = 0x020A, // float
    CAN_PARAM_GAIN_LIMIT_FW         = 0x020B, // float

    /* Limits (0x0300..) */
    CAN_PARAM_LIMIT_VOLTAGE_SUPPLY  = 0x0300, // float [V]
    CAN_PARAM_LIMIT_OVERVOLTAGE     = 0x0301, // float [V] (0 = auto)
    CAN_PARAM_LIMIT_UNDERVOLTAGE    = 0x0302, // float [V] (0 = auto)
    CAN_PARAM_LIMIT_CURRENT_A       = 0x0303, // float [A]
    CAN_PARAM_LIMIT_SPEED_RPM       = 0x0304, // float [RPM] (0 = auto)
    CAN_PARAM_LIMIT_MOTOR_MAX_TEMP  = 0x0305, // float [degC]
    CAN_PARAM_LIMIT_MOSFET_MAX_TEMP = 0x0306, // float [degC]

    /* Brake Chopper (0x0400..) */
    CAN_PARAM_BRAKE_ENABLED         = 0x0400, // bool
    CAN_PARAM_BRAKE_DUTY_MAX        = 0x0401, // float [0..1]
    CAN_PARAM_BRAKE_V_ON            = 0x0402, // float [V]
    CAN_PARAM_BRAKE_V_TARGET        = 0x0403, // float [V]
    CAN_PARAM_BRAKE_V_OFF           = 0x0404, // float [V]
    CAN_PARAM_BRAKE_TEMP_MAX_TRIP   = 0x0405, // float [degC]
    CAN_PARAM_BRAKE_TEMP_HYST       = 0x0406, // float [degC]
    CAN_PARAM_BRAKE_KP              = 0x0407, // float
    CAN_PARAM_BRAKE_KI              = 0x0408, // float
    CAN_PARAM_BRAKE_R_OHM           = 0x0409, // float [Ohm]

    /* DRV8353 Driver (0x0500..) */
    CAN_PARAM_DRV_CSA_GAIN          = 0x0500, // u32 (DRV8353_CSA_Gain_t: 0..3)
    CAN_PARAM_DRV_IDRIVEP_HS        = 0x0501, // u32 (DRV8353_IDRIVEP_t: 1..15)
    CAN_PARAM_DRV_IDRIVEN_HS        = 0x0502, // u32 (DRV8353_IDRIVEN_t: 1..15)
    CAN_PARAM_DRV_IDRIVEP_LS        = 0x0503, // u32 (DRV8353_IDRIVEP_t: 1..15)
    CAN_PARAM_DRV_IDRIVEN_LS        = 0x0504, // u32 (DRV8353_IDRIVEN_t: 1..15)
    CAN_PARAM_DRV_DRIVE_TIME        = 0x0505, // u32 (DRV8353_DriveTime_t: 0..3)
    CAN_PARAM_DRV_DEAD_TIME         = 0x0506, // u32 (DRV8353_DeadTime_t: 0..3)
    CAN_PARAM_DRV_OCP_LEVEL         = 0x0507, // u32 (DRV8353_VDS_OCP_t: 0..15)
    CAN_PARAM_DRV_OCP_MODE          = 0x0508, // u32 (DRV8353_OCP_Mode_t: 0..3)
    CAN_PARAM_DRV_OCP_DEG           = 0x0509, // u32 (DRV8353_OCP_Deg_t: 0..3)
} CAN_ParamId_t;

/**
 * @brief Portable profile struct for uploading a full node configuration
 *        from Master (slave_driver) without depending on foc_lib headers.
 */
typedef struct
{
    uint32_t encoder_type;
    uint32_t pole_pairs;
    float    torque_constant_kt;
    float    velocity_constant_kv;
    float    align_voltage;

    float kp_id;
    float ki_id;
    float kp_iq;
    float ki_iq;
    float kp_speed;
    float ki_speed;
    float kp_pos;
    float ki_pos;
    float pos_limit_rad_s;
    float kp_fw;
    float ki_fw;
    float limit_fw;

    float voltage_supply;
    float overvoltage_threshold;
    float undervoltage_threshold;
    float current_limit_A;
    float speed_limit_rpm;
    float motor_max_temp_c;
    float mosfet_max_temp_c;

    bool  brake_enabled;
    float brake_duty_max;
    float brake_v_on;
    float brake_v_target;
    float brake_v_off;
    float brake_temp_max_trip;
    float brake_temp_hyst;
    float brake_kp;
    float brake_ki;
    float brake_r_ohm;

    uint32_t drv_csa_gain;
    uint32_t drv_idrivep_hs;
    uint32_t drv_idriven_hs;
    uint32_t drv_idrivep_ls;
    uint32_t drv_idriven_ls;
    uint32_t drv_drive_time;
    uint32_t drv_dead_time;
    uint32_t drv_ocp_level;
    uint32_t drv_ocp_mode;
    uint32_t drv_ocp_deg;
} CAN_SlaveProfile_t;

#endif /* INC_CAN_PARAMS_H_ */

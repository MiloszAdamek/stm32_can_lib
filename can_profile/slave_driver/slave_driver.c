// slave_driver.c

#if defined(DEVICE_IS_MASTER)

#include "slave_driver.h"
#include "can_wrapper.h"
#include "can_interface.h"
#include "main.h"
#include <stdio.h>
#include <string.h>
#include <stdbool.h>

// =================================================================================
// ===           				KONFIGURACJA 								     ===
// =================================================================================
const uint8_t SLAVE_NODE_IDS[NUM_SLAVES] = {
    [FLYWHEEL] = 1, // Koło zamachowe ma CAN ID 1
    // [MOTOR_LEFT]  = 2,
    // [MOTOR_RIGHT] = 3,
    [DRIVE_WHEEL] = 2};
// =================================================================================

// Przechowuje stan Slave'ów
static volatile SlaveState_t g_slave_states[NUM_SLAVES];

extern TaskHandle_t task_slave_monitor_handle;

// Synchronizacja odpowiedzi na DRV_SET_PARAM / DRV_GET_PARAM / DRV_CONFIG_CMD
typedef struct
{
    uint8_t  node_id;
    uint16_t param_id;
    uint8_t  status;
    uint8_t  value_type;
    uint8_t  value[4];
    bool     valid;
} ParamResponse_t;

static volatile ParamResponse_t g_param_resp = {0};
static volatile TaskHandle_t g_param_wait_task = NULL;
static volatile uint8_t g_param_expected_node = 0;
static volatile uint16_t g_param_expected_id = 0;

// Callback do odbioru ramek od Slave'ów
static void internal_rx_callback(const CAN_Wrapper_RxHeader_t *pHeader, const uint8_t *pData)
{
    uint32_t node_id = pHeader->Identifier >> 5;
    uint32_t cmd_id = pHeader->Identifier & 0x1F;

    for (int role = 0; role < NUM_SLAVES; role++)
    {
        if (SLAVE_NODE_IDS[role] == node_id)
        {
            switch (cmd_id)
            {
            case ODRIVE_HEARTBEAT_MESSAGE:
                memcpy((void *)&g_slave_states[role].axis_state, &pData[0], sizeof(uint16_t));
                memcpy((void *)&g_slave_states[role].axis_error, &pData[2], sizeof(uint16_t));
                memcpy((void *)&g_slave_states[role].occurred_faults, &pData[4], sizeof(uint16_t));
                memcpy((void *)&g_slave_states[role].motor_power_watt, &pData[6], sizeof(uint16_t));
                g_slave_states[role].last_heartbeat_tick = HAL_GetTick();

                // printf("CAN RX, Node ID: %d Heartbeat - State: %u, Error: 0x%X, Occurred fault: 0x%X, Motor Power: %u W\r\n",
                //     (int)node_id,
                //     g_slave_states[role].axis_state,
                //     g_slave_states[role].axis_error,
                //     g_slave_states[role].occurred_faults,
                //     g_slave_states[role].motor_power_watt);

                // Powiadom zadanie, że otrzymano nowy heartbeat do sprawdzenia
                if (task_slave_monitor_handle != NULL)
                {
                    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                    vTaskNotifyGiveFromISR(task_slave_monitor_handle, &xHigherPriorityTaskWoken);
                    portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // Jeśli zadanie monitorujące ma wyższy priorytet, przełącz kontekst
                }

                break;
            case ODRIVE_GET_ENCODER_ESTIMATES:
                memcpy((void *)&g_slave_states[role].pos_estimate, &pData[0], sizeof(float)); // Odczyt pozycji w Rev
                memcpy((void *)&g_slave_states[role].vel_estimate, &pData[4], sizeof(float)); // Odczyt prędkości w Rev/s

                float vel_rpm = g_slave_states[role].vel_estimate;
                float pos_deg = g_slave_states[role].pos_estimate;

                // printf("CAN RX, Node ID: %d Velocity -> %.2f RPM\r\n", (int)node_id, vel_rpm);
                // printf("CAN RX, Node ID: %d Position -> %.2f Rev\r\n", (int)node_id, pos_deg);

                break;
            case DRV_PARAM_RESPONSE:
            {
                uint16_t resp_param_id = 0;
                memcpy(&resp_param_id, &pData[0], sizeof(uint16_t));

                if (g_param_wait_task != NULL &&
                    node_id == g_param_expected_node &&
                    resp_param_id == g_param_expected_id)
                {
                    g_param_resp.node_id    = (uint8_t)node_id;
                    g_param_resp.param_id   = resp_param_id;
                    g_param_resp.status     = pData[2];
                    g_param_resp.value_type = pData[3];
                    memcpy((void *)g_param_resp.value, &pData[4], 4);
                    g_param_resp.valid      = true;

                    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
                    vTaskNotifyGiveFromISR(g_param_wait_task, &xHigherPriorityTaskWoken);
                    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
                }
                break;
            }
            }
            return;
        }
    }
}

// --- Publiczne API ---

void SlaveDriver_Init(void *hcan_void)
{
    if (hcan_void == NULL)
    {
        Error_Handler();
    }

    CAN_Wrapper_Init(hcan_void);

    CAN_Master_Init();
    CAN_Master_SetRxCallback(internal_rx_callback);
}

void SlaveDriver_Reboot(SlaveRole_t role)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_Reboot(SLAVE_NODE_IDS[role]);
    }
};

void SlaveDriver_SetVelocity(SlaveRole_t role, float velocity)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_Velocity(SLAVE_NODE_IDS[role], velocity);
    }
}

void SlaveDriver_SetTorque(SlaveRole_t role, float torque)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_Torque(SLAVE_NODE_IDS[role], torque);
    }
}

void SlaveDriver_SetTorqueLimit(SlaveRole_t role, float torque_limit)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_TorqueLimit(SLAVE_NODE_IDS[role], torque_limit);
    }
}

void SlaveDriver_SetState(SlaveRole_t role, ODrive_Axis_State_t state)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_State(SLAVE_NODE_IDS[role], state);
    }
}

void SlaveDriver_ClearErrors(SlaveRole_t role)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_Clear_Errors(SLAVE_NODE_IDS[role]);
    }
}

// float SlaveDriver_GetVelocity(SlaveRole_t role) {
//     if (role < NUM_SLAVES) {
//         CAN_Master_Request_Encoder_Estimates(SLAVE_NODE_IDS[role]);
//         return g_slave_states[role].vel_estimate;
//     }
//     return 0.0f;
// }

// float SlaveDriver_GetPosition(SlaveRole_t role) {
//     if (role < NUM_SLAVES) {
//         CAN_Master_Request_Encoder_Estimates(SLAVE_NODE_IDS[role]);
//         return g_slave_states[role].pos_estimate;
//     }
//     return 0.0f;
// }

// uint32_t SlaveDriver_GetState(SlaveRole_t role) {
//     if (role < NUM_SLAVES) {
//         return g_slave_states[role].axis_state;
//     }
//     return AXIS_STATE_UNDEFINED;
// }

// uint32_t SlaveDriver_GetError(SlaveRole_t role) {
//     if (role < NUM_SLAVES) {
//         return g_slave_states[role].axis_error;
//     }
//     return 0;
// }

void SlaveDriver_SetHeartbeatFreq(SlaveRole_t role, uint16_t heartbeat_freq, uint16_t telemetry_freq)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_HeartbeatFreq(SLAVE_NODE_IDS[role], heartbeat_freq, telemetry_freq);
    }
}

void SlaveDriver_SetWatchdogTimeout(SlaveRole_t role, uint16_t timeout_ms)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_WatchdogTimeout(SLAVE_NODE_IDS[role], timeout_ms);
    }
}

bool SlaveDriver_IsOnline(SlaveRole_t role, uint32_t timeout_ms)
{
    if (role < NUM_SLAVES)
    {
        return (HAL_GetTick() - g_slave_states[role].last_heartbeat_tick < timeout_ms);
    }
    return false;
}

bool SlaveDriver_GetStateCopy_RTOS(SlaveRole_t role, SlaveState_t *pStateCopy)
{
    if (role >= NUM_SLAVES || pStateCopy == NULL)
    {
        return false;
    }

    taskENTER_CRITICAL();
    memcpy(pStateCopy, (void *)&g_slave_states[role], sizeof(SlaveState_t));
    taskEXIT_CRITICAL();

    return true;
}

void SlaveDriver_InitESCs(void)
{
    for (int role = 0; role < NUM_SLAVES; role++)
    {
        SlaveDriver_ClearErrors(role);
        SlaveDriver_SetHeartbeatFreq(role, 50, 50); // Ustawienie częstotliwości wysyłania ramek heartbeat i telemetry
        // SlaveDriver_SetLimits(role, 3000, 100);
        SlaveDriver_SetState(role, AXIS_STATE_IDLE);
    }
}

void SlaveDriver_StopAll(void)
{
    for (int role = 0; role < NUM_SLAVES; role++)
    {
        SlaveDriver_SetState(role, AXIS_STATE_IDLE);
    }
}

/**
 * @brief Znajduje rolę slave'a na podstawie jego CAN Node ID.
 */
SlaveRole_t GetSlaveRoleFromId(uint8_t node_id)
{
    for (int i = 0; i < NUM_SLAVES; i++)
    {
        if (SLAVE_NODE_IDS[i] == node_id)
        {
            return (SlaveRole_t)i; // Zwraca rolę (indeks), np. FLYWHEEL (0)
        }
    }
    return NUM_SLAVES; // Zwraca wartość oznaczającą błąd (nie znaleziono ID)
}

void SlaveDriver_SetLimits(SlaveRole_t role, uint16_t speed_limit, uint16_t torque_limit)
{
    if (role < NUM_SLAVES)
    {
        CAN_Master_Send_Limits(SLAVE_NODE_IDS[role], speed_limit, torque_limit);
    }
}

static CAN_ParamStatus_t prv_wait_param_response(uint8_t node_id, uint16_t expected_id, uint32_t timeout_ms, uint8_t out_value[4])
{
    uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms));

    taskENTER_CRITICAL();
    g_param_wait_task = NULL;
    bool valid = g_param_resp.valid && g_param_resp.node_id == node_id && g_param_resp.param_id == expected_id;
    uint8_t status = g_param_resp.status;
    if (valid && out_value != NULL)
    {
        memcpy(out_value, (const void *)g_param_resp.value, 4);
    }
    g_param_resp.valid = false;
    taskEXIT_CRITICAL();

    if (notified == 0 || !valid)
    {
        return CAN_PARAM_ERR_TIMEOUT;
    }

    return (CAN_ParamStatus_t)status;
}

static void prv_arm_param_wait(uint8_t node_id, uint16_t expected_id)
{
    taskENTER_CRITICAL();
    g_param_resp.valid    = false;
    g_param_expected_node = node_id;
    g_param_expected_id   = expected_id;
    g_param_wait_task     = xTaskGetCurrentTaskHandle();
    taskEXIT_CRITICAL();
    ulTaskNotifyTake(pdTRUE, 0); // Clear any stale notification
}

#define PARAM_TX_RETRIES 3

CAN_ParamStatus_t SlaveDriver_SetParamFloat(SlaveRole_t role, CAN_ParamId_t param_id, float value, bool apply, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES) return CAN_PARAM_ERR_INVALID_ID;
    uint8_t node_id = SLAVE_NODE_IDS[role];
    uint8_t raw[4];
    memcpy(raw, &value, sizeof(float));

    CAN_ParamStatus_t st = CAN_PARAM_ERR_TIMEOUT;
    for (int attempt = 0; attempt < PARAM_TX_RETRIES; attempt++)
    {
        prv_arm_param_wait(node_id, (uint16_t)param_id);
        CAN_Master_Send_SetParam(node_id, (uint16_t)param_id, CAN_PARAM_FLOAT, apply ? CAN_PARAM_FLAG_APPLY : CAN_PARAM_FLAG_NONE, raw);
        st = prv_wait_param_response(node_id, (uint16_t)param_id, timeout_ms, NULL);
        if (st != CAN_PARAM_ERR_TIMEOUT) break;
    }
    return st;
}

CAN_ParamStatus_t SlaveDriver_SetParamU32(SlaveRole_t role, CAN_ParamId_t param_id, uint32_t value, bool apply, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES) return CAN_PARAM_ERR_INVALID_ID;
    uint8_t node_id = SLAVE_NODE_IDS[role];
    uint8_t raw[4];
    memcpy(raw, &value, sizeof(uint32_t));

    CAN_ParamStatus_t st = CAN_PARAM_ERR_TIMEOUT;
    for (int attempt = 0; attempt < PARAM_TX_RETRIES; attempt++)
    {
        prv_arm_param_wait(node_id, (uint16_t)param_id);
        CAN_Master_Send_SetParam(node_id, (uint16_t)param_id, CAN_PARAM_UINT32, apply ? CAN_PARAM_FLAG_APPLY : CAN_PARAM_FLAG_NONE, raw);
        st = prv_wait_param_response(node_id, (uint16_t)param_id, timeout_ms, NULL);
        if (st != CAN_PARAM_ERR_TIMEOUT) break;
    }
    return st;
}

CAN_ParamStatus_t SlaveDriver_SetParamBool(SlaveRole_t role, CAN_ParamId_t param_id, bool value, bool apply, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES) return CAN_PARAM_ERR_INVALID_ID;
    uint8_t node_id = SLAVE_NODE_IDS[role];
    uint8_t raw[4] = { value ? 1U : 0U, 0, 0, 0 };

    CAN_ParamStatus_t st = CAN_PARAM_ERR_TIMEOUT;
    for (int attempt = 0; attempt < PARAM_TX_RETRIES; attempt++)
    {
        prv_arm_param_wait(node_id, (uint16_t)param_id);
        CAN_Master_Send_SetParam(node_id, (uint16_t)param_id, CAN_PARAM_BOOL, apply ? CAN_PARAM_FLAG_APPLY : CAN_PARAM_FLAG_NONE, raw);
        st = prv_wait_param_response(node_id, (uint16_t)param_id, timeout_ms, NULL);
        if (st != CAN_PARAM_ERR_TIMEOUT) break;
    }
    return st;
}

CAN_ParamStatus_t SlaveDriver_GetParamFloat(SlaveRole_t role, CAN_ParamId_t param_id, float *out_value, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES || out_value == NULL) return CAN_PARAM_ERR_INVALID_ID;
    uint8_t node_id = SLAVE_NODE_IDS[role];
    uint8_t raw[4] = {0};

    CAN_ParamStatus_t st = CAN_PARAM_ERR_TIMEOUT;
    for (int attempt = 0; attempt < PARAM_TX_RETRIES; attempt++)
    {
        prv_arm_param_wait(node_id, (uint16_t)param_id);
        CAN_Master_Send_GetParam(node_id, (uint16_t)param_id);
        st = prv_wait_param_response(node_id, (uint16_t)param_id, timeout_ms, raw);
        if (st != CAN_PARAM_ERR_TIMEOUT) break;
    }
    if (st == CAN_PARAM_OK)
    {
        memcpy(out_value, raw, sizeof(float));
    }
    return st;
}

CAN_ParamStatus_t SlaveDriver_GetParamU32(SlaveRole_t role, CAN_ParamId_t param_id, uint32_t *out_value, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES || out_value == NULL) return CAN_PARAM_ERR_INVALID_ID;
    uint8_t node_id = SLAVE_NODE_IDS[role];
    uint8_t raw[4] = {0};

    CAN_ParamStatus_t st = CAN_PARAM_ERR_TIMEOUT;
    for (int attempt = 0; attempt < PARAM_TX_RETRIES; attempt++)
    {
        prv_arm_param_wait(node_id, (uint16_t)param_id);
        CAN_Master_Send_GetParam(node_id, (uint16_t)param_id);
        st = prv_wait_param_response(node_id, (uint16_t)param_id, timeout_ms, raw);
        if (st != CAN_PARAM_ERR_TIMEOUT) break;
    }
    if (st == CAN_PARAM_OK)
    {
        memcpy(out_value, raw, sizeof(uint32_t));
    }
    return st;
}

CAN_ParamStatus_t SlaveDriver_ApplyConfig(SlaveRole_t role, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES) return CAN_PARAM_ERR_INVALID_ID;
    uint8_t node_id = SLAVE_NODE_IDS[role];

    CAN_ParamStatus_t st = CAN_PARAM_ERR_TIMEOUT;
    for (int attempt = 0; attempt < PARAM_TX_RETRIES; attempt++)
    {
        prv_arm_param_wait(node_id, (uint16_t)CAN_CONFIG_CMD_APPLY);
        CAN_Master_Send_ConfigCmd(node_id, CAN_CONFIG_CMD_APPLY);
        st = prv_wait_param_response(node_id, (uint16_t)CAN_CONFIG_CMD_APPLY, timeout_ms, NULL);
        if (st != CAN_PARAM_ERR_TIMEOUT) break;
    }
    return st;
}

CAN_ParamStatus_t SlaveDriver_LoadDefaultConfig(SlaveRole_t role, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES) return CAN_PARAM_ERR_INVALID_ID;
    uint8_t node_id = SLAVE_NODE_IDS[role];

    CAN_ParamStatus_t st = CAN_PARAM_ERR_TIMEOUT;
    for (int attempt = 0; attempt < PARAM_TX_RETRIES; attempt++)
    {
        prv_arm_param_wait(node_id, (uint16_t)CAN_CONFIG_CMD_LOAD_DEFAULTS);
        CAN_Master_Send_ConfigCmd(node_id, CAN_CONFIG_CMD_LOAD_DEFAULTS);
        st = prv_wait_param_response(node_id, (uint16_t)CAN_CONFIG_CMD_LOAD_DEFAULTS, timeout_ms, NULL);
        if (st != CAN_PARAM_ERR_TIMEOUT) break;
    }
    return st;
}

bool SlaveDriver_UploadProfile(SlaveRole_t role, const CAN_SlaveProfile_t *p, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES || p == NULL)
    {
        return false;
    }

    CAN_ParamStatus_t st;
    #define SEND_U32(id, val)   do { st = SlaveDriver_SetParamU32(role, (id), (val), false, timeout_ms); if (st != CAN_PARAM_OK) { printf("Upload FAIL at 0x%04X (status=%u)\r\n", (unsigned int)(id), (unsigned int)st); return false; } } while (0)
    #define SEND_FLT(id, val)   do { st = SlaveDriver_SetParamFloat(role, (id), (val), false, timeout_ms); if (st != CAN_PARAM_OK) { printf("Upload FAIL at 0x%04X (status=%u)\r\n", (unsigned int)(id), (unsigned int)st); return false; } } while (0)
    #define SEND_BOOL(id, val)  do { st = SlaveDriver_SetParamBool(role, (id), (val), false, timeout_ms); if (st != CAN_PARAM_OK) { printf("Upload FAIL at 0x%04X (status=%u)\r\n", (unsigned int)(id), (unsigned int)st); return false; } } while (0)

    /* Motor & Encoder */
    SEND_U32(CAN_PARAM_ENCODER_TYPE,          p->encoder_type);
    SEND_U32(CAN_PARAM_MOTOR_POLE_PAIRS,      p->pole_pairs);
    SEND_FLT(CAN_PARAM_MOTOR_KT,              p->torque_constant_kt);
    SEND_FLT(CAN_PARAM_MOTOR_KV,              p->velocity_constant_kv);
    SEND_FLT(CAN_PARAM_MOTOR_ALIGN_VOLTAGE,   p->align_voltage);

    /* Control Gains */
    SEND_FLT(CAN_PARAM_GAIN_KP_ID,            p->kp_id);
    SEND_FLT(CAN_PARAM_GAIN_KI_ID,            p->ki_id);
    SEND_FLT(CAN_PARAM_GAIN_KP_IQ,            p->kp_iq);
    SEND_FLT(CAN_PARAM_GAIN_KI_IQ,            p->ki_iq);
    SEND_FLT(CAN_PARAM_GAIN_KP_SPEED,         p->kp_speed);
    SEND_FLT(CAN_PARAM_GAIN_KI_SPEED,         p->ki_speed);
    SEND_FLT(CAN_PARAM_GAIN_KP_POS,           p->kp_pos);
    SEND_FLT(CAN_PARAM_GAIN_KI_POS,           p->ki_pos);
    SEND_FLT(CAN_PARAM_GAIN_POS_LIMIT_RAD_S,  p->pos_limit_rad_s);
    SEND_FLT(CAN_PARAM_GAIN_KP_FW,            p->kp_fw);
    SEND_FLT(CAN_PARAM_GAIN_KI_FW,            p->ki_fw);
    SEND_FLT(CAN_PARAM_GAIN_LIMIT_FW,         p->limit_fw);

    /* Limits */
    SEND_FLT(CAN_PARAM_LIMIT_VOLTAGE_SUPPLY,  p->voltage_supply);
    SEND_FLT(CAN_PARAM_LIMIT_OVERVOLTAGE,     p->overvoltage_threshold);
    SEND_FLT(CAN_PARAM_LIMIT_UNDERVOLTAGE,    p->undervoltage_threshold);
    SEND_FLT(CAN_PARAM_LIMIT_CURRENT_A,       p->current_limit_A);
    SEND_FLT(CAN_PARAM_LIMIT_SPEED_RPM,       p->speed_limit_rpm);
    SEND_FLT(CAN_PARAM_LIMIT_MOTOR_MAX_TEMP,  p->motor_max_temp_c);
    SEND_FLT(CAN_PARAM_LIMIT_MOSFET_MAX_TEMP, p->mosfet_max_temp_c);

    /* Brake Chopper */
    SEND_BOOL(CAN_PARAM_BRAKE_ENABLED,        p->brake_enabled);
    SEND_FLT(CAN_PARAM_BRAKE_DUTY_MAX,        p->brake_duty_max);
    SEND_FLT(CAN_PARAM_BRAKE_V_ON,            p->brake_v_on);
    SEND_FLT(CAN_PARAM_BRAKE_V_TARGET,        p->brake_v_target);
    SEND_FLT(CAN_PARAM_BRAKE_V_OFF,           p->brake_v_off);
    SEND_FLT(CAN_PARAM_BRAKE_TEMP_MAX_TRIP,   p->brake_temp_max_trip);
    SEND_FLT(CAN_PARAM_BRAKE_TEMP_HYST,       p->brake_temp_hyst);
    SEND_FLT(CAN_PARAM_BRAKE_KP,              p->brake_kp);
    SEND_FLT(CAN_PARAM_BRAKE_KI,              p->brake_ki);
    SEND_FLT(CAN_PARAM_BRAKE_R_OHM,           p->brake_r_ohm);

    /* DRV8353 Driver */
    SEND_U32(CAN_PARAM_DRV_CSA_GAIN,          p->drv_csa_gain);
    SEND_U32(CAN_PARAM_DRV_IDRIVEP_HS,        p->drv_idrivep_hs);
    SEND_U32(CAN_PARAM_DRV_IDRIVEN_HS,        p->drv_idriven_hs);
    SEND_U32(CAN_PARAM_DRV_IDRIVEP_LS,        p->drv_idrivep_ls);
    SEND_U32(CAN_PARAM_DRV_IDRIVEN_LS,        p->drv_idriven_ls);
    SEND_U32(CAN_PARAM_DRV_DRIVE_TIME,        p->drv_drive_time);
    SEND_U32(CAN_PARAM_DRV_DEAD_TIME,         p->drv_dead_time);
    SEND_U32(CAN_PARAM_DRV_OCP_LEVEL,         p->drv_ocp_level);
    SEND_U32(CAN_PARAM_DRV_OCP_MODE,          p->drv_ocp_mode);
    SEND_U32(CAN_PARAM_DRV_OCP_DEG,           p->drv_ocp_deg);

    #undef SEND_U32
    #undef SEND_FLT
    #undef SEND_BOOL

    st = SlaveDriver_ApplyConfig(role, timeout_ms);
    if (st != CAN_PARAM_OK)
    {
        printf("Upload FAIL at APPLY (status=%u)\r\n", (unsigned int)st);
        return false;
    }
    return true;
}

#endif // DEVICE_IS_MASTER

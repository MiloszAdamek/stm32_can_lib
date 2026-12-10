// slave_driver.c

#if defined(DEVICE_IS_MASTER)

#include "slave_driver.h"
#include "can_wrapper.h"
#include "can_interface.h"
#include "main.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>

/* SLAVE_NODE_IDS[NUM_SLAVES] jest zdefiniowane w motor_driver_config/robot_topology.c */

// Przechowuje stan Slave'ów
static volatile SlaveState_t g_slave_states[NUM_SLAVES];

__weak TaskHandle_t task_slave_monitor_handle;
static uint32_t pending_stops;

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
    if (pHeader->DataLength != 8) return;

    uint32_t node_id = pHeader->Identifier >> 5;
    uint32_t cmd_id = pHeader->Identifier & 0x1F;

    for (int role = 0; role < NUM_SLAVES; role++)
    {
        if (SLAVE_NODE_IDS[role] == node_id)
        {
            switch (cmd_id)
            {
            case ODRIVE_HEARTBEAT_MESSAGE:
            {
                memcpy((void *)&g_slave_states[role].axis_state, &pData[0], sizeof(uint16_t));
                memcpy((void *)&g_slave_states[role].axis_error, &pData[2], sizeof(uint16_t));
                memcpy((void *)&g_slave_states[role].occurred_faults, &pData[4], sizeof(uint16_t));
                memcpy((void *)&g_slave_states[role].motor_power_watt, &pData[6], sizeof(uint16_t));
                g_slave_states[role].heartbeat_seen = true;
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
            }
            case ODRIVE_GET_ENCODER_ESTIMATES:
            {
                float position_rev, velocity_rpm;
                memcpy(&position_rev, &pData[0], sizeof(float));
                memcpy(&velocity_rpm, &pData[4], sizeof(float));
                if (isfinite(position_rev) && isfinite(velocity_rpm))
                {
                    g_slave_states[role].pos_estimate = position_rev;
                    g_slave_states[role].vel_estimate = velocity_rpm;
                    g_slave_states[role].last_encoder_tick = HAL_GetTick();
                    g_slave_states[role].encoder_seen = true;
                }
                break;
            }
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

HAL_StatusTypeDef SlaveDriver_Init(void *hcan_void)
{
    if (hcan_void == NULL)
        return HAL_ERROR;

    pending_stops = 0;
    memset((void *)g_slave_states, 0, sizeof(g_slave_states));
    CAN_Wrapper_Init(hcan_void);
    CAN_Master_SetRxCallback(internal_rx_callback);
    return CAN_Master_Init();
}

HAL_StatusTypeDef SlaveDriver_Reboot(SlaveRole_t role)
{
    if ((unsigned)role < NUM_SLAVES)
        return CAN_Master_Send_Reboot(SLAVE_NODE_IDS[role]);
    return HAL_ERROR;
}

HAL_StatusTypeDef SlaveDriver_SetVelocity(SlaveRole_t role, float velocity)
{
    if ((unsigned)role < NUM_SLAVES)
        return CAN_Master_Send_Velocity(SLAVE_NODE_IDS[role], velocity);
    return HAL_ERROR;
}

void SlaveDriver_SetTorque(SlaveRole_t role, float torque)
{
    if ((unsigned)role < NUM_SLAVES)
    {
        CAN_Master_Send_Torque(SLAVE_NODE_IDS[role], torque);
    }
}

HAL_StatusTypeDef SlaveDriver_SetTorqueNm(SlaveRole_t role, float torque_nm)
{
    if ((unsigned)role < NUM_SLAVES)
        return CAN_Master_Send_TorqueNm(SLAVE_NODE_IDS[role], torque_nm);
    return HAL_ERROR;
}

HAL_StatusTypeDef SlaveDriver_RequestStop(SlaveRole_t role)
{
    if ((unsigned)role >= NUM_SLAVES) return HAL_ERROR;

    taskENTER_CRITICAL();
    HAL_StatusTypeDef status = CAN_Master_Send_State(SLAVE_NODE_IDS[role], AXIS_STATE_IDLE);
    if (status == HAL_OK)
        pending_stops &= ~(UINT32_C(1) << role);
    else
        pending_stops |= UINT32_C(1) << role;
    taskEXIT_CRITICAL();
    return status;
}

bool SlaveDriver_StopPending(SlaveRole_t role)
{
    return (unsigned)role < NUM_SLAVES && (pending_stops & (UINT32_C(1) << role));
}

void SlaveDriver_RetryStops(void)
{
    taskENTER_CRITICAL();
    for (SlaveRole_t role = 0; role < NUM_SLAVES; ++role)
        if (SlaveDriver_StopPending(role))
            SlaveDriver_RequestStop(role);
    taskEXIT_CRITICAL();
}

void SlaveDriver_ResetFeedback(SlaveRole_t role)
{
    if ((unsigned)role >= NUM_SLAVES) return;
    taskENTER_CRITICAL();
    g_slave_states[role] = (SlaveState_t){0};
    taskEXIT_CRITICAL();
}

HAL_StatusTypeDef SlaveDriver_SetTorqueLimit(SlaveRole_t role, float torque_limit)
{
    if ((unsigned)role < NUM_SLAVES)
        return CAN_Master_Send_TorqueLimit(SLAVE_NODE_IDS[role], torque_limit);
    return HAL_ERROR;
}

void SlaveDriver_SetState(SlaveRole_t role, ODrive_Axis_State_t state)
{
    if ((unsigned)role < NUM_SLAVES)
    {
        CAN_Master_Send_State(SLAVE_NODE_IDS[role], state);
    }
}

HAL_StatusTypeDef SlaveDriver_ClearErrors(SlaveRole_t role)
{
    if ((unsigned)role < NUM_SLAVES)
        return CAN_Master_Send_Clear_Errors(SLAVE_NODE_IDS[role]);
    return HAL_ERROR;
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

HAL_StatusTypeDef SlaveDriver_SetHeartbeatFreq(SlaveRole_t role, uint16_t heartbeat_freq, uint16_t telemetry_freq)
{
    if ((unsigned)role < NUM_SLAVES)
        return CAN_Master_Send_HeartbeatFreq(SLAVE_NODE_IDS[role], heartbeat_freq, telemetry_freq);
    return HAL_ERROR;
}

void SlaveDriver_SetWatchdogTimeout(SlaveRole_t role, uint16_t timeout_ms)
{
    if ((unsigned)role < NUM_SLAVES)
    {
        CAN_Master_Send_WatchdogTimeout(SLAVE_NODE_IDS[role], timeout_ms);
    }
}

bool SlaveDriver_IsOnline(SlaveRole_t role, uint32_t timeout_ms)
{
    SlaveState_t state;
    return SlaveDriver_GetStateCopy_RTOS(role, &state) && state.heartbeat_seen &&
           HAL_GetTick() - state.last_heartbeat_tick <= timeout_ms;
}

bool SlaveDriver_GetStateCopy_RTOS(SlaveRole_t role, SlaveState_t *pStateCopy)
{
    if ((unsigned)role >= NUM_SLAVES || pStateCopy == NULL)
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
    return RobotTopology_GetRoleFromId(node_id);
}

void SlaveDriver_SetLimits(SlaveRole_t role, uint16_t speed_limit, uint16_t torque_limit)
{
    if ((unsigned)role < NUM_SLAVES)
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

CAN_ParamStatus_t SlaveDriver_SaveConfig(SlaveRole_t role, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES) return CAN_PARAM_ERR_INVALID_ID;
    uint8_t node_id = SLAVE_NODE_IDS[role];

    CAN_ParamStatus_t st = CAN_PARAM_ERR_TIMEOUT;
    for (int attempt = 0; attempt < PARAM_TX_RETRIES; attempt++)
    {
        prv_arm_param_wait(node_id, (uint16_t)CAN_CONFIG_CMD_SAVE_FLASH);
        CAN_Master_Send_ConfigCmd(node_id, CAN_CONFIG_CMD_SAVE_FLASH);
        st = prv_wait_param_response(node_id, (uint16_t)CAN_CONFIG_CMD_SAVE_FLASH, timeout_ms, NULL);
        if (st != CAN_PARAM_ERR_TIMEOUT) break;
    }
    return st;
}

typedef struct
{
    uint16_t param_id;
    uint16_t offset;
    uint8_t  field_size;
    uint8_t  value_type;
} UploadParamDesc_t;

static const UploadParamDesc_t s_upload_table[] = {
#define X(name, id, field, vtype, dflag, minv, maxv, cli) \
    { (uint16_t)(id), (uint16_t)offsetof(ControllerConfig_t, field), \
      (uint8_t)sizeof(((ControllerConfig_t *)0)->field), (uint8_t)(vtype) },
    FOC_PARAM_LIST(X)
#undef X
};

bool SlaveDriver_UploadProfile(SlaveRole_t role, const ControllerConfig_t *p, uint32_t timeout_ms)
{
    if (role >= NUM_SLAVES || p == NULL)
    {
        return false;
    }

    for (size_t i = 0; i < sizeof(s_upload_table) / sizeof(s_upload_table[0]); i++)
    {
        const UploadParamDesc_t *d = &s_upload_table[i];
        const uint8_t *field_ptr = ((const uint8_t *)p) + d->offset;
        CAN_ParamStatus_t st = CAN_PARAM_ERR_TYPE;

        if (d->value_type == (uint8_t)CAN_PARAM_FLOAT)
        {
            float fval = 0.0f;
            memcpy(&fval, field_ptr, sizeof(float));
            st = SlaveDriver_SetParamFloat(role, (CAN_ParamId_t)d->param_id, fval, false, timeout_ms);
        }
        else if (d->value_type == (uint8_t)CAN_PARAM_UINT32)
        {
            uint32_t uval = 0;
            if (d->field_size == 1)
            {
                uval = *field_ptr;
            }
            else if (d->field_size == 2)
            {
                uint16_t h = 0;
                memcpy(&h, field_ptr, 2);
                uval = h;
            }
            else
            {
                memcpy(&uval, field_ptr, 4);
            }
            st = SlaveDriver_SetParamU32(role, (CAN_ParamId_t)d->param_id, uval, false, timeout_ms);
        }
        else if (d->value_type == (uint8_t)CAN_PARAM_BOOL)
        {
            bool bval = false;
            memcpy(&bval, field_ptr, sizeof(bool));
            st = SlaveDriver_SetParamBool(role, (CAN_ParamId_t)d->param_id, bval, false, timeout_ms);
        }

        if (st != CAN_PARAM_OK)
        {
            printf("Upload FAIL at 0x%04X (%s)\r\n", (unsigned int)d->param_id, CAN_ParamStatusToStr((uint8_t)st));
            return false;
        }
    }

    CAN_ParamStatus_t st = SlaveDriver_ApplyConfig(role, timeout_ms);
    if (st != CAN_PARAM_OK)
    {
        printf("Upload FAIL at APPLY (%s)\r\n", CAN_ParamStatusToStr((uint8_t)st));
        return false;
    }
    return true;
}

#endif // DEVICE_IS_MASTER

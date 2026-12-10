// can_master.c

// --- Implementacja API dla trybu MASTER ---

#if defined(DEVICE_IS_MASTER)

#include "can_interface.h"
#include "can_wrapper.h"
#include <string.h>

// --- Zmienne globalne modułu ---
static CAN_Master_Rx_Callback_t g_master_rx_callback = NULL;

/**
 * @brief Centralny callback dla tego modułu, przekazywany do wrappera.
 *        Rozdziela odebrane wiadomości do logiki Mastera lub Slave'a.
 */
static void odrive_rx_callback(const CAN_Wrapper_RxHeader_t *pHeader, const uint8_t *pData)
{
    if (g_master_rx_callback != NULL)
    {
        g_master_rx_callback(pHeader, pData);
    }
}

HAL_StatusTypeDef CAN_Master_Init(void)
{
    CAN_Wrapper_RegisterRxCallback(odrive_rx_callback);
    HAL_StatusTypeDef status = CAN_Wrapper_ConfigFilter_AcceptAll();
    return status == HAL_OK ? CAN_Wrapper_Start() : status;
}

void CAN_Master_SetRxCallback(CAN_Master_Rx_Callback_t callback)
{
    g_master_rx_callback = callback;
}

HAL_StatusTypeDef CAN_Master_Send_State(uint8_t target_node_id, int32_t state)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_SET_AXIS_REQUESTED_STATE);
    return send_can_frame(id, (uint8_t *)&state, sizeof(state));
}

void CAN_Master_Send_Torque(uint8_t target_node_id, float torque)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_SET_INPUT_TORQUE);
    send_can_frame(id, (uint8_t *)&torque, sizeof(torque));
}

HAL_StatusTypeDef CAN_Master_Send_TorqueNm(uint8_t target_node_id, float torque_nm)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, DRV_SET_INPUT_TORQUE_NM);
    return send_can_frame(id, &torque_nm, sizeof(torque_nm));
}

HAL_StatusTypeDef CAN_Master_Send_Velocity(uint8_t target_node_id, float velocity)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_SET_INPUT_VEL);
    return send_can_frame(id, (uint8_t *)&velocity, sizeof(velocity));
}

void CAN_Master_Send_WatchdogTimeout(uint8_t target_node_id, uint16_t timeout_ms)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, DRV_SET_WATCHDOG_TIMEOUT);
    send_can_frame(id, (uint8_t *)&timeout_ms, sizeof(timeout_ms));
}

void CAN_Master_Send_Modes(uint8_t target_node_id, int32_t control_mode, int32_t input_mode)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_SET_CONTROLLER_MODES);
    uint8_t data[8];
    memcpy(data, &control_mode, 4);
    memcpy(data + 4, &input_mode, 4);
    send_can_frame(id, data, 8);
}

HAL_StatusTypeDef CAN_Master_Send_Reboot(uint8_t target_node_id)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_REBOOT);
    return send_can_frame(id, NULL, 0);
}

HAL_StatusTypeDef CAN_Master_Send_Clear_Errors(uint8_t target_node_id)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_CLEAR_ERRORS);
    return send_can_frame(id, NULL, 0);
}

HAL_StatusTypeDef CAN_Master_Send_HeartbeatFreq(uint8_t target_node_id, uint16_t heartbeat_freq, uint16_t telemetry_freq)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_SET_HEARTBEAT_FREQ);
    uint8_t data[4];
    memcpy(data, &heartbeat_freq, 2);
    memcpy(data + 2, &telemetry_freq, 2);
    return send_can_frame(id, data, 4);
}

void CAN_Master_Send_Limits(uint8_t target_node_id, uint16_t speed_limit, uint16_t torque_limit)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_SET_LIMITS);
    uint8_t data[4];
    memcpy(data, &speed_limit, 2);
    memcpy(data + 2, &torque_limit, 2);
    send_can_frame(id, data, 4);
}

HAL_StatusTypeDef CAN_Master_Send_TorqueLimit(uint8_t target_node_id, float torque_limit)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, ODRIVE_SET_LIMITS);
    return send_can_frame(id, (uint8_t *)&torque_limit, sizeof(torque_limit));
}

void CAN_Master_Send_SetParam(uint8_t target_node_id, uint16_t param_id, uint8_t value_type, uint8_t flags, const uint8_t value[4])
{
    uint8_t data[8] = {0};
    memcpy(&data[0], &param_id, sizeof(uint16_t));
    data[2] = value_type;
    data[3] = flags;
    if (value != NULL)
    {
        memcpy(&data[4], value, 4);
    }

    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, DRV_SET_PARAM);
    send_can_frame(id, data, 8);
}

void CAN_Master_Send_GetParam(uint8_t target_node_id, uint16_t param_id)
{
    uint8_t data[2];
    memcpy(&data[0], &param_id, sizeof(uint16_t));

    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, DRV_GET_PARAM);
    send_can_frame(id, data, 2);
}

void CAN_Master_Send_ConfigCmd(uint8_t target_node_id, uint8_t cmd)
{
    uint32_t id = ODRIVE_MAKE_CAN_ID(target_node_id, DRV_CONFIG_CMD);
    send_can_frame(id, &cmd, 1);
}

#endif // DEVICE_IS_MASTER

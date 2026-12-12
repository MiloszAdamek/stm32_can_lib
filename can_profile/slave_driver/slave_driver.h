// slave_driver.h
#if defined(DEVICE_IS_MASTER)

#ifndef INC_SLAVE_DRIVER_H_
#define INC_SLAVE_DRIVER_H_

#include "can_interface.h" // Dla enumów stanów i trybów
#include "robot_topology.h"
#include "node_profiles.h"
#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

/* SlaveRole_t oraz SLAVE_NODE_IDS[] są zdefiniowane w motor_driver_config/robot_topology.h */

/**
 * @brief Struktura przechowująca stan wewnętrzny Slave'a.
 */
typedef struct
{
    uint16_t axis_error;
    uint16_t axis_state;
    uint16_t occurred_faults;
    float pos_estimate;
    float vel_estimate;
    uint16_t motor_power_watt;
    uint32_t last_heartbeat_tick;
    uint32_t last_encoder_tick;
    bool heartbeat_seen;
    bool encoder_seen;
} SlaveState_t;

/**
 * @brief Inicjalizuje sterowniki wszystkich slave'ów i komunikację CAN.
 * @param hcan_void Wskaźnik do uchwytu peryferium CAN.
 */
HAL_StatusTypeDef SlaveDriver_Init(void *hcan_void);

// --- FUNKCJE DO WYSYŁANIA KOMEND (AKCJE) ---

/**
 * @brief Resetuje wybranego Slave'a
 * @param role Rola silnika (np. FLYWHEEL).
 */
HAL_StatusTypeDef SlaveDriver_Reboot(SlaveRole_t role);

/**
 * @brief Ustawia docelową prędkość dla wybranego silnika.
 * @param role Rola silnika (np. FLYWHEEL).
 * @param velocity Prędkość w [RPM].
 */
HAL_StatusTypeDef SlaveDriver_SetVelocity(SlaveRole_t role, float velocity);

/**
 * @brief Ustawia docelowy moment obrotowy dla wybranego silnika.
 * @param role Rola silnika.
 * @param torque Moment w [A].
 */
void SlaveDriver_SetTorque(SlaveRole_t role, float torque);
HAL_StatusTypeDef SlaveDriver_SetTorqueNm(SlaveRole_t role, float torque_nm);
HAL_StatusTypeDef SlaveDriver_RequestStop(SlaveRole_t role);
bool SlaveDriver_StopPending(SlaveRole_t role);
void SlaveDriver_RetryStops(void);
void SlaveDriver_ResetFeedback(SlaveRole_t role);

/**
 * @brief Zmienia stan osi dla wybranego silnika.
 * @param role Rola silnika.
 * @param state Docelowy stan (np. AXIS_STATE_CLOSED_LOOP_CONTROL).
 */
void SlaveDriver_SetState(SlaveRole_t role, ODrive_Axis_State_t state);

/**
 * @brief Wysyła komendę kasowania błędów do wybranego silnika.
 * @param role Rola silnika.
 */
HAL_StatusTypeDef SlaveDriver_ClearErrors(SlaveRole_t role);

// --- FUNKCJE DO ODCZYTYWANIA STANU (ZAPYTANIA) ---

// /**
//  * @brief Zwraca ostatnią znaną prędkość silnika.
//  * @param role Rola silnika.
//  * @return Prędkość w [RPM].
//  */
// float SlaveDriver_GetVelocity(SlaveRole_t role);

// /**
//  * @brief Zwraca ostatnią znaną pozycję enkodera.
//  * @param role Rola silnika.
//  * @return Pozycja (w obrotach).
//  */
// float SlaveDriver_GetPosition(SlaveRole_t role);

// /**
//  * @brief Zwraca ostatni znany stan osi.
//  * @param role Rola silnika.
//  * @return Stan z enum ODrive_Axis_State_t.
//  */
// uint32_t SlaveDriver_GetState(SlaveRole_t role);

// /**
//  * @brief Zwraca ostatni znany kod błędu osi.
//  * @param role Rola silnika.
//  * @return Kod błędu.
//  */
// uint32_t SlaveDriver_GetError(SlaveRole_t role);

/**
 * @brief Sprawdza, czy dany slave jest online.
 * @param role Rola silnika.
 * @param timeout_ms Czas w ms, po którym slave jest uznawany za offline.
 * @return true, jeśli slave jest online.
 */
bool SlaveDriver_IsOnline(SlaveRole_t role, uint32_t timeout_ms);

/**
 * @brief Ustawia częstotliwość wysyłania ramek heartbeat
 * @param role Rola silnika.
 * @param heartbeat_freq Częstotliwość wysyłania ramki heartbeat w Hz
 * @param telemetry_freq Częstotliwość wysyłania ramki telemetrii w Hz
 */
HAL_StatusTypeDef SlaveDriver_SetHeartbeatFreq(SlaveRole_t role, uint16_t heartbeat_freq, uint16_t telemetry_freq);

/**
 * @brief Pobiera w sposób bezpieczny pełną kopię stanu slave'a.
 */
bool SlaveDriver_GetStateCopy_RTOS(SlaveRole_t role, SlaveState_t *pStateCopy);

// /**
//  * @brief Analiza błędów slave'a
//  */
// void SlaveDriver_CheckErrors(SlaveRole_t role);

// /**
//  * @brief Analiza błędów slave'a
//  */
void SlaveDriver_InitESCs(void);

void SlaveDriver_StopAll(void);

/**
 * @brief Znajduje rolę slave'a na podstawie jego CAN Node ID.
 * @param node_id CAN Node ID slave'a.
 * @return Rola slave'a (SlaveRole_t) lub NUM_SLAVES jeśli nie znaleziono.
 */
SlaveRole_t GetSlaveRoleFromId(uint8_t node_id);

/**
 * @brief Ustawia limity prędkości i momentu
 * @param role Rola silnika.
 * @param speed_limit maksymalna prędkość w rpm
 * @param torque_limit maksymalny moment w Nm
 */
void SlaveDriver_SetLimits(SlaveRole_t role, uint16_t speed_limit, uint16_t torque_limit);

/**
 * @brief Ustawia limit momentu w amperach
 * @param role Rola silnika.
 * @param torque_limit maksymalny moment w A
 */
HAL_StatusTypeDef SlaveDriver_SetTorqueLimit(SlaveRole_t role, float torque_limit);

/**
 * @brief Ustawia czas wyłączenia watchdoga w ms
 * @param role Rola silnika.
 * @param timeout_ms czas w ms, 0 wyłącza watchdoga
 */
void SlaveDriver_SetWatchdogTimeout(SlaveRole_t role, uint16_t timeout_ms);

// --- KONFIGURACJA PARAMETRÓW PO CAN (BLOCKING Z TIMEOUTEM RTOS) ---

CAN_ParamStatus_t SlaveDriver_SetParamFloat(SlaveRole_t role, CAN_ParamId_t param_id, float value, bool apply, uint32_t timeout_ms);
CAN_ParamStatus_t SlaveDriver_SetParamU32(SlaveRole_t role, CAN_ParamId_t param_id, uint32_t value, bool apply, uint32_t timeout_ms);
CAN_ParamStatus_t SlaveDriver_SetParamBool(SlaveRole_t role, CAN_ParamId_t param_id, bool value, bool apply, uint32_t timeout_ms);

CAN_ParamStatus_t SlaveDriver_GetParamFloat(SlaveRole_t role, CAN_ParamId_t param_id, float *out_value, uint32_t timeout_ms);
CAN_ParamStatus_t SlaveDriver_GetParamU32(SlaveRole_t role, CAN_ParamId_t param_id, uint32_t *out_value, uint32_t timeout_ms);

CAN_ParamStatus_t SlaveDriver_ApplyConfig(SlaveRole_t role, uint32_t timeout_ms);
CAN_ParamStatus_t SlaveDriver_LoadDefaultConfig(SlaveRole_t role, uint32_t timeout_ms);
CAN_ParamStatus_t SlaveDriver_SaveConfig(SlaveRole_t role, uint32_t timeout_ms);

/**
 * @brief Wysyła pełny profil konfiguracyjny do wybranego Slave'a i wywołuje APPLY.
 * @return true jeśli wszystkie parametry i APPLY zakończyły się statusem CAN_PARAM_OK.
 */
bool SlaveDriver_UploadProfile(SlaveRole_t role, const ControllerConfig_t *profile, uint32_t timeout_ms);

#endif /* INC_SLAVE_DRIVER_H_ */

#endif

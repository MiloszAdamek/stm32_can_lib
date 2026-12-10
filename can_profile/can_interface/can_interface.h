// can_odrive.h

#ifndef INC_CAN_ODRIVE_H_
#define INC_CAN_ODRIVE_H_

#include <stdint.h>
#include <stdbool.h>
#include "can_wrapper.h"
#include "can_params.h"

// =================================================================================
// INSTRUKCJA KONFIGURACJI
// =================================================================================
// Aby wybrać tryb pracy modułu, odkomentuj jedną z poniższych linii
// w swoim pliku main.c (lub w opcjach kompilatora, np. -DDEVICE_IS_MASTER)
// PRZED dołączeniem tego pliku.
//
// Przykład w main.c:
// #define DEVICE_IS_MASTER
// #include "can_odrive.h"
//
// #define DEVICE_IS_MASTER
// #define DEVICE_IS_SLAVE
// =================================================================================

typedef struct {
    float pos_rev;
    float vel_rpm;
} CAN_TelemetrySnapshot_t;

/**
 * @brief Makro do tworzenia standardowego 11-bitowego identyfikatora ramki CAN
 *        zgodnie ze schematem ODrive.
 * @param node_id ID osi/węzła (6 bitów, 0-63).
 * @param cmd_id ID komendy (5 bitów, 0-31).
 */
#define ODRIVE_MAKE_CAN_ID(node_id, cmd_id) (((uint32_t)(node_id) << 5) | (uint32_t)(cmd_id))

/**
 * @brief Definicje identyfikatorów komend protokołu ODrive CAN.
 */
typedef enum
{
    ODRIVE_HEARTBEAT_MESSAGE = 0x01,
    ODRIVE_GET_MOTOR_ERROR = 0x03,
    ODRIVE_GET_ENCODER_ERROR = 0x04,
    ODRIVE_SET_AXIS_REQUESTED_STATE = 0x07,
    ODRIVE_SET_LIMITS = 0x08,
    ODRIVE_GET_ENCODER_ESTIMATES = 0x09,
    ODRIVE_SET_CONTROLLER_MODES = 0x0B,
    ODRIVE_SET_INPUT_POS = 0x0C,
    ODRIVE_SET_INPUT_VEL = 0x0D,
    ODRIVE_SET_INPUT_TORQUE = 0x0E,
    ODRIVE_SET_HEARTBEAT_FREQ = 0x0F,
    ODRIVE_GET_IQ = 0x14,
    ODRIVE_REBOOT = 0x16,
    DRV_SET_WATCHDOG_TIMEOUT = 0x17,
    ODRIVE_CLEAR_ERRORS = 0x18,
    DRV_SET_PARAM = 0x19,
    DRV_GET_PARAM = 0x1A,
    DRV_PARAM_RESPONSE = 0x1B,
    DRV_CONFIG_CMD = 0x1C,
    DRV_SET_INPUT_TORQUE_NM = 0x1D,
} ODrive_CAN_Commands_t;

/**
 * @anchor fault_codes
 * @name Fault codes
 * The symbols below define the codes associated to the faults that the
 * Motor Control subsystem can raise.
 * @{ */
#define MC_NO_ERROR ((uint16_t)0x0000)   /**< @brief No error. */
#define MC_NO_FAULTS ((uint16_t)0x0000)  /**< @brief No error. */
#define MC_DURATION ((uint16_t)0x0001)   /**< @brief Error: FOC rate to high. */
#define MC_OVER_VOLT ((uint16_t)0x0002)  /**< @brief Error: Software over voltage. */
#define MC_UNDER_VOLT ((uint16_t)0x0004) /**< @brief Error: Software under voltage. */
#define MC_OVER_TEMP ((uint16_t)0x0008)  /**< @brief Error: Software over temperature. */
#define MC_START_UP ((uint16_t)0x0010)   /**< @brief Error: Startup failed. */
#define MC_SPEED_FDBK ((uint16_t)0x0020) /**< @brief Error: Speed feedback. */
#define MC_OVER_CURR ((uint16_t)0x0040)  /**< @brief Error: Emergency input (Over current). */
#define MC_SW_ERROR ((uint16_t)0x0080)   /**< @brief Software Error. */
#define MC_DP_FAULT ((uint16_t)0x0400)   /**< @brief Error Driver protection fault. */

// Kody błędów naszego sterownika

#define MOTOR_FAULT_NONE                    0U

/* Bit 0–4: power stage */
#define MOTOR_FAULT_DRIVER                  (1UL << 0)
#define MOTOR_FAULT_DRIVER_GATE             (1UL << 1)
#define MOTOR_FAULT_DRIVER_OVERCURRENT      (1UL << 2)
#define MOTOR_FAULT_DRIVER_OVERTEMP         (1UL << 3)
#define MOTOR_FAULT_DRIVER_UNDERVOLTAGE     (1UL << 4)

/* Bit 5–12: control loop */
#define MOTOR_FAULT_OVERCURRENT             (1UL << 5)
#define MOTOR_FAULT_MOTOR_OVERTEMP          (1UL << 6)
#define MOTOR_FAULT_MOSFET_OVERTEMP         (1UL << 7)
#define MOTOR_FAULT_VBUS_OVERVOLTAGE        (1UL << 8)
#define MOTOR_FAULT_VBUS_UNDERVOLTAGE       (1UL << 9)
#define MOTOR_FAULT_ENCODER                 (1UL << 10)
#define MOTOR_FAULT_CONTROL                 (1UL << 11)
#define MOTOR_FAULT_INVALID_MEASUREMENTS    (1UL << 12)
#define MOTOR_FAULT_COMM_TIMEOUT            (1UL << 13)
#define MOTOR_FAULT_NOT_ALIGNED             (1UL << 14)


/**
 * @brief Definicje stanów osi ODrive.
 */
typedef enum
{
    AXIS_STATE_UNDEFINED = 0,
    AXIS_STATE_IDLE = 1,
    AXIS_STATE_STARTUP_SEQUENCE = 2,
    AXIS_STATE_FULL_CALIBRATION_SEQUENCE = 3,
    AXIS_STATE_MOTOR_CALIBRATION = 4,
    AXIS_STATE_ENCODER_INDEX_SEARCH = 6,
    AXIS_STATE_ENCODER_OFFSET_CALIBRATION = 7,
    AXIS_STATE_CLOSED_LOOP_CONTROL = 8,
} ODrive_Axis_State_t;

/**
 * @brief Definicje trybów sterowania ODrive.
 */
typedef enum
{
    CONTROL_MODE_VOLTAGE_CONTROL = 0,
    CONTROL_MODE_TORQUE_CONTROL = 1,
    CONTROL_MODE_VELOCITY_CONTROL = 2,
    CONTROL_MODE_POSITION_CONTROL = 3,
} ODrive_Control_Mode_t;

/**
 * @brief Definicja wskaźnika na funkcję zwrotną (callback) dla trybu MASTER.
 *        Funkcja ta będzie wywoływana za każdym razem, gdy MASTER odbierze
 *        ramkę CAN (np. heartbeat lub odpowiedź na żądanie).
 * @param pHeader Wskaźnik do generycznej struktury nagłówka odebranej ramki.
 * @param pData Wskaźnik do bufora z danymi odebranej ramki (do 8 bajtów).
 */
typedef void (*CAN_Master_Rx_Callback_t)(const CAN_Wrapper_RxHeader_t *pHeader, const uint8_t *pData);

/**
 * @brief Funkcja do załączenia terminatora 120Ohm
 * @param enable, 1 - terminator aktywny, 2 - terminator wyłaczany
 */
void enableTerminator(bool enable);

/**
 * @brief Funkcja do wysyłania ramki CAN
 * @param can_id ID ramki CAN
 * @param data Wskaźnik do bufora z danymi
 * @param len Długość danych
 */
HAL_StatusTypeDef send_can_frame(uint32_t can_id, const void *data, uint8_t len);

// --- API dla trybu SLAVE ---
#if defined(DEVICE_IS_SLAVE)


/// @brief Struktura z callbackami do obsługi zdarzeń CAN w trybie SLAVE związanych ze sterowaniem silnikiem. Umożliwia integrację z własnym kodem sterowania silnikiem.
typedef struct
{
    void (*start)(void);
    void (*stop)(void);
    void (*calibrate)(void);

    void (*set_speed)(float rpm);
    void (*set_torque)(float iq);

    void (*reboot)(void);

    void (*get_heartbeat)(
        uint16_t *axis_state,
        uint16_t *axis_error);

    void (*get_telemetry)(
        float *position_rev,
        float *velocity_rpm);

    void (*clear_faults)(void);

    void (*get_faults)(uint16_t *faults);

    void (*set_speed_limit)(float speed_limit_rpm);

    void (*set_torque_limit_A)(float torque_limit_A);

    void (*set_torque_limit_Nm)(float torque_limit_Nm);

    void (*set_watchdog_timeout)(uint16_t timeout_ms);

    void (*set_param)(uint16_t param_id, uint8_t value_type, uint8_t flags, const uint8_t value[4]);
    void (*get_param)(uint16_t param_id);
    void (*config_cmd)(uint8_t cmd);
    void (*set_torque_nm)(float nm);
} CAN_Slave_Callbacks_t;

/**
 * @brief (SLAVE) Inicjalizuje peryferium CAN w trybie Slave.
 *        Konfiguruje filtr, aby akceptować tylko ramki zaadresowane do tego węzła.
 * @param hcam_void uchwyt do hfdcan/hcan
 * @param my_axis_id ID tej osi (węzła), wartość od 0 do 63.
 * @param callbacks Wskaźnik do struktury z callbackami.
 */
void CAN_Slave_Init(void *hcan_void, uint8_t my_axis_id, const CAN_Slave_Callbacks_t *callbacks);

void CAN_Slave_Heartbeat(void);

void CAN_Slave_Telemetry(void);

void CAN_Slave_SendParamResponse(uint16_t param_id, uint8_t status, uint8_t value_type, const uint8_t value[4]);

void CAN_Slave_PrintLastCommand(void);

/**
 * @brief (SLAVE) Rejestruje callbacki do obsługi zdarzeń CAN związanych ze sterowaniem silnikiem.
 * @param callbacks Wskaźnik do struktury z callbackami.
 */
void CAN_Slave_RegisterCallbacks(const CAN_Slave_Callbacks_t *callbacks);

#endif // DEVICE_IS_SLAVE

// --- API dla trybu MASTER ---
#if defined(DEVICE_IS_MASTER)

/**
 * @brief (MASTER) Inicjalizuje peryferium CAN w trybie Master.
 *        Konfiguruje filtr tak, aby akceptował wszystkie przychodzące ramki.
 */
HAL_StatusTypeDef CAN_Master_Init(void);

/**
 * @brief (MASTER) Rejestruje funkcję zwrotną (callback) do obsługi odebranych ramek.
 * @param callback Wskaźnik do funkcji, która będzie wywoływana po odebraniu ramki.
 */
void CAN_Master_SetRxCallback(CAN_Master_Rx_Callback_t callback);

/**
 * @brief (MASTER) Ustawia stan docelowej osi.
 * @param target_node_id ID węzła docelowego.
 * @param state Wartość stanu z enum ODrive_Axis_State_t.
 */
HAL_StatusTypeDef CAN_Master_Send_State(uint8_t target_node_id, int32_t state);

/**
 * @brief (MASTER) Ustawia docelowy moment obrotowy.
 * @param target_node_id ID węzła docelowego.
 * @param torque Moment obrotowy w [A].
 */
void CAN_Master_Send_Torque(uint8_t target_node_id, float torque);
HAL_StatusTypeDef CAN_Master_Send_TorqueNm(uint8_t target_node_id, float torque_nm);

/**
 * @brief (MASTER) Ustawia docelową prędkość.
 * @param target_node_id ID węzła docelowego.
 * @param velocity Prędkość w [RPM].
 */
HAL_StatusTypeDef CAN_Master_Send_Velocity(uint8_t target_node_id, float velocity);

/**
 * @brief (MASTER) Ustawia tryby sterowania.
 * @param target_node_id ID węzła docelowego.
 * @param control_mode Tryb sterowania (z enum ODrive_Control_Mode_t).
 * @param input_mode Tryb wejścia (zazwyczaj 1 - INPUT_MODE_PASSTHROUGH).
 */
void CAN_Master_Send_Modes(uint8_t target_node_id, int32_t control_mode, int32_t input_mode);

/**
 * @brief (MASTER) Wysyła komendę restartu do węzła.
 * @param target_node_id ID węzła docelowego.
 */
HAL_StatusTypeDef CAN_Master_Send_Reboot(uint8_t target_node_id);

/**
 * @brief (MASTER) Wysyła komendę kasowania błędów do węzła.
 * @param target_node_id ID węzła docelowego.
 */
HAL_StatusTypeDef CAN_Master_Send_Clear_Errors(uint8_t target_node_id);

/**
 * @brief (MASTER) Ustawia parametr Slave'a - częstotliwosc wysyłania ramek heartbeat i telemetry
 * @param target_node_id ID węzła docelowego.
 */
HAL_StatusTypeDef CAN_Master_Send_HeartbeatFreq(uint8_t target_node_id, uint16_t heartbeat_freq, uint16_t telemetry_freq);

/**
 * @brief (MASTER) Ustawia parametr Slave'a - limit predkosci i momentu
 * @param target_node_id ID węzła docelowego.
 */
void CAN_Master_Send_Limits(uint8_t target_node_id, uint16_t speed_limit, uint16_t torque_limit);

/**
 * @brief (MASTER) Ustawia parametr Slave'a - limit momentu
 * @param target_node_id ID węzła docelowego.
 * @param torque_limit Limit momentu w [A].
 */
HAL_StatusTypeDef CAN_Master_Send_TorqueLimit(uint8_t target_node_id, float torque_limit);

void CAN_Master_Send_WatchdogTimeout(uint8_t target_node_id, uint16_t timeout_ms);

void CAN_Master_Send_SetParam(uint8_t target_node_id, uint16_t param_id, uint8_t value_type, uint8_t flags, const uint8_t value[4]);
void CAN_Master_Send_GetParam(uint8_t target_node_id, uint16_t param_id);
void CAN_Master_Send_ConfigCmd(uint8_t target_node_id, uint8_t cmd);

#endif // DEVICE_IS_MASTER

#endif /* INC_CAN_ODRIVE_H_ */

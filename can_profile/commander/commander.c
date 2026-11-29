#if defined(DEVICE_IS_MASTER)

#include "commander.h"
#include "slave_driver.h" // Potrzebny do wysyłania komend i nowej funkcji
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <ctype.h>
#include <math.h>

static UART_HandleTypeDef* g_huart; // Przechowuje wskaźnik do używanego UART

#define UART_RX_BUFFER_SIZE 64
static uint8_t g_uart_rx_buffer[UART_RX_BUFFER_SIZE];
static uint8_t g_uart_rx_char;
static volatile uint8_t g_uart_rx_index = 0;
static volatile bool g_new_command_flag = false;

static void process_command(char* cmd);

typedef struct {
    const char *name;
    uint8_t default_node_id;
    CAN_SlaveProfile_t profile;
} NamedSlaveProfile_t;

static const NamedSlaveProfile_t s_profiles[] = {
    {
        .name = "flywheel",
        .default_node_id = 1,
        .profile = {
            .encoder_type = 1, .pole_pairs = 20, .torque_constant_kt = 0.083f, .velocity_constant_kv = 100.0f, .align_voltage = 0.5f,
            .kp_id = 0.008f, .ki_id = 10.0f, .kp_iq = 0.008f, .ki_iq = 10.0f,
            .kp_speed = 0.00089f, .ki_speed = 0.001f, .kp_pos = 10.0f, .ki_pos = 2.0f, .pos_limit_rad_s = 104.72f,
            .kp_fw = 0.09155f, .ki_fw = 1500.0f, .limit_fw = 0.5f,
            .voltage_supply = 25.0f, .overvoltage_threshold = 0.0f, .undervoltage_threshold = 0.0f,
            .current_limit_A = 10.0f, .speed_limit_rpm = 0.0f, .motor_max_temp_c = 60.0f, .mosfet_max_temp_c = 70.0f,
            .brake_enabled = true, .brake_duty_max = 0.95f, .brake_v_on = 26.2f, .brake_v_target = 25.8f, .brake_v_off = 25.6f,
            .brake_temp_max_trip = 100.0f, .brake_temp_hyst = 10.0f, .brake_kp = 0.45f, .brake_ki = 0.0f, .brake_r_ohm = 8.0f,
            .drv_csa_gain = 2, .drv_idrivep_hs = 4, .drv_idriven_hs = 4, .drv_idrivep_ls = 4, .drv_idriven_ls = 4,
            .drv_drive_time = 3, .drv_dead_time = 2, .drv_ocp_level = 6, .drv_ocp_mode = 0, .drv_ocp_deg = 3
        }
    },
    {
        .name = "drive",
        .default_node_id = 2,
        .profile = {
            .encoder_type = 1, .pole_pairs = 20, .torque_constant_kt = 0.083f, .velocity_constant_kv = 100.0f, .align_voltage = 0.5f,
            .kp_id = 0.008f, .ki_id = 10.0f, .kp_iq = 0.008f, .ki_iq = 10.0f,
            .kp_speed = 0.00089f, .ki_speed = 0.001f, .kp_pos = 10.0f, .ki_pos = 2.0f, .pos_limit_rad_s = 104.72f,
            .kp_fw = 0.09155f, .ki_fw = 1500.0f, .limit_fw = 0.5f,
            .voltage_supply = 25.0f, .overvoltage_threshold = 0.0f, .undervoltage_threshold = 0.0f,
            .current_limit_A = 10.0f, .speed_limit_rpm = 0.0f, .motor_max_temp_c = 60.0f, .mosfet_max_temp_c = 70.0f,
            .brake_enabled = true, .brake_duty_max = 0.95f, .brake_v_on = 26.2f, .brake_v_target = 25.8f, .brake_v_off = 25.6f,
            .brake_temp_max_trip = 100.0f, .brake_temp_hyst = 10.0f, .brake_kp = 0.45f, .brake_ki = 0.0f, .brake_r_ohm = 8.0f,
            .drv_csa_gain = 2, .drv_idrivep_hs = 4, .drv_idriven_hs = 4, .drv_idrivep_ls = 4, .drv_idriven_ls = 4,
            .drv_drive_time = 3, .drv_dead_time = 2, .drv_ocp_level = 6, .drv_ocp_mode = 0, .drv_ocp_deg = 3
        }
    },
    {
        .name = "d5312s",
        .default_node_id = 2,
        .profile = {
            .encoder_type = 1, .pole_pairs = 7, .torque_constant_kt = 0.025f, .velocity_constant_kv = 330.0f, .align_voltage = 0.5f,
            .kp_id = 0.32f, .ki_id = 5.0f, .kp_iq = 0.32f, .ki_iq = 5.0f,
            .kp_speed = 0.00089f, .ki_speed = 0.001f, .kp_pos = 10.0f, .ki_pos = 2.0f, .pos_limit_rad_s = 104.72f,
            .kp_fw = 0.09155f, .ki_fw = 1500.0f, .limit_fw = 0.5f,
            .voltage_supply = 25.0f, .overvoltage_threshold = 0.0f, .undervoltage_threshold = 0.0f,
            .current_limit_A = 10.0f, .speed_limit_rpm = 0.0f, .motor_max_temp_c = 60.0f, .mosfet_max_temp_c = 70.0f,
            .brake_enabled = false, .brake_duty_max = 0.95f, .brake_v_on = 26.2f, .brake_v_target = 25.8f, .brake_v_off = 25.6f,
            .brake_temp_max_trip = 100.0f, .brake_temp_hyst = 10.0f, .brake_kp = 0.45f, .brake_ki = 0.0f, .brake_r_ohm = 8.0f,
            .drv_csa_gain = 2, .drv_idrivep_hs = 4, .drv_idriven_hs = 4, .drv_idrivep_ls = 4, .drv_idriven_ls = 4,
            .drv_drive_time = 3, .drv_dead_time = 2, .drv_ocp_level = 6, .drv_ocp_mode = 0, .drv_ocp_deg = 3
        }
    },
    {
        .name = "tl50m10",
        .default_node_id = 2,
        .profile = {
            .encoder_type = 0, .pole_pairs = 14, .torque_constant_kt = 0.05f, .velocity_constant_kv = 130.0f, .align_voltage = 1.5f,
            .kp_id = 0.64f, .ki_id = 10.0f, .kp_iq = 0.64f, .ki_iq = 10.0f,
            .kp_speed = 0.00089f, .ki_speed = 0.001f, .kp_pos = 10.0f, .ki_pos = 2.0f, .pos_limit_rad_s = 104.72f,
            .kp_fw = 0.09155f, .ki_fw = 1500.0f, .limit_fw = 0.5f,
            .voltage_supply = 25.0f, .overvoltage_threshold = 0.0f, .undervoltage_threshold = 0.0f,
            .current_limit_A = 10.0f, .speed_limit_rpm = 0.0f, .motor_max_temp_c = 60.0f, .mosfet_max_temp_c = 70.0f,
            .brake_enabled = false, .brake_duty_max = 0.95f, .brake_v_on = 26.2f, .brake_v_target = 25.8f, .brake_v_off = 25.6f,
            .brake_temp_max_trip = 100.0f, .brake_temp_hyst = 10.0f, .brake_kp = 0.45f, .brake_ki = 0.0f, .brake_r_ohm = 8.0f,
            .drv_csa_gain = 2, .drv_idrivep_hs = 4, .drv_idriven_hs = 4, .drv_idrivep_ls = 4, .drv_idriven_ls = 4,
            .drv_drive_time = 3, .drv_dead_time = 2, .drv_ocp_level = 5, .drv_ocp_mode = 0, .drv_ocp_deg = 3
        }
    },
    {
        .name = "gm2804",
        .default_node_id = 2,
        .profile = {
            .encoder_type = 0, .pole_pairs = 7, .torque_constant_kt = 0.0306f, .velocity_constant_kv = 168.0f, .align_voltage = 4.0f,
            .kp_id = 1.2f, .ki_id = 200.0f, .kp_iq = 1.2f, .ki_iq = 200.0f,
            .kp_speed = 0.00089f, .ki_speed = 0.001f, .kp_pos = 10.0f, .ki_pos = 2.0f, .pos_limit_rad_s = 104.72f,
            .kp_fw = 0.09155f, .ki_fw = 1500.0f, .limit_fw = 0.5f,
            .voltage_supply = 25.0f, .overvoltage_threshold = 0.0f, .undervoltage_threshold = 0.0f,
            .current_limit_A = 5.0f, .speed_limit_rpm = 0.0f, .motor_max_temp_c = 60.0f, .mosfet_max_temp_c = 70.0f,
            .brake_enabled = false, .brake_duty_max = 0.95f, .brake_v_on = 26.2f, .brake_v_target = 25.8f, .brake_v_off = 25.6f,
            .brake_temp_max_trip = 100.0f, .brake_temp_hyst = 10.0f, .brake_kp = 0.45f, .brake_ki = 0.0f, .brake_r_ohm = 8.0f,
            .drv_csa_gain = 3, .drv_idrivep_hs = 3, .drv_idriven_hs = 3, .drv_idrivep_ls = 3, .drv_idriven_ls = 3,
            .drv_drive_time = 1, .drv_dead_time = 1, .drv_ocp_level = 0, .drv_ocp_mode = 0, .drv_ocp_deg = 2
        }
    },
    {
        .name = "test",
        .default_node_id = 2,
        .profile = {
            .encoder_type = 1, .pole_pairs = 20, .torque_constant_kt = 0.083f, .velocity_constant_kv = 100.0f, .align_voltage = 0.6f,
            .kp_id = 0.011f, .ki_id = 12.0f, .kp_iq = 0.011f, .ki_iq = 12.0f,
            .kp_speed = 0.0010f, .ki_speed = 0.0020f, .kp_pos = 10.0f, .ki_pos = 2.0f, .pos_limit_rad_s = 104.72f,
            .kp_fw = 0.09155f, .ki_fw = 1500.0f, .limit_fw = 0.5f,
            .voltage_supply = 25.0f, .overvoltage_threshold = 30.0f, .undervoltage_threshold = 17.5f,
            .current_limit_A = 12.5f, .speed_limit_rpm = 0.0f, .motor_max_temp_c = 65.0f, .mosfet_max_temp_c = 75.0f,
            .brake_enabled = true, .brake_duty_max = 0.95f, .brake_v_on = 26.2f, .brake_v_target = 25.8f, .brake_v_off = 25.6f,
            .brake_temp_max_trip = 100.0f, .brake_temp_hyst = 10.0f, .brake_kp = 0.45f, .brake_ki = 0.0f, .brake_r_ohm = 8.0f,
            .drv_csa_gain = 2, .drv_idrivep_hs = 4, .drv_idriven_hs = 4, .drv_idrivep_ls = 4, .drv_idriven_ls = 4,
            .drv_drive_time = 3, .drv_dead_time = 2, .drv_ocp_level = 6, .drv_ocp_mode = 0, .drv_ocp_deg = 3
        }
    }
};

static bool prv_streq_nocase(const char *a, const char *b)
{
    if (a == NULL || b == NULL) return false;
    while (*a && *b) {
        if (tolower((unsigned char)*a) != tolower((unsigned char)*b)) return false;
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

static const NamedSlaveProfile_t *prv_find_profile(const char *name)
{
    for (size_t i = 0; i < sizeof(s_profiles) / sizeof(s_profiles[0]); i++) {
        if (prv_streq_nocase(s_profiles[i].name, name)) {
            return &s_profiles[i];
        }
    }
    return NULL;
}

static void prv_print_profiles(void)
{
    printf("Available profiles:\r\n");
    for (size_t i = 0; i < sizeof(s_profiles) / sizeof(s_profiles[0]); i++) {
        printf("  %-10s (default ID: %u, poles: %lu, I_lim: %.1f A)\r\n",
               s_profiles[i].name,
               (unsigned int)s_profiles[i].default_node_id,
               (unsigned long)s_profiles[i].profile.pole_pairs,
               s_profiles[i].profile.current_limit_A);
    }
}

static void prv_handle_upload_cmd(char *arg1, char *arg2)
{
    if (arg1 == NULL || prv_streq_nocase(arg1, "list")) {
        prv_print_profiles();
        printf("Usage: U <profile_name>  OR  U <id> <profile_name>\r\n");
        return;
    }

    uint8_t target_id = 0;
    const char *profile_name = NULL;

    if (isdigit((unsigned char)arg1[0]) && arg2 != NULL) {
        target_id = (uint8_t)atoi(arg1);
        profile_name = arg2;
    } else {
        profile_name = arg1;
    }

    const NamedSlaveProfile_t *entry = prv_find_profile(profile_name);
    if (entry == NULL) {
        printf("Error: Unknown profile '%s'\r\n", profile_name);
        prv_print_profiles();
        return;
    }

    if (target_id == 0) {
        target_id = entry->default_node_id;
    }

    SlaveRole_t role = GetSlaveRoleFromId(target_id);
    if (role == NUM_SLAVES) {
        printf("Error: Invalid slave ID: %u\r\n", (unsigned int)target_id);
        return;
    }

    printf("CMD: Uploading profile '%s' to ID %u...\r\n", entry->name, (unsigned int)target_id);
    uint32_t t0 = HAL_GetTick();
    bool ok = SlaveDriver_UploadProfile(role, &entry->profile, 100);
    uint32_t dt = HAL_GetTick() - t0;
    printf("UploadProfile: %s (%lu ms)\r\n", ok ? "OK" : "FAIL", (unsigned long)dt);

    if (ok) {
        float kp_iq = 0.0f, curr_lim = 0.0f, align_v = 0.0f;
        uint32_t poles = 0;
        CAN_ParamStatus_t s1 = SlaveDriver_GetParamFloat(role, CAN_PARAM_GAIN_KP_IQ, &kp_iq, 50);
        CAN_ParamStatus_t s2 = SlaveDriver_GetParamFloat(role, CAN_PARAM_LIMIT_CURRENT_A, &curr_lim, 50);
        CAN_ParamStatus_t s3 = SlaveDriver_GetParamFloat(role, CAN_PARAM_MOTOR_ALIGN_VOLTAGE, &align_v, 50);
        CAN_ParamStatus_t s4 = SlaveDriver_GetParamU32(role, CAN_PARAM_MOTOR_POLE_PAIRS, &poles, 50);
        bool match = (s1 == CAN_PARAM_OK && s2 == CAN_PARAM_OK && s3 == CAN_PARAM_OK && s4 == CAN_PARAM_OK) &&
                     (poles == entry->profile.pole_pairs) &&
                     (fabsf(kp_iq - entry->profile.kp_iq) < 0.0005f) &&
                     (fabsf(curr_lim - entry->profile.current_limit_A) < 0.05f);
        printf("Verify: %s | poles=%lu, kp_iq=%.4f, I_lim=%.2f A, align_v=%.2f V\r\n",
               match ? "PASS" : "FAIL", (unsigned long)poles, kp_iq, curr_lim, align_v);
    }
}

// --- Implementacja publicznego API ---

void Commander_Init(void* huart_void) {
    if (huart_void == NULL) {
        Error_Handler();
    }
    g_huart = (UART_HandleTypeDef*)huart_void;

    HAL_UART_Receive_IT(g_huart, &g_uart_rx_char, 1);

    printf("\r\n--- ODrive MASTER Commander ---\r\n");
    printf("Slave IDs: 1-FLYWHEEL, 2-LEFT, 3-RIGHT, 4-DRIVE\r\n");
    printf("Commands format: <cmd> <id> [args...]\r\n");
    printf(" X <id>                     (Start Motor / Closed Loop)\r\n");
    printf(" B <id>                     (Stop Motor / Idle)\r\n");
    printf(" K <id>                     (Calibrate / Align Sensor)\r\n");
    printf(" S <id> <state>             (Set Axis State, e.g., 1-IDLE, 7-CALIBRATE, 8-CLOSED LOOP)\r\n");
    printf(" V <id> <velocity>          (RPM)\r\n");
    printf(" T <id> <torque>            (Amps)\r\n");
    printf(" C <id>                     (Clear Errors)\r\n");
    printf(" R <id>                     (Reboot Slave)\r\n");
    printf(" A <id>                     (Ack Faults - alias for Clear Errors)\r\n");
    printf(" F <id> <hb_hz> <tel_hz>    (Set Heartbeat and Telemetry frequency)\r\n");
    printf(" L <id> <torque>            (Set Torque Limit (A))\r\n");
    printf(" W <id> <timeout_ms>        (Set Watchdog Timeout in ms, 0 to disable)\r\n");
    printf(" G <id> <param_hex>         (Get float param, e.g., G 2 0x0202)\r\n");
    printf(" M <id> <param_hex> <val>   (Set float param + Apply, e.g., M 2 0x0303 12.0)\r\n");
    printf(" U <profile> | U <id> <prof> (Upload profile, 'U list' to show profiles)\r\n");
    printf(" D <id>                     (Load default config on Slave)\r\n");
    printf("> ");
}

void Commander_Process(void) {
    if (g_new_command_flag) {
        g_new_command_flag = false;

        g_uart_rx_buffer[g_uart_rx_index] = '\0';
        process_command((char*)g_uart_rx_buffer);

        g_uart_rx_index = 0;
        memset(g_uart_rx_buffer, 0, UART_RX_BUFFER_SIZE);

        printf("> ");
    }
}

// --- Funkcje prywatne (static) ---
static void process_command(char* cmd) {
    char* token = strtok(cmd, " ");
    if (token == NULL) {
        return; // Pusta komenda
    }
    char command_char = token[0];

    // Komenda 'U' obsługuje U <profile_name>, U <id> <profile_name> oraz U list
    if (command_char == 'U' || command_char == 'u') {
        char* arg1 = strtok(NULL, " ");
        char* arg2 = strtok(NULL, " ");
        prv_handle_upload_cmd(arg1, arg2);
        return;
    }

    // Pobierz drugi token - ID silnika
    char* id_str = strtok(NULL, " ");
    if (id_str == NULL) {
        // Wyjątek dla komend, które mogłyby nie wymagać ID w przyszłości
        if (strchr("xbsvtcrafkwgmudXBSVTCRAFKWGMUD", command_char)) {
             printf("Error: Missing slave ID for command '%c'\r\n", command_char);
        } else {
             printf("Error: Unknown command or missing arguments\r\n");
        }
        return;
    }

    uint8_t slave_id = atoi(id_str);
    SlaveRole_t slave_role = GetSlaveRoleFromId(slave_id);

    if (slave_role == NUM_SLAVES) {
        printf("Error: Invalid slave ID: %d\r\n", slave_id);
        return;
    }

    // Pobierz resztę argumentów
    char* arg1_str = strtok(NULL, " ");
    char* arg2_str = strtok(NULL, " ");


    switch(command_char) {
        case 'S':
        case 's': {
            if (arg1_str == NULL) {
                printf("Error: Missing state argument. Usage: S <id> <state>\r\n");
                break;
            }
            int32_t state = atoi(arg1_str);
            printf("CMD: Set State for ID %d -> %ld\r\n", slave_id, state);
            SlaveDriver_SetState(slave_role, (ODrive_Axis_State_t)state);
            break;
        }
        case 'V':
        case 'v': {
            if (arg1_str == NULL) {
                printf("Error: Missing velocity argument. Usage: V <id> <velocity>\r\n");
                break;
            }
            float velocity = atof(arg1_str);
            printf("CMD: Set Velocity for ID %d -> %.2f RPM\r\n", slave_id, velocity);
            SlaveDriver_SetVelocity(slave_role, velocity);
            break;
        }
        case 'T':
        case 't': {
            if (arg1_str == NULL) {
                printf("Error: Missing torque argument. Usage: T <id> <torque>\r\n");
                break;
            }
            float torque = atof(arg1_str);
            printf("CMD: Set Torque for ID %d -> %.2f A\r\n", slave_id, torque);
            SlaveDriver_SetTorque(slave_role, torque);
            break;
        }
        case 'C':
        case 'c':
        case 'A': // Traktujemy 'A' jako alias do 'C'
        case 'a': {
            printf("CMD: Clear Errors for ID %d\r\n", slave_id);
            SlaveDriver_ClearErrors(slave_role);
            break;
        }
        case 'R':
        case 'r': {
            printf("CMD: Reboot Slave ID %d\r\n", slave_id);
            SlaveDriver_Reboot(slave_role);
            break;
        }
        case 'X': // Start Motor
        case 'x': {
            printf("CMD: Set Axis State for ID %d -> CLOSED_LOOP\r\n", slave_id);
            SlaveDriver_SetState(slave_role, AXIS_STATE_CLOSED_LOOP_CONTROL);
            break;
        }
        case 'B': // Stop Motor
        case 'b': {
            printf("CMD: Set Axis State for ID %d -> IDLE\r\n", slave_id);
            SlaveDriver_SetState(slave_role, AXIS_STATE_IDLE);
            break;
        }
        case 'K': // Calibrate / Align Sensor
        case 'k': {
            printf("CMD: Set Axis State for ID %d -> ENCODER_OFFSET_CALIBRATION\r\n", slave_id);
            SlaveDriver_SetState(slave_role, AXIS_STATE_ENCODER_OFFSET_CALIBRATION);
            break;
        }
        case 'F':
        case 'f': {
           if (arg1_str == NULL || arg2_str == NULL) {
               printf("Error: Command 'F' requires two frequency arguments. Usage: F <id> <hb_hz> <tel_hz>\r\n");
               break;
           }
           uint16_t heartbeat_freq = (uint16_t)atoi(arg1_str);
           uint16_t telemetry_freq = (uint16_t)atoi(arg2_str);

           printf("CMD: Set Frequencies for ID %d -> Heartbeat: %u Hz, Telemetry: %u Hz\r\n",
                  slave_id, heartbeat_freq, telemetry_freq);

           SlaveDriver_SetHeartbeatFreq(slave_role, heartbeat_freq, telemetry_freq);
           break;
        }
        case 'L':
        case 'l': {
            if (arg1_str == NULL) {
                printf("Error: Missing torque limit argument. Usage: L <id> <torque>\r\n");
                break;
            }
            float torque_limit = atof(arg1_str);
            printf("CMD: Set Torque Limit for ID %d -> %.2f A\r\n", slave_id, torque_limit);
            SlaveDriver_SetTorqueLimit(slave_role, torque_limit);
            break;
        }
        case 'W':
        case 'w': {
            if (arg1_str == NULL) {
                printf("Error: Missing watchdog timeout argument. Usage: W <id> <timeout_ms>\r\n");
                break;
            }
            uint16_t timeout_ms = (uint16_t)atoi(arg1_str);
            printf("CMD: Set Watchdog Timeout for ID %d -> %u ms\r\n", slave_id, timeout_ms);
            SlaveDriver_SetWatchdogTimeout(slave_role, timeout_ms);
            break;
        }
        case 'G':
        case 'g': {
            if (arg1_str == NULL) {
                printf("Error: Usage: G <id> <param_hex>\r\n");
                break;
            }
            uint16_t param_id = (uint16_t)strtoul(arg1_str, NULL, 0);
            float val = 0.0f;
            CAN_ParamStatus_t st = SlaveDriver_GetParamFloat(slave_role, (CAN_ParamId_t)param_id, &val, 50);
            printf("CMD: Get Param 0x%04X (ID %d) -> status=%u, val=%.5f\r\n", param_id, slave_id, (unsigned int)st, val);
            break;
        }
        case 'M':
        case 'm': {
            if (arg1_str == NULL || arg2_str == NULL) {
                printf("Error: Usage: M <id> <param_hex> <float_val>\r\n");
                break;
            }
            uint16_t param_id = (uint16_t)strtoul(arg1_str, NULL, 0);
            float val = (float)atof(arg2_str);
            CAN_ParamStatus_t st = SlaveDriver_SetParamFloat(slave_role, (CAN_ParamId_t)param_id, val, true, 50);
            printf("CMD: Set Param 0x%04X (ID %d) = %.5f -> status=%u\r\n", param_id, slave_id, val, (unsigned int)st);
            break;
        }
        case 'D':
        case 'd': {
            CAN_ParamStatus_t st = SlaveDriver_LoadDefaultConfig(slave_role, 100);
            printf("CMD: LoadDefaultConfig (ID %d) -> status=%u\r\n", slave_id, (unsigned int)st);
            break;
        }
        default:
            printf("Error: Unknown command '%c'\r\n", command_char);
            break;
    }
}

// Ta funkcja pozostaje bez zmian
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == g_huart->Instance) {
        if (g_uart_rx_char == '\r' || g_uart_rx_char == '\n') {
            printf("\r\n");
            if (g_uart_rx_index > 0) {
                g_new_command_flag = true;
            } else {
                printf("> ");
            }
        }
        else if (g_uart_rx_char == '\b' || g_uart_rx_char == 127) {
            if (g_uart_rx_index > 0) {
                g_uart_rx_index--;
                printf("\b \b");
            }
        }
        else if (g_uart_rx_index < UART_RX_BUFFER_SIZE - 1) {
            g_uart_rx_buffer[g_uart_rx_index++] = g_uart_rx_char;
            printf("%c", g_uart_rx_char);
        }

        // Ponownie włącz nasłuchiwanie
        HAL_UART_Receive_IT(g_huart, &g_uart_rx_char, 1);
    }
}

// #include "commander.h"
// #include "slave_driver.h" // Potrzebny do wysyłania komend
// #include <stdio.h>
// #include <string.h>
// #include <stdlib.h>
// #include <stdbool.h>

// static UART_HandleTypeDef* g_huart; // Przechowuje wskaźnik do używanego UART

// #define UART_RX_BUFFER_SIZE 64
// static uint8_t g_uart_rx_buffer[UART_RX_BUFFER_SIZE];
// static uint8_t g_uart_rx_char;
// static volatile uint8_t g_uart_rx_index = 0;
// static volatile bool g_new_command_flag = false;

// static void process_command(char* cmd);

// // --- Implementacja publicznego API ---

// void Commander_Init(void* huart_void) {
//     if (huart_void == NULL) {
//         Error_Handler();
//     }
//     g_huart = (UART_HandleTypeDef*)huart_void;

//     HAL_UART_Receive_IT(g_huart, &g_uart_rx_char, 1);

//     printf("\r\n--- ODrive MASTER Commander ---\r\n");
//     printf("Commands:\r\n");
//     printf(" X               		(Start Motor / Closed Loop)\r\n");
//     printf(" B               		(Stop Motor / Idle)\r\n");
//     printf(" S <state_id>    		(Set any Axis State, e.g., 1 - IDLE, 8 - CLOSED LOOP\r\n");
//     printf(" V <velocity>    		(RPM)\r\n");
//     printf(" T <torque>      		(Amps)\r\n");
//     printf(" C               		(Clear Errors)\r\n");
//     printf(" R               		(Reboot Slave)\r\n");
//     printf(" A 				 		(Ack Faults)\r\n");
//     printf(" F <hb_freg> <tele_fre> (Heartbeat and telemetry frames frequency)\r\n");
//     printf("> ");
// }

// void Commander_Process(void) {
//     if (g_new_command_flag) {
//         g_new_command_flag = false;

//         g_uart_rx_buffer[g_uart_rx_index] = '\0';
//         process_command((char*)g_uart_rx_buffer);

//         g_uart_rx_index = 0;
//         memset(g_uart_rx_buffer, 0, UART_RX_BUFFER_SIZE);

//         printf("> ");
//     }
// }

// // --- Funkcje prywatne (static) ---

// static void process_command(char* cmd) {
//     char* command_token = strtok(cmd, " ");

//     if (command_token == NULL) {
//         return;
//     }

//     char command_char = command_token[0];

//     switch(command_char) {

// 		case 'F':
// 		case 'f': {
// 		   // Pierwszy argument po komendzie
// 		   char* arg1_str = strtok(NULL, " ");
// 		   // Drugi argument po komendzie
// 		   char* arg2_str = strtok(NULL, " ");

// 		   // Sprawdź, czy oba argumenty zostały podane
// 		   if (arg1_str != NULL && arg2_str != NULL) {
// 			   // Konwertuj stringi na liczby (uint16_t, bo tego oczekuje API)
// 			   uint16_t heartbeat_freq = (uint16_t)atoi(arg1_str);
// 			   uint16_t telemetry_freq = (uint16_t)atoi(arg2_str);

// 			   printf("CMD: Set Frequencies -> Heartbeat: %u Hz, Telemetry: %u Hz\r\n",
// 					  heartbeat_freq, telemetry_freq);

// 			   // Wywołaj funkcję API
// 			   SlaveDriver_SetHeartbeatFreq(FLYWHEEL, heartbeat_freq, telemetry_freq);
// 		   } else {
// 			   printf("Error: Command 'F' requires two arguments. Usage: F <hb_freq_hz> <tel_freq_hz>\r\n");
// 		   }
// 		   break;
// 		}
// 		default: {
// 			char* args = strtok(NULL, ""); // Pobierz resztę stringa jako argumenty
// 			 switch(command_char){
// 		        case 'S':
// 		        case 's': {
// 		            int32_t state = atoi(args);
// 		            printf("CMD: Set State -> %ld\r\n", state);
// 		            SlaveDriver_SetState(FLYWHEEL, (ODrive_Axis_State_t)state);
// 		            break;
// 		        }
// 		        case 'V':
// 		        case 'v': {
// 		            float velocity = atof(args);
// 		            printf("CMD: Set Velocity -> %.2f RPM\r\n", velocity);
// 		            SlaveDriver_SetVelocity(FLYWHEEL, velocity);
// 		            break;
// 		        }
// 		        case 'T':
// 		        case 't': {
// 		            float torque = atof(args);
// 		            printf("CMD: Set Torque -> %.2f A\r\n", torque);
// 		            SlaveDriver_SetTorque(FLYWHEEL, torque);
// 		            break;
// 		        }
// 		        case 'C':
// 		        case 'c': {
// 		            printf("CMD: Clear Errors\r\n");
// 		            SlaveDriver_ClearErrors(FLYWHEEL);
// 		            break;
// 		        }
// 		        case 'R':
// 		        case 'r': {
// 		            printf("CMD: Reboot Slave\r\n");
// 		            SlaveDriver_Reboot(FLYWHEEL);
// 		            break;
// 		        }
// 		        case 'X': // Start Motor
// 		        case 'x': {
// 		            printf("CMD: Set Axis State -> CLOSED_LOOP\r\n");
// 		            SlaveDriver_SetState(FLYWHEEL, AXIS_STATE_CLOSED_LOOP_CONTROL);
// 		            break;
// 		        }
// 		        case 'B': // Stop Motor
// 		        case 'b': {
// 		            printf("CMD: Set Axis State -> IDLE\r\n");
// 		            SlaveDriver_SetState(FLYWHEEL, AXIS_STATE_IDLE);
// 		            break;
// 		        }
// 		        case 'A':
// 		        case 'a':
// 		            printf("CMD: Ack Faults\r\n");
// 		            SlaveDriver_ClearErrors(FLYWHEEL);
// 		            break;
// 		        default:
// 		            printf("Error: Unknown command '%c'\r\n", command_char);
// 		            break;
// 			 }
// 			 break;
// 		}
//     }
// }

// void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
//     if (huart->Instance == g_huart->Instance) {
//         if (g_uart_rx_char == '\r' || g_uart_rx_char == '\n') {
//             printf("\r\n");
//             if (g_uart_rx_index > 0) {
//                 g_new_command_flag = true;
//             } else {
//                 printf("> ");
//             }
//         }
//         else if (g_uart_rx_char == '\b' || g_uart_rx_char == 127) {
//             if (g_uart_rx_index > 0) {
//                 g_uart_rx_index--;
//                 printf("\b \b");
//             }
//         }
//         else if (g_uart_rx_index < UART_RX_BUFFER_SIZE - 1) {
//             g_uart_rx_buffer[g_uart_rx_index++] = g_uart_rx_char;
//             printf("%c", g_uart_rx_char);
//         }

//         // Ponownie włącz nasłuchiwanie
//         HAL_UART_Receive_IT(g_huart, &g_uart_rx_char, 1);
//     }
// }

#endif
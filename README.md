# stm32_can_lib

Shared ODrive-style Classic CAN communication library for STM32 supporting both **Master** (`DEVICE_IS_MASTER`, FreeRTOS) and **Slave** (`DEVICE_IS_SLAVE`, bare-metal FOC controller) roles.

All shared configuration types, parameter definitions (`FOC_PARAM_LIST`), robot CAN topology (`SlaveRole_t`, `SLAVE_NODE_IDS[]`), and motor/node profiles come from the **`motor_driver_config`** submodule — Master projects never need to include `foc_lib`.

## Structure

- `can_profile/can_wrapper/` – hardware abstraction over STM32 `FDCAN` / `CAN` peripherals.
- `can_profile/can_interface/` – ODrive-style frame IDs (`(node_id << 5) | cmd_id`), `can_master.c`, `can_slave.c`, and `can_params.h` (re-exporting `motor_driver_config`).
- `can_profile/slave_driver/` – Master RTOS driver (`DEVICE_IS_MASTER`) managing slave states, telemetry, motion commands, and blocking CAN parameter/profile configuration.
- `can_profile/commander/` – Master UART CLI (`DEVICE_IS_MASTER`) for testing, parameter tuning, and profile uploads.

## CMake Integration

Add `motor_driver_config` before `stm32_can_lib`, then select `DEVICE_IS_MASTER` or `DEVICE_IS_SLAVE`:

```cmake
add_subdirectory(
    "${CMAKE_CURRENT_SOURCE_DIR}/.../motor_driver_config"
    "${CMAKE_CURRENT_BINARY_DIR}/../motor_driver_config"
)
add_subdirectory(
    "${CMAKE_CURRENT_SOURCE_DIR}/.../stm32_can_lib"
    "${CMAKE_CURRENT_BINARY_DIR}/../stm32_can_lib"
)
target_compile_definitions(stm32_can_lib PUBLIC DEVICE_IS_MASTER) # or DEVICE_IS_SLAVE
```

## Runtime Parameter Configuration & Flash Persistence

Classic CAN 8-byte parameter commands:

| Command | ID | Direction | Payload |
| :--- | :---: | :--- | :--- |
| `DRV_SET_PARAM` | `0x19` | Master → Slave | `[param_id:u16][type:u8][flags:u8][value:4B]` |
| `DRV_GET_PARAM` | `0x1A` | Master → Slave | `[param_id:u16]` |
| `DRV_PARAM_RESPONSE` | `0x1B` | Slave → Master | `[param_id:u16][status:u8][type:u8][value:4B]` |
| `DRV_CONFIG_CMD` | `0x1C` | Master → Slave | `[cmd:u8]` (`1`=Apply, `2`=LoadDefaults+EraseFlash, `3`=SaveFlash) |

### Master C API (`slave_driver.h`)

```c
// Upload a full profile from motor_driver_config (RAM + APPLY only, does NOT write Flash):
SlaveDriver_UploadProfile(DRIVE_WHEEL, &PROFILE_D5312S, 100);
SlaveDriver_UploadProfile(FLYWHEEL, NodeProfiles_GetByRole(FLYWHEEL), 100);

// Tune individual parameters (apply=true applies immediately in RAM):
SlaveDriver_SetParamFloat(DRIVE_WHEEL, CAN_PARAM_LIMIT_CURRENT_A, 15.0f, true, 50);
SlaveDriver_GetParamFloat(DRIVE_WHEEL, CAN_PARAM_GAIN_KP_IQ, &kp_iq, 50);

// Explicitly persist the full active config on Slave to Flash (use >=300 ms timeout):
SlaveDriver_SaveConfig(DRIVE_WHEEL, 500);

// Restore Slave's compile-time default preset and erase its Flash config page:
SlaveDriver_LoadDefaultConfig(DRIVE_WHEEL, 500);
```

### Master UART Commander (`commander.c`)

| Command | Action |
| :--- | :--- |
| `U list` | List all available profiles from `motor_driver_config` |
| `U <profile>` / `U <id> <profile>` | Upload full profile to Slave RAM + `APPLY` + verify |
| `U <profile> save` / `U <id> <profile> save` | Upload, verify, and explicitly save to Slave Flash if verification passes |
| `P <id>` | Persist (save) Slave's current full config to Flash (`CAN_CONFIG_CMD_SAVE_FLASH`) |
| `D <id>` | Restore Slave's compile-time default config and erase Flash (`CAN_CONFIG_CMD_LOAD_DEFAULTS`) |
| `G <id> <param_hex>` | Read float parameter (IDs in `foc_param_defs.h`), e.g. `G 2 0x0202` |
| `M <id> <param_hex> <val>` | Write float parameter + `APPLY` in RAM, e.g. `M 2 0x0300 25.0` |
| `X <id>` / `B <id>` / `K <id>` | Closed-loop start / Idle stop / Sensor alignment |
| `V <id> <rpm>` / `T <id> <amps>` | Set velocity [RPM] / torque [A] |
| `C <id>` / `R <id>` | Clear errors / Reboot Slave |

> **Note:** Saving to Flash never happens automatically during `SET_PARAM`, `APPLY`, or `SlaveDriver_UploadProfile()`. Always test parameters in RAM first (Slave must be in `IDLE` or `FAULT` during config writes), then issue an explicit save (`P <id>`, `U ... save`, or `SlaveDriver_SaveConfig()`).

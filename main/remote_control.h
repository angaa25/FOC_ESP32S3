#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    REMOTE_CMD_NONE = 0,
    REMOTE_CMD_START,
    REMOTE_CMD_STOP,
} remote_cmd_type_t;

typedef struct {
    remote_cmd_type_t type;
    uint32_t id;
    char token[17];
} remote_command_t;

void remote_control_start(void);
bool remote_control_take_command(remote_command_t *command);
void remote_control_update(uint32_t state, float speed, float speed_ref,
                           uint32_t fault, bool cloud_busy, bool ota_busy,
                           uint32_t run_id);
void remote_control_start_result(uint32_t command_id, bool accepted);

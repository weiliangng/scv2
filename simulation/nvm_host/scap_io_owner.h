#pragma once
#include <stdbool.h>
typedef struct { bool swen_output_request; } control_fast_command_t;
void ScapIo_ReadFastCommand(control_fast_command_t *out);

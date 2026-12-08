#ifndef SCAP_ADAPTIVE_CHECKPOINT_H
#define SCAP_ADAPTIVE_CHECKPOINT_H

#include "scap_adaptive_core.h"

/* Alternating logical slots inside the existing EEPROM emulation. */
typedef bool (*scap_checkpoint_read_t)(uint16_t address, uint32_t *value);
typedef bool (*scap_checkpoint_write_t)(uint16_t address, uint32_t value);
bool ScapAdaptiveCheckpoint_Load(scap_adaptive_core_t *state, const float seed[4],
                                 uint32_t *generation, scap_checkpoint_read_t read);
bool ScapAdaptiveCheckpoint_Save(const scap_adaptive_core_t *state, const float seed[4],
                                 uint32_t *generation, scap_checkpoint_write_t write);

#endif

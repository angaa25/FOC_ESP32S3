#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float speed, speed_ref;
    float ia_rms, ib_rms, ic_rms;
    float vbus, temperature;
    float id, id_ref, iq, iq_ref, iq_request, modulation;
    uint32_t state, ref_state, fault;
} cloud_sample_t;

void cloud_logger_start(void);
bool cloud_logger_busy(void);
uint32_t cloud_logger_run_id(void);
void cloud_logger_update(bool motor_safe, const cloud_sample_t *sample);

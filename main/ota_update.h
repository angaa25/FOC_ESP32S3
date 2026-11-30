#pragma once

#include <stdbool.h>

/* Lee las credenciales guardadas localmente en NVS y arranca el cliente OTA. */
void ota_update_start(void);

/* El control solo declara seguro el estado cuando el motor está parado y en ST_IDLE. */
bool ota_update_requested(void);
void ota_update_set_motor_safe(bool safe);

/* Confirma el firmware nuevo tras completar la calibración y llegar a reposo. */
void ota_update_mark_boot_ok(void);

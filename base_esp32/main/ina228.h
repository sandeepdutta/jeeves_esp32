#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	float bus_voltage;    // V
	float shunt_voltage;  // V
	float current;        // A (positive = current flowing IN+ -> IN-)
	float power;          // W
	float die_temp;       // deg C
} ina228_reading_t;

// Create the I2C bus, check the INA228 IDs and program SHUNT_CAL for shunt_ohms.
esp_err_t ina228_init(int sda_gpio, int scl_gpio, uint8_t addr, float shunt_ohms);

// Read bus voltage, shunt voltage, current, power and die temperature.
esp_err_t ina228_read(ina228_reading_t *out);

#ifdef __cplusplus
}
#endif

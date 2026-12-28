#pragma once

#include <stddef.h>
#include "i2c.h"

typedef struct {
    short x, y, z; // expressed in mg
} axes_t;

enum gy521_register {
    GY_WHO_AM_I     = 0x75,
    CONFIG_ACCEL    = 0x1C,
    READINGS_ACCEL  = 0x3B,
    PWR_MGMT_1      = 0x6B,
    GYRO_VALS       = 0x43,
};

i2c_device_t *gy521_new(void);

short extract_reading(uint8_t *bytes);

short extract_gyro_reading(uint8_t *bytes);

void gy521_read(i2c_device_t *dev, axes_t *p);

void gy521_read_gyro(i2c_device_t *dev, axes_t *p);
#pragma once

#include <stdint.h>
#include "i2c.h"

typedef struct {
    short x, y, z;
} axes_t;

enum gy521_register {
    GY_WHO_AM_I    = 0x75,
    CONFIG_ACCEL   = 0x1C,
    CONFIG_GYRO    = 0x1B,
    READINGS_ACCEL = 0x3B,
    PWR_MGMT_1     = 0x6B,
    GYRO_VALS      = 0x43,
};

i2c_device_t *gy521_new(void);

int gy521_read(i2c_device_t *dev, axes_t *p);

int gy521_read_gyro(i2c_device_t *dev, axes_t *p);

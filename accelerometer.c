/*
 * GY-521 3-axis accelerometer + gyroscope I2C sensor
 */
#include <stddef.h>
#include "accelerometer.h"

// initialization adapted from the sensor lecture code
i2c_device_t *gy521_new(void) {
    i2c_device_t *dev = i2c_new(0x68);

    if (dev == NULL || i2c_read_reg(dev, GY_WHO_AM_I) != 0x68) {
        return NULL;
    }

    i2c_write_reg(dev, PWR_MGMT_1, 0);
    i2c_write_reg(dev, CONFIG_ACCEL, 0); // +/- 2g
    i2c_write_reg(dev, CONFIG_GYRO, 0);  // +/- 250 deg/s

    if ((i2c_read_reg(dev, PWR_MGMT_1) & 0x40) ||
        (i2c_read_reg(dev, CONFIG_ACCEL) & 0x18) ||
        (i2c_read_reg(dev, CONFIG_GYRO) & 0x18)) {
        return NULL;
    }

    return dev;
}

static short extract_gyro_reading(const uint8_t *bytes) {
    return (int16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
}

static short extract_reading(const uint8_t *bytes) {
    short reading = extract_gyro_reading(bytes);
    return (1000L * reading) / 16384;
}

int gy521_read(i2c_device_t *dev, axes_t *p) {
    uint8_t bytes[6];

    if (dev == NULL || p == NULL ||
        !i2c_read_reg_n(dev, READINGS_ACCEL, bytes, sizeof(bytes))) {
        return 0;
    }

    p->x = extract_reading(&bytes[0]);
    p->y = extract_reading(&bytes[2]);
    p->z = extract_reading(&bytes[4]);
    return 1;
}

// gyroscope readings are raw values, converted to deg/s in main
int gy521_read_gyro(i2c_device_t *dev, axes_t *p) {
    uint8_t bytes[6];

    if (dev == NULL || p == NULL ||
        !i2c_read_reg_n(dev, GYRO_VALS, bytes, sizeof(bytes))) {
        return 0;
    }

    p->x = extract_gyro_reading(&bytes[0]);
    p->y = extract_gyro_reading(&bytes[2]);
    p->z = extract_gyro_reading(&bytes[4]);
    return 1;
}

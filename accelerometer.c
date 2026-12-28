/*
 * GY-521 3-axis accelerometer+gyroscope i2c sensor 
 */
#include "assert.h"
#include "i2c.h"
#include "printf.h"
#include "timer.h"
#include "uart.h"
#include "accelerometer.h"

// sample code taken from sensor lecture code to initialize an i2c device object
i2c_device_t *gy521_new(void) {
    uint8_t addr = 0x68; // confirm device addr with datasheet, components can differ!
    i2c_device_t *dev = i2c_new(addr);
    printf(" new returned %p\n", dev);
    const uint8_t EXPECTED = addr; // expect device addr
    assert(i2c_read_reg(dev, GY_WHO_AM_I) == EXPECTED);
    printf(" read read return expected\n");
    i2c_write_reg(dev, PWR_MGMT_1, 0); // wake from sleep
    i2c_write_reg(dev, CONFIG_ACCEL, 0); // config accel for range -+2g, scale factor 16384
    return dev;
}

short extract_reading(uint8_t *bytes) {
    short scale_factor = 16384;  // 16384 is 1g (1g == 1000mg)
    short reading = ((int8_t)bytes[0] << 8) + bytes[1];
    return (1000 * reading)/scale_factor;
}

// for gyroscope output, same logic to extract the gyroscope reading as the accelerometer sample code
short extract_gyro_reading(uint8_t *bytes) {
    // no scale factor used here because division by 131 (conversion from ADC values to deg/sec) 
    // occurs at a later step, so returning raw readings here
    short reading = ((int8_t)bytes[0] << 8) + bytes[1];
    return reading;
}


void gy521_read(i2c_device_t *dev, axes_t *p) {
    uint8_t bytes[6]; // accel readings: x/y/z 2-byte big-endian
    i2c_read_reg_n(dev, READINGS_ACCEL, bytes, sizeof(bytes));
    p->x = extract_reading(&bytes[0]);
    p->y = extract_reading(&bytes[2]);
    p->z = extract_reading(&bytes[4]);
}

// reads the gyroscope output measurements (X, Y, Z positions) and stores them in a struct as raw ADC values
void gy521_read_gyro(i2c_device_t *dev, axes_t *p) {
    uint8_t bytes[6];

    i2c_read_reg_n(dev, GYRO_VALS, bytes, sizeof(bytes));

    p->x = extract_gyro_reading(&bytes[0]);
    p->y = extract_gyro_reading(&bytes[2]);
    p->z = extract_gyro_reading(&bytes[4]);
}
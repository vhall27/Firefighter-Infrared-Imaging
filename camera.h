# pragma once

#include <stddef.h>
#include "i2c.h"

#define CAM_ADDR 0x33

typedef struct {
    i2c_device_t *dev;
} cam_t;


/* 
 * Initialization of the camera as a cam_t and configures the device settings
 * Returns 1 if initialization succeeds, 0 otherwise
 * 
 * @param cam    pointer to the I2C device object created by i2c_new()
 */ 
int camera_init(cam_t *cam);

int camera_read(cam_t *cam, unsigned long *ret_addr, unsigned long reg_addr);

int camera_write(cam_t *cam, unsigned long write_val, unsigned long reg_addr);

int read_many(cam_t *cam, unsigned long start, uint16_t *buf, int num_reg);

int display_many(cam_t *cam);
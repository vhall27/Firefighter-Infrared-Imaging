#pragma once

#include <stdint.h>
#include "i2c.h"

#define CAM_ADDR 0x33
#define CAM_ROWS 24
#define CAM_COLS 32
#define CAM_PIXELS (CAM_ROWS * CAM_COLS)
#define CAM_FOV 110.0f

typedef struct {
    i2c_device_t *dev;
    unsigned int subpages;
} cam_t;

int camera_init(cam_t *cam);

int camera_read(cam_t *cam, unsigned long *ret_addr,
                unsigned long reg_addr);

int camera_write(cam_t *cam, unsigned long reg_addr,
                 unsigned long write_val);

int read_many(cam_t *cam, unsigned long start,
              uint16_t *buf, int num_reg);

// 1 = new frame, 0 = waiting, -1 = read error
int camera_read_frame(cam_t *cam, uint16_t *pixels);

int display_many(cam_t *cam);

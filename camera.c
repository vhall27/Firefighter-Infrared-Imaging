/*
 * Handles communication between the camera and I2C module
 */
#include <stddef.h>
#include "camera.h"
#include "simple_heat.h"

#define CAM_STATUS  0x8000
#define CAM_CONTROL 0x800D
#define CAM_READY   0x0008
#define CAM_REFRESH_MASK 0x0380
#define CAM_REFRESH_4HZ  0x0180
#define CAM_RAM     0x0400

int camera_init(cam_t *cam) {
    if (cam == NULL) {
        return 0;
    }

    cam->dev = i2c_new(CAM_ADDR);
    cam->subpages = 0;
    if (cam->dev == NULL) {
        return 0;
    }

    i2c_config_device_settings(cam->dev, I2C_REG_16BIT,
                               I2C_REPEATED_START, I2C_NO_DELAY);

    unsigned long control;
    if (!camera_read(cam, &control, CAM_CONTROL)) {
        return 0;
    }

    control = (control & ~CAM_REFRESH_MASK) | CAM_REFRESH_4HZ;
    return camera_write(cam, CAM_CONTROL, control);
}

int camera_read(cam_t *cam, unsigned long *ret_addr,
                unsigned long reg_addr) {
    if (cam == NULL || cam->dev == NULL || ret_addr == NULL ||
        reg_addr > 0xffff) {
        return 0;
    }

    uint8_t temp_buf[2];

    if (!i2c_read_reg_n(cam->dev, reg_addr, temp_buf, 2)) {
        return 0;
    }

    *ret_addr = ((unsigned long)temp_buf[0] << 8) | temp_buf[1];
    return 1;
}

int camera_write(cam_t *cam, unsigned long reg_addr,
                 unsigned long write_val) {
    if (cam == NULL || cam->dev == NULL ||
        reg_addr > 0xffff || write_val > 0xffff) {
        return 0;
    }

    uint8_t temp_buf[2];
    temp_buf[0] = (write_val >> 8) & 0xff;
    temp_buf[1] = write_val & 0xff;

    return i2c_write_reg_n(cam->dev, reg_addr, temp_buf, 2) != 0;
}

// read 16 registers at a time to avoid I2C driver timeouts
int read_many(cam_t *cam, unsigned long start,
              uint16_t *buf, int num_reg) {
    if (cam == NULL || cam->dev == NULL || buf == NULL ||
        num_reg <= 0 || start > 0xffff ||
        (unsigned long)(num_reg - 1) > 0xffff - start) {
        return 0;
    }

    for (int i = 0; i < num_reg; i += 16) {
        int chunk = num_reg - i;
        if (chunk > 16) {
            chunk = 16;
        }

        uint8_t temp_buf[32];
        if (!i2c_read_reg_n(cam->dev, start + i, temp_buf, chunk * 2)) {
            return 0;
        }

        for (int j = 0; j < chunk; j++) {
            uint8_t high_byte = temp_buf[2 * j];
            uint8_t low_byte = temp_buf[2 * j + 1];
            buf[i + j] = ((uint16_t)high_byte << 8) | low_byte;
        }
    }

    return 1;
}

// only accept a new RAM snapshot after both subpages have been seen
int camera_read_frame(cam_t *cam, uint16_t *pixels) {
    unsigned long status;
    if (pixels == NULL || !camera_read(cam, &status, CAM_STATUS)) {
        return -1;
    }

    if (!(status & CAM_READY)) {
        return 0;
    }

    unsigned int subpage = status & 1;

    // clear the data-ready flag before reading the pixel registers
    if (!camera_write(cam, CAM_STATUS, 0x0030) ||
        !read_many(cam, CAM_RAM, pixels, CAM_PIXELS) ||
        !camera_read(cam, &status, CAM_STATUS)) {
        cam->subpages = 0;
        return -1;
    }

    // discard a snapshot if the camera updated while it was being read
    if (status & CAM_READY) {
        cam->subpages = 0;
        return 0;
    }

    cam->subpages |= 1u << subpage;
    if (cam->subpages != 3) {
        return 0;
    }

    return 1;
}

// kept for compatibility with the original camera interface
int display_many(cam_t *cam) {
    simple_heat_t heat = simple_heat_read(cam);
    if (!heat.read_ok || !heat.frame_ready || !heat.valid) {
        return 9999;
    }

    return heat.angle_deg;
}

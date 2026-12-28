#include <stdint.h>
#include <stddef.h>
#include "uart.h"
#include "gpio.h"
#include "camera.h"
#include "simple_heat.h"
#include "printf.h"
#include "timer.h"
#include "accelerometer.h"
#include "hstimer.h"
#include "interrupts.h"
#include "vibratingmotor.h"

#define TIMER_HZ 24000000.0
#define CAMERA_INTERVAL 10u
#define TARGET_TIMEOUT 75u
#define GYRO_HEADING_SIGN -1.0 // change if the mounting orientation differs

static volatile uint32_t tick_count = 0;

// one tick every 10 ms
static void timer_handler(void *aux_data) {
    (void)aux_data;
    tick_count++;
    hstimer_interrupt_clear(HSTIMER0);
}

static void startup_fault(motors_t *m) {
    motor_system_fault(m);
    while (1) {
        motor_update(m);
    }
}

void main(void) {
    uart_init();
    i2c_init(I2C_400KHZ);
    timer_init();
    interrupts_init();

    motors_t m;
    motor_init(&m, GPIO_PC1, GPIO_PD10, GPIO_PD15);

    cam_t cam;
    if (!camera_init(&cam)) {
        printf("camera init failed\n");
        startup_fault(&m);
    }

    i2c_device_t *gy = gy521_new();
    if (gy == NULL) {
        printf("gyro init failed\n");
        startup_fault(&m);
    }

    timer_delay_ms(100);

    // keep the device stationary during this five-second calibration
    printf("Calibrating gyro\n");
    double total = 0.0;
    for (int i = 0; i < 500; i++) {
        axes_t temp_gyro;
        if (!gy521_read_gyro(gy, &temp_gyro)) {
            printf("gyro calibration failed\n");
            startup_fault(&m);
        }

        total += temp_gyro.z;
        timer_delay_ms(10);
    }

    double gyro_bias = total / 500.0;
    double turn_angle = 0.0;
    double target_angle = 0.0;
    int have_target = 0;
    int locked_count = 0;
    int gyro_fault = 0;
    int camera_fault = 0;

    hstimer_init(HSTIMER0, 10000);
    interrupts_register_handler(INTERRUPT_SOURCE_HSTIMER0,
                                timer_handler, NULL);
    interrupts_enable_source(INTERRUPT_SOURCE_HSTIMER0);
    hstimer_enable(HSTIMER0);
    interrupts_global_enable();

    uint32_t prev = timer_get_ticks();
    uint32_t last_gyro = tick_count;
    uint32_t last_camera = tick_count;
    uint32_t last_seen = tick_count;
    uint32_t last_frame = tick_count;

    while (1) {
        motor_update(&m);
        uint32_t tick = tick_count;

        if (tick != last_gyro) {
            last_gyro = tick;
            uint32_t now = timer_get_ticks();
            double dt = (uint32_t)(now - prev) / TIMER_HZ;
            prev = now;

            axes_t gyro;
            if (!gy521_read_gyro(gy, &gyro) || dt > 0.2) {
                gyro_fault = 1;
                have_target = 0;
                locked_count = 0;
            } else {
                gyro_fault = 0;
                double gz = (gyro.z - gyro_bias) / 131.0;
                turn_angle += GYRO_HEADING_SIGN * gz * dt;
            }
        }

        if (tick - last_camera >= CAMERA_INTERVAL) {
            last_camera = tick;
            double frame_heading = turn_angle;
            simple_heat_t heat = simple_heat_read(&cam);

            if (!heat.read_ok) {
                camera_fault = 1;
                have_target = 0;
                locked_count = 0;
            } else if (heat.frame_ready) {
                camera_fault = 0;
                last_frame = tick_count;

                if (!heat.valid || gyro_fault) {
                    have_target = 0;
                    locked_count = 0;
                } else {
                    // smooth the target heading instead of relative angles
                    double new_target = frame_heading + heat.angle_deg;
                    if (have_target) {
                        target_angle = 0.2 * new_target + 0.8 * target_angle;
                    } else {
                        target_angle = new_target;
                    }

                    have_target = 1;
                    last_seen = tick_count;

                    double remaining = target_angle - turn_angle;
                    if (heat.angle_deg > -3 && heat.angle_deg < 3 &&
                        remaining > -3 && remaining < 3) {
                        if (locked_count < 3) {
                            locked_count++;
                        }
                    } else {
                        locked_count = 0;
                    }

                    printf("target=%d remaining=%d\n",
                           heat.angle_deg, (int)remaining);
                }
            }
        }

        // do not navigate using an old or missing target
        if (tick_count - last_seen >= TARGET_TIMEOUT) {
            have_target = 0;
            locked_count = 0;
        }
        if (tick_count - last_frame >= TARGET_TIMEOUT) {
            camera_fault = 1;
        }

        if (gyro_fault || camera_fault) {
            motor_system_fault(&m);
        } else if (!have_target) {
            motor_stop(&m);
        } else {
            double remaining = target_angle - turn_angle;

            if (remaining < -3) {
                locked_count = 0;
                motor_turn_left(&m);
            } else if (remaining > 3) {
                locked_count = 0;
                motor_turn_right(&m);
            } else if (locked_count >= 3) {
                motor_forward(&m);
            } else {
                motor_stop(&m);
            }
        }
    }
}

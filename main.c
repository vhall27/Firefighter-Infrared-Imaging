#include "uart.h"
#include "mymodule.h"
#include "uart.h"
#include "mymodule.h"
#include "gpio.h"
#include "camera.h"
#include "gpio.h"
#include "printf.h"
#include "timer.h"
#include "accelerometer.h"
#include "hstimer.h"
#include "interrupts.h"
#include "vibratingmotor.h"


volatile bool time_for_gyro = false;
volatile bool time_for_camera = false;
int cam_time = 0;
int gyro_time = 0;

// timer handler that 
static void timer_handler(void *aux_data) {

    // gyro update every tick
    time_for_gyro = true;

    // camera every 250 ms
    cam_time++;
    if (cam_time >= 25) {
        cam_time = 0;
        time_for_camera = true;
    }

    hstimer_interrupt_clear(HSTIMER0);

}

void main(void) {
    uart_init();
    i2c_init(I2C_400KHZ);
    timer_init();
    interrupts_init();
    hstimer_init(HSTIMER0, 10000);
    
    interrupts_register_handler(INTERRUPT_SOURCE_HSTIMER0, timer_handler, NULL);

    interrupts_enable_source(INTERRUPT_SOURCE_HSTIMER0);

    hstimer_enable(HSTIMER0);

    interrupts_global_enable();

    // initialize the cam_t struct
    cam_t cam;

    if (!camera_init(&cam)) {
        printf("camera init failed\n");
        return;
    }

    i2c_device_t *gy = gy521_new();

    timer_delay(1);

    i2c_write_reg(gy, 0x6B, 0x00);
    i2c_write_reg(gy, 0x37, 0x00);
 
    // calibration for the gyroscope bias
    double total = 0.0;
    for (int i = 0; i < 500; i++) {
        axes_t temp_gyro;
        gy521_read_gyro(gy, &temp_gyro);
        double gz = temp_gyro.z;
        total += gz;
        timer_delay_ms(10);
    }

    double gyro_bias = total / 500.0;

    double turn_angle = 0.0;   
    unsigned int prev = timer_get_ticks();
    double ref_angle = 0.0;
    int locked_count = 0;
    int target_locked = 0;
    double target_error = 0.0;
    int have_target = 0;
    int times_not_seen = 0;
    
    motors_t m;
    motor_init(&m, GPIO_PC1, GPIO_PD10, GPIO_PD15);

    while (1) {
        if (time_for_gyro == 1) {
            time_for_gyro = 0;
            unsigned int now = timer_get_ticks();
            double dt = (now - prev) / 24000000.0;
            prev = now;

            axes_t gyro;
            gy521_read_gyro(gy, &gyro);
            
            double gz = (gyro.z - gyro_bias) / 131.0;
            turn_angle += gz * dt;
           
            double a = turn_angle;
 
            int whole = (int)a;
            int frac = (int)((a - whole) * 100);

            double angle_since_frame = turn_angle - ref_angle;

            double remaining = target_error - angle_since_frame; 


            printf("target=%d remaining=%d\n", (int)target_error, (int)remaining);
            if (!target_locked) {
                if (remaining > 3) {
                    printf("Turn Left\n");
                    motor_turn_left(&m);
                } else if (remaining < -3) {
                    printf("Turn Right\n");
                    motor_turn_right(&m);
                } else {
                    printf("Stop motor\n");
                }
            } else {
                printf("Target Locked\n");
                motor_forward(&m);
            }
            
            printf("gyro z = %d deg/s, turn = %d.%d degrees\n", (int)gz, whole, frac);
        }

        if (time_for_camera == 1) {
            time_for_camera = 0;
            int cam_angle = display_many(&cam);

            if (cam_angle != 9999) {
                have_target = 1;
                times_not_seen = 0;

                target_error = 0.2 * cam_angle + 0.8 * target_error;
                ref_angle = turn_angle;

                if (cam_angle < 10 && cam_angle > -10) {
                    locked_count++;
                } else {
                    locked_count = 0;
                }
            } else {
                times_not_seen++;

                if (times_not_seen > 8) {
                    have_target = 0;
                    locked_count = 0;
                    target_locked = 0;
                }        
            }

            if (have_target && locked_count >= 3) {
                target_locked = 1;
            } else {
                target_locked = 0;
            } 
         }  
           

     }
    
}



#pragma once

#include <stdint.h>
#include "gpio.h"

typedef struct {
    gpio_id_t left;
    gpio_id_t back;
    gpio_id_t right;
    int pattern;
    int step;
    uint32_t step_start;
} motors_t;

void motor_init(motors_t *m, gpio_id_t left, gpio_id_t back,
                gpio_id_t right);

void motor_update(motors_t *m);
void motor_stop(motors_t *m);

// Navigation feedback
void motor_forward(motors_t *m);
void motor_turn_left(motors_t *m);
void motor_turn_right(motors_t *m);
void motor_obstacle_left(motors_t *m);
void motor_obstacle_right(motors_t *m);
void motor_follow_left(motors_t *m);
void motor_follow_right(motors_t *m);

// Status feedback
void motor_goal(motors_t *m);
void motor_system_fault(motors_t *m);

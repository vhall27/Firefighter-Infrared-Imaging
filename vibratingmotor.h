#pragma once

#include "gpio.h"

typedef struct {
    gpio_id_t left;
    gpio_id_t back;
    gpio_id_t right;
} motors_t;

void motor_init(motors_t *m, gpio_id_t left, gpio_id_t back, 
                gpio_id_t right);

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

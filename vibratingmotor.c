#include "vibratingmotor.h"
#include "gpio.h"
#include "timer.h"

/*
 * vibrate  --  turn one motor on for duration_ms, then off
 */
static void vibrate(gpio_id_t pin, int duration_ms) {
    gpio_write(pin, 1);
    timer_delay_ms(duration_ms);    
    gpio_write(pin, 0);
}

/*
 * gap  --  silence between pulses
 * Keeps adjacent pulses from blurring into one long buzz.
 */
static void gap(int ms) {
    timer_delay_ms(ms);
}

void motor_init(motors_t *m, gpio_id_t left, gpio_id_t back, gpio_id_t right) {
    m->left  = left;
    m->back  = back;
    m->right = right;
    gpio_set_output(left);  gpio_write(left,  0);
    gpio_set_output(back);  gpio_write(back,  0);
    gpio_set_output(right); gpio_write(right, 0);
}

//  Navigation feedback 

void motor_forward(motors_t *m) {
    /* Single short back pulse: "you're aimed at the victim, keep moving"
     * Short (80 ms) so it doesn't slow you down when everything is fine. */
    vibrate(m->back, 80);
}

void motor_turn_left(motors_t *m) {
    /* Two pulses on the left side of the body.
     * The physical location of the motor tells you the direction -- intuitive. */
    vibrate(m->left, 80);
    gap(80);
    vibrate(m->left, 80);
}

void motor_turn_right(motors_t *m) {
    vibrate(m->right, 80);
    gap(80);
    vibrate(m->right, 80);
}

void motor_obstacle_left(motors_t *m) {
    /* Obstacle ahead, go left.
     * Back + left fire SIMULTANEOUSLY -- you feel both sides at once.
     * Nothing else in the pattern set fires two motors together, so this
     * is structurally unmistakable. A second left-only pulse then confirms
     * the direction so there is no ambiguity about which way to go. */
    gpio_write(m->back, 1);
    gpio_write(m->left, 1);
    timer_delay_ms(120);
    gpio_write(m->back, 0);
    gpio_write(m->left, 0);
    gap(100);
    vibrate(m->left, 100);      /* direction confirmation: left only */
}

void motor_obstacle_right(motors_t *m) {
    /* Obstacle ahead, go right.
     * Back + right simultaneously -- the opposite side from obstacle_left,
     * felt immediately without any counting or waiting. */
    gpio_write(m->back, 1);
    gpio_write(m->right, 1);
    timer_delay_ms(120);
    gpio_write(m->back, 0);
    gpio_write(m->right, 0);
    gap(100);
    vibrate(m->right, 100);     /* direction confirmation: right only */
}

void motor_follow_left(motors_t *m) {
    /* Sustained left pulse while wall-following.
     * Longer than a "turn" pulse (200 ms vs 80 ms) so it feels like
     * a continuous instruction, not a one-time tap. */
    vibrate(m->left, 200);
}

void motor_follow_right(motors_t *m) {
    vibrate(m->right, 200);
}

void motor_goal(motors_t *m) {
    /* All three motors together -- unmistakable, nothing else does this.
     * Twice so there's no chance of missing it in a chaotic environment. */
    gpio_write(m->left,  1);
    gpio_write(m->back,  1);
    gpio_write(m->right, 1);
    timer_delay_ms(300);
    gpio_write(m->left,  0);
    gpio_write(m->back,  0);
    gpio_write(m->right, 0);
    gap(150);
    gpio_write(m->left,  1);
    gpio_write(m->back,  1);
    gpio_write(m->right, 1);
    timer_delay_ms(300);
    gpio_write(m->left,  0);
    gpio_write(m->back,  0);
    gpio_write(m->right, 0);
}

void motor_system_fault(motors_t *m) {
    for (int i = 0; i < 3; i++) {
        gpio_write(m->left,  1);
        gpio_write(m->back,  1);
        gpio_write(m->right, 1);
        timer_delay_ms(120);
        gpio_write(m->left,  0);
        gpio_write(m->back,  0);
        gpio_write(m->right, 0);
        gap(90);
    }
}
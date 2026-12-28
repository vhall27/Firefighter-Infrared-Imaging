#include "vibratingmotor.h"
#include "timer.h"

#define LEFT  1
#define BACK  2
#define RIGHT 4
#define ALL   (LEFT | BACK | RIGHT)
#define TICKS_PER_MS 24000u

enum {
    OFF, FORWARD, TURN_LEFT, TURN_RIGHT, OBSTACLE_LEFT,
    OBSTACLE_RIGHT, FOLLOW_LEFT, FOLLOW_RIGHT, GOAL, FAULT
};

typedef struct {
    int mask;
    unsigned int ms;
} pulse_t;

// A zero mask is a gap; a zero duration ends the pattern.
static const pulse_t forward[] = {{BACK, 80}, {0, 170}, {0, 0}};
static const pulse_t turn_left[] = {
    {LEFT, 80}, {0, 80}, {LEFT, 80}, {0, 100}, {0, 0}
};
static const pulse_t turn_right[] = {
    {RIGHT, 80}, {0, 80}, {RIGHT, 80}, {0, 100}, {0, 0}
};
static const pulse_t obstacle_left[] = {
    {BACK | LEFT, 120}, {0, 100}, {LEFT, 100}, {0, 100}, {0, 0}
};
static const pulse_t obstacle_right[] = {
    {BACK | RIGHT, 120}, {0, 100}, {RIGHT, 100}, {0, 100}, {0, 0}
};
static const pulse_t follow_left[] = {{LEFT, 200}, {0, 100}, {0, 0}};
static const pulse_t follow_right[] = {{RIGHT, 200}, {0, 100}, {0, 0}};
static const pulse_t goal[] = {
    {ALL, 300}, {0, 150}, {ALL, 300}, {0, 250}, {0, 0}
};
static const pulse_t fault[] = {
    {ALL, 120}, {0, 90}, {ALL, 120}, {0, 90},
    {ALL, 120}, {0, 250}, {0, 0}
};

static const pulse_t *patterns[] = {
    0, forward, turn_left, turn_right, obstacle_left,
    obstacle_right, follow_left, follow_right, goal, fault
};

static void set_motors(motors_t *m, int mask) {
    gpio_write(m->left, (mask & LEFT) != 0);
    gpio_write(m->back, (mask & BACK) != 0);
    gpio_write(m->right, (mask & RIGHT) != 0);
}

void motor_init(motors_t *m, gpio_id_t left, gpio_id_t back,
                gpio_id_t right) {
    m->left = left;
    m->back = back;
    m->right = right;

    gpio_set_output(left);
    gpio_set_output(back);
    gpio_set_output(right);

    m->pattern = OFF;
    m->step = 0;
    m->step_start = timer_get_ticks();
    set_motors(m, 0);
}

void motor_stop(motors_t *m) {
    m->pattern = OFF;
    m->step = 0;
    set_motors(m, 0);
}

static void start_pattern(motors_t *m, int pattern) {
    if (m->pattern == pattern) {
        return;
    }

    m->pattern = pattern;
    m->step = 0;
    m->step_start = timer_get_ticks();
    set_motors(m, patterns[pattern][0].mask);
}

// advance the active pattern without blocking sensor reads
void motor_update(motors_t *m) {
    if (m->pattern == OFF) {
        return;
    }

    const pulse_t *pulses = patterns[m->pattern];
    uint32_t now = timer_get_ticks();
    uint32_t elapsed = now - m->step_start;

    if (elapsed >= pulses[m->step].ms * TICKS_PER_MS) {
        m->step++;

        if (pulses[m->step].ms == 0) {
            if (m->pattern == GOAL) {
                motor_stop(m);
                return;
            }
            m->step = 0;
        }

        m->step_start = now;
        set_motors(m, pulses[m->step].mask);
    }
}

void motor_forward(motors_t *m) {
    start_pattern(m, FORWARD);
}

void motor_turn_left(motors_t *m) {
    start_pattern(m, TURN_LEFT);
}

void motor_turn_right(motors_t *m) {
    start_pattern(m, TURN_RIGHT);
}

void motor_obstacle_left(motors_t *m) {
    start_pattern(m, OBSTACLE_LEFT);
}

void motor_obstacle_right(motors_t *m) {
    start_pattern(m, OBSTACLE_RIGHT);
}

void motor_follow_left(motors_t *m) {
    start_pattern(m, FOLLOW_LEFT);
}

void motor_follow_right(motors_t *m) {
    start_pattern(m, FOLLOW_RIGHT);
}

// two long pulses on all three motors
void motor_goal(motors_t *m) {
    start_pattern(m, GOAL);
}

// repeating groups of three short pulses on all three motors
void motor_system_fault(motors_t *m) {
    start_pattern(m, FAULT);
}

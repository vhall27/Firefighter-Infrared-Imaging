#pragma once

#include "camera.h"

typedef struct {
    int read_ok;
    int frame_ready;
    int valid;
    int angle_deg;
    int hottest_raw;
    int background_raw;
    int contrast_raw;
    int frame_range_raw;
    int cluster_pixels;
    int cluster_span_cols;
    int main_col;
} simple_heat_t;

simple_heat_t simple_heat_read(cam_t *cam);

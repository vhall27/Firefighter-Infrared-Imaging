#include <stddef.h>
#include <limits.h>
#include "simple_heat.h"

#define HEAT_TOP_COUNT 10
#define HEAT_CLOSE_WINDOW 3

// experimental thresholds in raw sensor units
#define HEAT_MIN_CLUSTER_PIXELS 2
#define HEAT_MIN_CONTRAST_RAW   20
#define HEAT_MIN_FRAME_RANGE    30

static int abs_int(int n) {
    if (n < 0) {
        return -n;
    }
    return n;
}

// get the hottest pixels without selecting the same pixel twice
static void get_hottest(const int16_t pixels[], int hottest[]) {
    uint8_t selected[CAM_PIXELS] = {0};
    for (int best = 0; best < HEAT_TOP_COUNT; best++) {
        int cur_hottest = INT_MIN;
        int cur_index = -1;

        for (int i = 0; i < CAM_PIXELS; i++) {
            if (!selected[i] && pixels[i] > cur_hottest) {
                cur_hottest = pixels[i];
                cur_index = i;
            }
        }

        hottest[best] = cur_index;
        selected[cur_index] = 1;
    }
}

// keep the pixels close to the hottest pixel
static int gather_cluster(const int16_t pixels[], const int hottest[],
                          int cluster_cols[], int cluster_vals[],
                          int background) {
    int main_index = hottest[0];
    int main_row = main_index / CAM_COLS;
    int main_col = main_index % CAM_COLS;
    int count = 0;

    for (int i = 0; i < HEAT_TOP_COUNT; i++) {
        int cur_index = hottest[i];
        int cur_row = cur_index / CAM_COLS;
        int cur_col = cur_index % CAM_COLS;
        int row_dif = abs_int(main_row - cur_row);
        int col_dif = abs_int(main_col - cur_col);

        if (row_dif <= HEAT_CLOSE_WINDOW &&
            col_dif <= HEAT_CLOSE_WINDOW &&
            pixels[cur_index] - background >= HEAT_MIN_CONTRAST_RAW) {
            cluster_cols[count] = cur_col;
            cluster_vals[count] = pixels[cur_index];
            count++;
        }
    }

    return count;
}

simple_heat_t simple_heat_read(cam_t *cam) {
    simple_heat_t out = {0};
    uint16_t raw_pixels[CAM_PIXELS];
    int16_t pixels[CAM_PIXELS];
    int hottest[HEAT_TOP_COUNT];
    int cluster_cols[HEAT_TOP_COUNT];
    int cluster_vals[HEAT_TOP_COUNT];
    long total = 0;
    int frame_min = INT16_MAX;
    int frame_max = INT16_MIN;
    int cluster_sum = 0;
    int total_col = 0;
    int min_col = CAM_COLS - 1;
    int max_col = 0;

    int result = camera_read_frame(cam, raw_pixels);
    if (result < 0) {
        return out;
    }

    out.read_ok = 1;
    if (result == 0) {
        return out;
    }

    out.frame_ready = 1;

    for (int i = 0; i < CAM_PIXELS; i++) {
        pixels[i] = (int16_t)raw_pixels[i];
        total += pixels[i];

        if (pixels[i] < frame_min) {
            frame_min = pixels[i];
        }
        if (pixels[i] > frame_max) {
            frame_max = pixels[i];
        }
    }

    get_hottest(pixels, hottest);
    out.background_raw = total / CAM_PIXELS;
    int count = gather_cluster(pixels, hottest, cluster_cols, cluster_vals,
                               out.background_raw);
    out.frame_range_raw = frame_max - frame_min;
    out.hottest_raw = pixels[hottest[0]];
    out.main_col = hottest[0] % CAM_COLS;
    out.cluster_pixels = count;

    if (count == 0) {
        return out;
    }

    for (int i = 0; i < count; i++) {
        cluster_sum += cluster_vals[i];
        total_col += cluster_cols[i];

        if (cluster_cols[i] < min_col) {
            min_col = cluster_cols[i];
        }
        if (cluster_cols[i] > max_col) {
            max_col = cluster_cols[i];
        }
    }

    out.cluster_span_cols = max_col - min_col + 1;
    out.contrast_raw = (cluster_sum / count) - out.background_raw;

    // negative angle = left, positive angle = right
    float center = (CAM_COLS - 1) / 2.0f;
    float avg_col = total_col / (float)count;
    out.angle_deg = (int)((avg_col - center) * (CAM_FOV / CAM_COLS));

    if (out.cluster_pixels >= HEAT_MIN_CLUSTER_PIXELS &&
        out.contrast_raw >= HEAT_MIN_CONTRAST_RAW &&
        out.frame_range_raw >= HEAT_MIN_FRAME_RANGE) {
        out.valid = 1;
    }

    return out;
}

#include "simple_heat.h"

#define HEAT_PIXELS 768
#define HEAT_ROWS 24
#define HEAT_COLS 32
#define HEAT_TOP_COUNT 10
#define HEAT_CLOSE_WINDOW 3

// This is the only real validity gate in step 1
// We still use the old hottest cluster idea
// but now we at least demand some contrast above the room
#define HEAT_MIN_CLUSTER_PIXELS 2
#define HEAT_MIN_CONTRAST_RAW   20
#define HEAT_MIN_FRAME_RANGE    30

// We keep this tiny helper local so the rest of the code reads easier
static int abs_int(int n)
{
    if (n < 0) {
        return -n;
    }

    return n;
}

// This copies the old camera logic
// We look for the top few hottest pixels in the whole frame
// then later we keep only the ones close to the hottest one
static void get_hottest(short pixels[], int hottest[])
{
    short temp_pixels[HEAT_PIXELS];

    for (int i = 0; i < HEAT_PIXELS; i++) {
        temp_pixels[i] = pixels[i];
    }

    for (int best = 0; best < HEAT_TOP_COUNT; best++) {
        short cur_hottest = -32768;
        int cur_index = 0;

        for (int i = 0; i < HEAT_PIXELS; i++) {
            if (temp_pixels[i] > cur_hottest) {
                cur_hottest = temp_pixels[i];
                cur_index = i;
            }
        }

        hottest[best] = cur_index;
        temp_pixels[cur_index] = -32768;
    }
}

// This keeps the cluster attached to the hottest pixel
// It is the same spirit as the old code
// just packed into one helper so we can also grab the raw values
static int gather_cluster(short pixels[], int hottest[], int cluster_cols[], int cluster_vals[])
{
    int main_index = hottest[0];
    int main_row = main_index / HEAT_COLS;
    int main_col = main_index % HEAT_COLS;
    int count = 0;

    for (int i = 0; i < HEAT_TOP_COUNT; i++) {
        int cur_index = hottest[i];
        int cur_row = cur_index / HEAT_COLS;
        int cur_col = cur_index % HEAT_COLS;
        int row_dif = abs_int(main_row - cur_row);
        int col_dif = abs_int(main_col - cur_col);

        if (row_dif <= HEAT_CLOSE_WINDOW && col_dif <= HEAT_CLOSE_WINDOW) {
            cluster_cols[count] = cur_col;
            cluster_vals[count] = pixels[cur_index];
            count++;
        }
    }

    return count;
}

// This is the reset detector for the fresh heat nav path
// We are intentionally not doing target state machines in here
// just one frame in and one answer out
simple_heat_t simple_heat_read(cam_t *cam)
{
    simple_heat_t out = {0};
    uint16_t raw_pixels[HEAT_PIXELS];
    short pixels[HEAT_PIXELS];
    int hottest[HEAT_TOP_COUNT];
    int cluster_cols[HEAT_TOP_COUNT];
    int cluster_vals[HEAT_TOP_COUNT];
    long total = 0;
    int frame_min = 32767;
    int frame_max = -32768;
    int cluster_sum = 0;
    int total_col = 0;
    int min_col = HEAT_COLS - 1;
    int max_col = 0;
    int count = 0;

    if (cam == NULL) {
        return out;
    }

    if (!read_many(cam, 0x0400, raw_pixels, HEAT_PIXELS)) {
        return out;
    }

    out.read_ok = 1;

    for (int i = 0; i < HEAT_PIXELS; i++) {
        pixels[i] = (short)raw_pixels[i];
        total += pixels[i];

        if (pixels[i] < frame_min) {
            frame_min = pixels[i];
        }

        if (pixels[i] > frame_max) {
            frame_max = pixels[i];
        }
    }

    get_hottest(pixels, hottest);
    count = gather_cluster(pixels, hottest, cluster_cols, cluster_vals);

    out.background_raw = (int)(total / HEAT_PIXELS);
    out.frame_range_raw = frame_max - frame_min;
    out.hottest_raw = pixels[hottest[0]];
    out.main_col = hottest[0] % HEAT_COLS;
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

    // 110 degree fov over 32 columns
    // This keeps the same left right convention as the old camera math
    out.angle_deg = (int)(((total_col / (float)count) - 15.5f) * (110.0f / 32.0f));

    if (out.cluster_pixels >= HEAT_MIN_CLUSTER_PIXELS &&
        out.contrast_raw >= HEAT_MIN_CONTRAST_RAW &&
        out.frame_range_raw >= HEAT_MIN_FRAME_RANGE) {
        out.valid = 1;
    }

    return out;
}

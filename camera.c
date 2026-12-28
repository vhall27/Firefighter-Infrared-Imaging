/*  
 * Handles communication between the camera and the i2c module
 */

 #include "camera.h"
 #include "printf.h"

// initializes the new cam struct as a i2c device and configures the device to read 
// 16 bits with a repeated start
int camera_init(cam_t *cam) {
    if (cam == NULL) {
        return 0;
    }
    
    // create new i2c device with address specified on IR camera
    cam->dev = i2c_new(CAM_ADDR);

    if (cam->dev == NULL) {
        return 0;
    }
    
    // configure the IR cam device to read 16-bit address of register; no delay due to repeated start
    i2c_config_device_settings(cam->dev, I2C_REG_16BIT, I2C_REPEATED_START, I2C_NO_DELAY);
    
    return 1;
}

int camera_read(cam_t *cam, unsigned long *ret_addr, unsigned long reg_addr) {
    if (cam == NULL || cam->dev == NULL || ret_addr == NULL) {
        return 0;
    }
    
    // array of two 8-bit elements
    unsigned char temp_buf[2];

    // read two data bytes from the 16-bit register at reg_addr
    if (i2c_read_reg_n(cam->dev, reg_addr, temp_buf, 2) == 0) {
        return 0;
    } else {
        // bitmask the two elements in the array so that the return address holds a single number
        unsigned long upper = temp_buf[0] << 8;
        *ret_addr = upper | temp_buf[1];

        return 1;

    }    
   
}

// takes in camera object, register address, and a 16-bit value to write to the register
int camera_write(cam_t *cam, unsigned long reg_addr, unsigned long write_val) {
    if (cam == NULL || cam->dev == NULL) {
        return 0;
    }  

    // turning the 16-bit value into two values to store for I2C
    unsigned long upper = (write_val & 0xff00) >> 8;
    unsigned long lower = (write_val & 0x00ff);

    // big endian, 0x1234 turns into [0x12] [0x34]
    unsigned char temp_buf[2];
    temp_buf[0] = upper;
    temp_buf[1] = lower;
   
    if (i2c_write_reg_n(cam->dev, reg_addr, temp_buf, 2) == 0) {
        return 0;
    }

    return 1;
    
}

// read multiple registers, 16 at a time (which is 32 bytes) due to i2c_read_reg_n timeouts
int read_many(cam_t *cam, unsigned long start, uint16_t *buf, int num_reg) {
    if (cam == NULL || cam->dev == NULL) {
        return 0;
    }

    int chunk;
    
    // iterate through registers in chunks of 16 registers at a time in order to avoid I2C driver timeouts
    for (int i = 0; i < num_reg; i += 16) {
        // getting number of registers to read (usually 16)
        if ((num_reg - i) > 16) {
           chunk = 16;
        } else {
           chunk = num_reg - i;
        }

        // starting register address for the current chunk
        unsigned long reg = start + i;

        // two bytes per register, which means 32 bytes maximum are read
        uint8_t temp_buf[32];

        // read 2 bytes per register starting at 16-bit register address reg
        if (i2c_read_reg_n(cam->dev, reg, temp_buf, chunk * 2) == 0) {
            return 0;
        }
        
        // iterate through the data in the temporary buffer
        for (int j = 0; j < chunk; j++) {
            // masking into the final buffer in 1d
            uint8_t high_byte = temp_buf[2 * j]; // first byte
            uint8_t low_byte = temp_buf[2 * j + 1]; // byte following first byte
            uint16_t pixel = ((uint16_t)high_byte << 8) | low_byte;
            
            // pixel is stored at the next index in the 1d array 
            buf[i + j] = pixel;
        }
    }

    return 1;
}

// helper to find some "size" number of pixels that are the hottest, updates an array with these pixels
static void get_hottest(int16_t pixels[], int *return_array, int size) {
    int16_t temp_pixels[768];

    // creating a copy so that the pixels array is not affected
    for (int i = 0; i < 768; i++) {
        temp_pixels[i] = pixels[i];
    }

    // looking for greatest signed value in the pixels array 
    for (int best = 0; best < size; best++) {
        int16_t cur_greatest = -32768;
        int cur_greatest_index = 0;
        for (int i = 0; i < 24; i++) {
            for (int j = 0; j < 32; j++) {
                if (temp_pixels[i * 32 + j] > cur_greatest) {
                   cur_greatest_index = i * 32 + j;
                   cur_greatest = temp_pixels[i * 32 + j];
                } 
            }
        }
        return_array[best] = cur_greatest_index;
        temp_pixels[cur_greatest_index] = -32768;
    }
}

// filters outlier pixels that were added to the hottest pixel array but are too far away from the main
// (hottest) pixel
static void get_close_vals(int *return_array, int *filtered_array, int size) {
    // first value in return array is the hottest pixel
    int main_pixel_index = return_array[0];
    int main_row = main_pixel_index / 32;
    int main_col = main_pixel_index % 32; 

    int cur_row;
    int cur_col;
    int row_dif;
    int col_dif;

    // array holds column value of the hottest pixels that are close to the 
    filtered_array[0] = main_col;

    for (int i = 1; i < size; i++) {
        cur_row = return_array[i] / 32;     
        cur_col = return_array[i] % 32;
     
        // finding the difference in row and column between the hottest pixel and the other
        //  hottest pixels in the original hottest pixel array 
        if (main_row >= cur_row) {
            row_dif = main_row - cur_row;
        
        } else {
            row_dif = cur_row - main_row;
        }

        if (main_col >= cur_col) {
            col_dif = main_col - cur_col;

        } else {
            col_dif = cur_col - main_col;
        }
        
        // threshold is 3 pixels in absolute difference
        if (row_dif <= 3 && col_dif <= 3) {
            filtered_array[i] = cur_col;
        } else {
            filtered_array[i] = -1;
        }
        
    }
}

// after finding the column in which the hottest pixel is located, need to find the angle to that column in 
// degrees from the center (negative angle indicates left, positive angle indicates right)
static double get_degree(int16_t pixels[], int count) {
    // all hottest pixels
    int return_array[count];
   
    // hottest pixels that are close to each other  
    int filtered_array[count];

    // populate the array, filter outliers
    get_hottest(pixels, return_array, count);
    get_close_vals(return_array, filtered_array, count);
    
    int total_col = 0;

    int total_count = 0;
    for (int i = 0; i < count; i++) {
        if (filtered_array[i] != -1) {
            total_col += filtered_array[i];
            total_count++;
        }
    }

    // guard against divide by 0 case
    if (total_count == 0) {
        return 0.0;
    }

    // average column of the hottest pixels
    double col_index = total_col / (double)total_count;
    
    // 32 columns divided by 2, (indexed 0 through 31)
    double center = 15.5;

    // dividing field of view (110 degrees) by amount of pixels to approximate amount of degrees per pixel
    double degree_per_col = 110.0 / 32.0;    

    // multiplying difference in columns from the center by the amount of degrees per column
    double degree_from_center = (col_index - center) * degree_per_col;    

    return degree_from_center;
}

// gets a full IR camera display, stores in pixels 1d array, prints the angle at which the firefighter 
// should turn to face the hottest cluster of pixels in the frame, returns this value as well 
int display_many(cam_t *cam) {
    uint16_t pixels[768];

    // first check 
    if (!read_many(cam, 0x0400, pixels, 768)) {
        printf("Read failed\n");
        return 9999;
    }
    
    // inside get_degree, casting to signed int of 16-bit size because IR pixel outputs can be negative
    // getting angle (from center) of the cluster of hottest pixels
    double avg_angle = get_degree((int16_t *)pixels, 8);

    int ret_angle = (int)avg_angle;
    printf("%d", ret_angle);
    printf("\n");
    return ret_angle;
}



#include "MAX30102.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdbool.h>
#include <string.h>

#define TAG "MAX30102"

#define MAX30102_MA4_SIZE                      4
#define MAX30102_HAMMING_SIZE                  5
#define MAX30102_MIN(a, b)                     (((a) < (b)) ? (a) : (b))

static uint32_t s_ir_buffer[MAX30102_BUFFER_SIZE];
static uint32_t s_red_buffer[MAX30102_BUFFER_SIZE];
static int32_t s_buffer_length = MAX30102_BUFFER_SIZE;
static int32_t s_spo2 = 0;
static int8_t s_spo2_valid = 0;
static int32_t s_heart_rate = 0;
static int8_t s_hr_valid = 0;
static bool s_buffer_ready = false;

static const uint16_t s_hamm[31] = {41, 276, 512, 276, 41};
static const uint8_t s_spo2_table[184] = {
    95, 95, 95, 96, 96, 96, 97, 97, 97, 97, 97, 98, 98, 98, 98, 98, 99, 99, 99, 99,
    99, 99, 99, 99, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100,
    100, 100, 100, 100, 99, 99, 99, 99, 99, 99, 99, 99, 98, 98, 98, 98, 98, 98, 97, 97,
    97, 97, 96, 96, 96, 96, 95, 95, 95, 94, 94, 94, 93, 93, 93, 92, 92, 92, 91, 91,
    90, 90, 89, 89, 89, 88, 88, 87, 87, 86, 86, 85, 85, 84, 84, 83, 82, 82, 81, 81,
    80, 80, 79, 78, 78, 77, 76, 76, 75, 74, 74, 73, 72, 72, 71, 70, 69, 69, 68, 67,
    66, 66, 65, 64, 63, 62, 62, 61, 60, 59, 58, 57, 56, 56, 55, 54, 53, 52, 51, 50,
    49, 48, 47, 46, 45, 44, 43, 42, 41, 40, 39, 38, 37, 36, 35, 34, 33, 31, 30, 29,
    28, 27, 26, 25, 23, 22, 21, 20, 19, 17, 16, 15, 14, 12, 11, 10, 9, 7, 6, 5,
    3, 2, 1
};

static int32_t s_an_dx[MAX30102_BUFFER_SIZE - MAX30102_MA4_SIZE];
static int32_t s_an_x[MAX30102_BUFFER_SIZE];
static int32_t s_an_y[MAX30102_BUFFER_SIZE];

static void Maxim_Sort_Ascend(int32_t *data, int32_t size);
static void Maxim_Sort_Indices_Descend(int32_t *data, int32_t *index, int32_t size);
static void Maxim_Peaks_Above_Min_Height(int32_t *locs, int32_t *npks, int32_t *data,
                                         int32_t size, int32_t min_height);
static void Maxim_Remove_Close_Peaks(int32_t *locs, int32_t *npks, int32_t *data, int32_t min_distance);
static void Maxim_Find_Peaks(int32_t *locs, int32_t *npks, int32_t *data, int32_t size,
                             int32_t min_height, int32_t min_distance, int32_t max_num);
static void Maxim_HeartRate_And_OxygenSaturation(uint32_t *ir_buffer, int32_t ir_buffer_length,
                                                 uint32_t *red_buffer, int32_t *spo2,
                                                 int8_t *spo2_valid, int32_t *heart_rate,
                                                 int8_t *hr_valid);
static esp_err_t MAX30102_Collect_Sample(uint32_t *red, uint32_t *ir);

static esp_err_t MAX30102_Collect_Sample(uint32_t *red, uint32_t *ir)
{
    esp_err_t ret = MAX30102_Read_FIFO(red, ir);
    if (ret != ESP_OK) {
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(MAX30102_SAMPLE_INTERVAL_MS));
    return ESP_OK;
}

static void Maxim_Sort_Ascend(int32_t *data, int32_t size)
{
    int32_t i;
    int32_t j;
    int32_t temp;

    for (i = 1; i < size; i++) {
        temp = data[i];
        for (j = i; j > 0 && temp < data[j - 1]; j--) {
            data[j] = data[j - 1];
        }
        data[j] = temp;
    }
}

static void Maxim_Sort_Indices_Descend(int32_t *data, int32_t *index, int32_t size)
{
    int32_t i;
    int32_t j;
    int32_t temp;

    for (i = 1; i < size; i++) {
        temp = index[i];
        for (j = i; j > 0 && data[temp] > data[index[j - 1]]; j--) {
            index[j] = index[j - 1];
        }
        index[j] = temp;
    }
}

static void Maxim_Peaks_Above_Min_Height(int32_t *locs, int32_t *npks, int32_t *data,
                                         int32_t size, int32_t min_height)
{
    int32_t i = 1;
    int32_t width;

    *npks = 0;

    while (i < size - 1) {
        if (data[i] > min_height && data[i] > data[i - 1]) {
            width = 1;
            while (i + width < size && data[i] == data[i + width]) {
                width++;
            }
            if (data[i] > data[i + width] && (*npks) < 15) {
                locs[(*npks)++] = i;
                i += width + 1;
            } else {
                i += width;
            }
        } else {
            i++;
        }
    }
}

static void Maxim_Remove_Close_Peaks(int32_t *locs, int32_t *npks, int32_t *data, int32_t min_distance)
{
    int32_t i;
    int32_t j;
    int32_t old_npks;
    int32_t dist;

    Maxim_Sort_Indices_Descend(data, locs, *npks);

    for (i = -1; i < *npks; i++) {
        old_npks = *npks;
        *npks = i + 1;
        for (j = i + 1; j < old_npks; j++) {
            dist = locs[j] - (i == -1 ? -1 : locs[i]);
            if (dist > min_distance || dist < -min_distance) {
                locs[(*npks)++] = locs[j];
            }
        }
    }

    Maxim_Sort_Ascend(locs, *npks);
}

static void Maxim_Find_Peaks(int32_t *locs, int32_t *npks, int32_t *data, int32_t size,
                             int32_t min_height, int32_t min_distance, int32_t max_num)
{
    Maxim_Peaks_Above_Min_Height(locs, npks, data, size, min_height);
    Maxim_Remove_Close_Peaks(locs, npks, data, min_distance);
    *npks = MAX30102_MIN(*npks, max_num);
}

static void Maxim_HeartRate_And_OxygenSaturation(uint32_t *ir_buffer, int32_t ir_buffer_length,
                                                 uint32_t *red_buffer, int32_t *spo2,
                                                 int8_t *spo2_valid, int32_t *heart_rate,
                                                 int8_t *hr_valid)
{
    uint32_t ir_mean;
    uint32_t only_once;
    int32_t k;
    int32_t ratio_count;
    int32_t i;
    int32_t s;
    int32_t m;
    int32_t exact_valley_count;
    int32_t middle_idx;
    int32_t threshold;
    int32_t npks;
    int32_t min_val;
    int32_t ir_valley_locs[15];
    int32_t exact_ir_valley_locs[15];
    int32_t dx_peak_locs[15];
    int32_t peak_interval_sum;
    int32_t y_ac;
    int32_t x_ac;
    int32_t spo2_calc;
    int32_t y_dc_max;
    int32_t x_dc_max;
    int32_t y_dc_max_idx;
    int32_t x_dc_max_idx;
    int32_t ratio[5];
    int32_t ratio_average;
    int32_t nume;
    int32_t denom;

    ir_mean = 0;
    for (k = 0; k < ir_buffer_length; k++) {
        ir_mean += ir_buffer[k];
    }
    ir_mean /= ir_buffer_length;

    for (k = 0; k < ir_buffer_length; k++) {
        s_an_x[k] = (int32_t)ir_buffer[k] - (int32_t)ir_mean;
    }

    for (k = 0; k < MAX30102_BUFFER_SIZE - MAX30102_MA4_SIZE; k++) {
        denom = s_an_x[k] + s_an_x[k + 1] + s_an_x[k + 2] + s_an_x[k + 3];
        s_an_x[k] = denom / 4;
    }

    for (k = 0; k < MAX30102_BUFFER_SIZE - MAX30102_MA4_SIZE - 1; k++) {
        s_an_dx[k] = s_an_x[k + 1] - s_an_x[k];
    }

    for (k = 0; k < MAX30102_BUFFER_SIZE - MAX30102_MA4_SIZE - 2; k++) {
        s_an_dx[k] = (s_an_dx[k] + s_an_dx[k + 1]) / 2;
    }

    for (i = 0; i < MAX30102_BUFFER_SIZE - MAX30102_HAMMING_SIZE - MAX30102_MA4_SIZE - 2; i++) {
        s = 0;
        for (k = i; k < i + MAX30102_HAMMING_SIZE; k++) {
            s -= s_an_dx[k] * s_hamm[k - i];
        }
        s_an_dx[i] = s / 1146;
    }

    threshold = 0;
    for (k = 0; k < MAX30102_BUFFER_SIZE - MAX30102_HAMMING_SIZE; k++) {
        threshold += (s_an_dx[k] > 0) ? s_an_dx[k] : -s_an_dx[k];
    }
    threshold /= (MAX30102_BUFFER_SIZE - MAX30102_HAMMING_SIZE);

    Maxim_Find_Peaks(dx_peak_locs, &npks, s_an_dx, MAX30102_BUFFER_SIZE - MAX30102_HAMMING_SIZE,
                     threshold, 8, 5);

    peak_interval_sum = 0;
    if (npks >= 2) {
        for (k = 1; k < npks; k++) {
            peak_interval_sum += (dx_peak_locs[k] - dx_peak_locs[k - 1]);
        }
        peak_interval_sum /= (npks - 1);
        *heart_rate = 6000 / peak_interval_sum;
        *hr_valid = 1;
    } else {
        *heart_rate = -999;
        *hr_valid = 0;
    }

    for (k = 0; k < npks; k++) {
        ir_valley_locs[k] = dx_peak_locs[k] + MAX30102_HAMMING_SIZE / 2;
    }

    for (k = 0; k < ir_buffer_length; k++) {
        s_an_x[k] = (int32_t)ir_buffer[k];
        s_an_y[k] = (int32_t)red_buffer[k];
    }

    exact_valley_count = 0;
    for (k = 0; k < npks; k++) {
        only_once = 1;
        m = ir_valley_locs[k];
        min_val = 16777216;
        if (m + 5 < MAX30102_BUFFER_SIZE - MAX30102_HAMMING_SIZE && m - 5 > 0) {
            for (i = m - 5; i < m + 5; i++) {
                if (s_an_x[i] < min_val) {
                    if (only_once > 0) {
                        only_once = 0;
                    }
                    min_val = s_an_x[i];
                    exact_ir_valley_locs[k] = i;
                }
            }
            if (only_once == 0) {
                exact_valley_count++;
            }
        }
    }

    if (exact_valley_count < 2) {
        *spo2 = -999;
        *spo2_valid = 0;
        return;
    }

    for (k = 0; k < MAX30102_BUFFER_SIZE - MAX30102_MA4_SIZE; k++) {
        s_an_x[k] = (s_an_x[k] + s_an_x[k + 1] + s_an_x[k + 2] + s_an_x[k + 3]) / 4;
        s_an_y[k] = (s_an_y[k] + s_an_y[k + 1] + s_an_y[k + 2] + s_an_y[k + 3]) / 4;
    }

    ratio_average = 0;
    ratio_count = 0;

    for (k = 0; k < 5; k++) {
        ratio[k] = 0;
    }

    for (k = 0; k < exact_valley_count; k++) {
        if (exact_ir_valley_locs[k] > MAX30102_BUFFER_SIZE) {
            *spo2 = -999;
            *spo2_valid = 0;
            return;
        }
    }

    for (k = 0; k < exact_valley_count - 1; k++) {
        y_dc_max = -16777216;
        x_dc_max = -16777216;
        y_dc_max_idx = exact_ir_valley_locs[k];
        x_dc_max_idx = exact_ir_valley_locs[k];
        if (exact_ir_valley_locs[k + 1] - exact_ir_valley_locs[k] > 10) {
            for (i = exact_ir_valley_locs[k]; i < exact_ir_valley_locs[k + 1]; i++) {
                if (s_an_x[i] > x_dc_max) {
                    x_dc_max = s_an_x[i];
                    x_dc_max_idx = i;
                }
                if (s_an_y[i] > y_dc_max) {
                    y_dc_max = s_an_y[i];
                    y_dc_max_idx = i;
                }
            }

            y_ac = (s_an_y[exact_ir_valley_locs[k + 1]] - s_an_y[exact_ir_valley_locs[k]]) *
                   (y_dc_max_idx - exact_ir_valley_locs[k]);
            y_ac = s_an_y[exact_ir_valley_locs[k]] +
                   y_ac / (exact_ir_valley_locs[k + 1] - exact_ir_valley_locs[k]);
            y_ac = s_an_y[y_dc_max_idx] - y_ac;

            x_ac = (s_an_x[exact_ir_valley_locs[k + 1]] - s_an_x[exact_ir_valley_locs[k]]) *
                   (x_dc_max_idx - exact_ir_valley_locs[k]);
            x_ac = s_an_x[exact_ir_valley_locs[k]] +
                   x_ac / (exact_ir_valley_locs[k + 1] - exact_ir_valley_locs[k]);
            x_ac = s_an_x[y_dc_max_idx] - x_ac;

            nume = (y_ac * x_dc_max) >> 7;
            denom = (x_ac * y_dc_max) >> 7;
            if (denom > 0 && ratio_count < 5 && nume != 0) {
                ratio[ratio_count] = (nume * 20) / denom;
                ratio_count++;
            }
        }
    }

    Maxim_Sort_Ascend(ratio, ratio_count);
    middle_idx = ratio_count / 2;

    if (middle_idx > 1) {
        ratio_average = (ratio[middle_idx - 1] + ratio[middle_idx]) / 2;
    } else {
        ratio_average = ratio[middle_idx];
    }

    if (ratio_average > 2 && ratio_average < 184) {
        spo2_calc = s_spo2_table[ratio_average];
        *spo2 = spo2_calc;
        *spo2_valid = 1;
    } else {
        *spo2 = -999;
        *spo2_valid = 0;
    }
}

esp_err_t MAX30102_Init(void)
{
    esp_err_t ret;
    int32_t i;

    ret = MAX30102_I2C_Init();
    if (ret != ESP_OK) {
        return ret;
    }

    ret = MAX30102_Sensor_Init();
    if (ret != ESP_OK) {
        return ret;
    }

    ESP_LOGI(TAG, "Collecting initial %d samples...", s_buffer_length);
    for (i = 0; i < s_buffer_length; i++) {
        ret = MAX30102_Collect_Sample(&s_red_buffer[i], &s_ir_buffer[i]);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Initial sample %ld failed", (long)i);
            return ret;
        }
    }

    Maxim_HeartRate_And_OxygenSaturation(s_ir_buffer, s_buffer_length, s_red_buffer,
                                         &s_spo2, &s_spo2_valid, &s_heart_rate, &s_hr_valid);
    s_buffer_ready = true;

    ESP_LOGI(TAG, "Initialization complete, HR=%ld(valid=%d), SpO2=%ld(valid=%d)",
             (long)s_heart_rate, s_hr_valid, (long)s_spo2, s_spo2_valid);
    return ESP_OK;
}

esp_err_t MAX30102_Update(void)
{
    esp_err_t ret;
    int32_t i;

    if (!s_buffer_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    for (i = MAX30102_SLIDE_STEP; i < MAX30102_BUFFER_SIZE; i++) {
        s_red_buffer[i - MAX30102_SLIDE_STEP] = s_red_buffer[i];
        s_ir_buffer[i - MAX30102_SLIDE_STEP] = s_ir_buffer[i];
    }

    for (i = MAX30102_BUFFER_SIZE - MAX30102_SLIDE_STEP; i < MAX30102_BUFFER_SIZE; i++) {
        ret = MAX30102_Collect_Sample(&s_red_buffer[i], &s_ir_buffer[i]);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    Maxim_HeartRate_And_OxygenSaturation(s_ir_buffer, s_buffer_length, s_red_buffer,
                                         &s_spo2, &s_spo2_valid, &s_heart_rate, &s_hr_valid);
    return ESP_OK;
}

esp_err_t MAX30102_Get_VitalSigns(MAX30102_vitalSigns_t *result)
{
    if (result == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_buffer_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    result->heart_rate = s_heart_rate;
    result->hr_valid = s_hr_valid;
    result->spo2 = s_spo2;
    result->spo2_valid = s_spo2_valid;
    return ESP_OK;
}

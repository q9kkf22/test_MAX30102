/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */
#include <stdio.h>

#include "MAX30102.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define TAG "MAX30102_MAIN"

#define MEASURE_TASK_PRIORITY                  5
#define PRINT_TASK_PRIORITY                    3
#define MEASURE_TASK_STACK_SIZE                8192
#define PRINT_TASK_STACK_SIZE                  4096
#define MEASURE_INTERVAL_MS                    1000

static QueueHandle_t xVitalSignsQueue = NULL;
static SemaphoreHandle_t xMAX30102Mutex = NULL;

static void task_max30102_measure(void *pvParameters)
{
    MAX30102_vitalSigns_t measResult;
    esp_err_t ret;

    ESP_LOGI(TAG, "Measure task started");

    while (1) {
        if (xSemaphoreTake(xMAX30102Mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
            ret = MAX30102_Update();
            if (ret == ESP_OK) {
                ret = MAX30102_Get_VitalSigns(&measResult);
            }
            xSemaphoreGive(xMAX30102Mutex);

            if (ret == ESP_OK) {
                xQueueOverwrite(xVitalSignsQueue, &measResult);
            } else {
                ESP_LOGW(TAG, "Measurement failed: %s", esp_err_to_name(ret));
            }
        } else {
            ESP_LOGW(TAG, "Failed to acquire MAX30102 mutex");
        }

        vTaskDelay(pdMS_TO_TICKS(MEASURE_INTERVAL_MS));
    }
}

static void task_uart_print(void *pvParameters)
{
    MAX30102_vitalSigns_t receivedData;

    ESP_LOGI(TAG, "Print task started");

    while (1) {
        if (xQueueReceive(xVitalSignsQueue, &receivedData, portMAX_DELAY) == pdTRUE) {
            if (receivedData.hr_valid && receivedData.spo2_valid) {
                printf("HR: %ld BPM, SpO2: %ld%%\r\n",
                       (long)receivedData.heart_rate, (long)receivedData.spo2);
            } else if (receivedData.hr_valid) {
                printf("HR: %ld BPM, SpO2: invalid\r\n", (long)receivedData.heart_rate);
            } else if (receivedData.spo2_valid) {
                printf("HR: invalid, SpO2: %ld%%\r\n", (long)receivedData.spo2);
            } else {
                printf("HR/SpO2: waiting for valid signal (place finger on sensor)\r\n");
            }
        }
    }
}

void app_main(void)
{
    esp_err_t ret;

    ret = MAX30102_Init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "MAX30102 init failed: %s", esp_err_to_name(ret));
        return;
    }

    xMAX30102Mutex = xSemaphoreCreateMutex();
    if (xMAX30102Mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create mutex");
        return;
    }

    xVitalSignsQueue = xQueueCreate(1, sizeof(MAX30102_vitalSigns_t));
    if (xVitalSignsQueue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return;
    }

    xTaskCreate(task_max30102_measure, "max30102_meas", MEASURE_TASK_STACK_SIZE, NULL,
                MEASURE_TASK_PRIORITY, NULL);
    xTaskCreate(task_uart_print, "uart_print", PRINT_TASK_STACK_SIZE, NULL,
                PRINT_TASK_PRIORITY, NULL);
}

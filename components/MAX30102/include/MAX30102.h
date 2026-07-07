#ifndef _MAX30102_H_
#define _MAX30102_H_

#include "esp_err.h"
#include "MAX30102_driver.h"
#include <stdint.h>

// 采样与算法参数（对照 STM32 参考工程）
#define MAX30102_FS                            100
#define MAX30102_BUFFER_SIZE                   (MAX30102_FS * 5)
#define MAX30102_SLIDE_STEP                    100
#define MAX30102_SAMPLE_INTERVAL_MS            (1000 / MAX30102_FS)

// 心率血氧结果结构体
typedef struct {
    int32_t heart_rate;
    int8_t hr_valid;
    int32_t spo2;
    int8_t spo2_valid;
} MAX30102_vitalSigns_t;

// 应用层函数声明
esp_err_t MAX30102_Init(void);
esp_err_t MAX30102_Update(void);
esp_err_t MAX30102_Get_VitalSigns(MAX30102_vitalSigns_t *result);

#endif

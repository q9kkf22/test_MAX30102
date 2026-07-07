#ifndef _MAX30102_DRIVER_H_
#define _MAX30102_DRIVER_H_

#include "esp_err.h"
#include <stdint.h>

#include "sdkconfig.h"

// I2C配置
#define MAX30102_I2C_ADDR                    0x57
#define MAX30102_I2C_MASTER_SCL_IO             CONFIG_I2C_MASTER_SCL
#define MAX30102_I2C_MASTER_SDA_IO             CONFIG_I2C_MASTER_SDA
#define MAX30102_I2C_MASTER_NUM                0
#define MAX30102_I2C_MASTER_FREQ_HZ            CONFIG_I2C_MASTER_FREQUENCY
#define MAX30102_I2C_TIMEOUT_MS                1000

// 器件标识
#define MAX30102_PART_ID                       0x15

// 寄存器地址（对照 MAX30102 datasheet Register Map）
#define MAX30102_REG_INTR_STATUS_1             0x00
#define MAX30102_REG_INTR_STATUS_2             0x01
#define MAX30102_REG_INTR_ENABLE_1             0x02
#define MAX30102_REG_INTR_ENABLE_2             0x03
#define MAX30102_REG_FIFO_WR_PTR               0x04
#define MAX30102_REG_OVF_COUNTER               0x05
#define MAX30102_REG_FIFO_RD_PTR               0x06
#define MAX30102_REG_FIFO_DATA                 0x07
#define MAX30102_REG_FIFO_CONFIG               0x08
#define MAX30102_REG_MODE_CONFIG               0x09
#define MAX30102_REG_SPO2_CONFIG               0x0A
#define MAX30102_REG_LED1_PA                   0x0C
#define MAX30102_REG_LED2_PA                   0x0D
#define MAX30102_REG_PILOT_PA                  0x10
#define MAX30102_REG_MULTI_LED_CTRL1           0x11
#define MAX30102_REG_MULTI_LED_CTRL2           0x12
#define MAX30102_REG_TEMP_INTR                 0x1F
#define MAX30102_REG_TEMP_FRAC                 0x20
#define MAX30102_REG_TEMP_CONFIG               0x21
#define MAX30102_REG_PROX_INT_THRESH           0x30
#define MAX30102_REG_REV_ID                    0xFE
#define MAX30102_REG_PART_ID                   0xFF

// FIFO 18-bit 有效数据掩码
#define MAX30102_FIFO_DATA_MASK                0x03FFFF

// 驱动层函数声明
esp_err_t MAX30102_I2C_Init(void);
esp_err_t MAX30102_Write_Byte(uint8_t reg_addr, uint8_t value);
int16_t MAX30102_Read_Byte(uint8_t reg_addr);
esp_err_t MAX30102_Reset(void);
esp_err_t MAX30102_Sensor_Init(void);
esp_err_t MAX30102_Read_FIFO(uint32_t *red, uint32_t *ir);

#endif

#include "MAX30102_driver.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "MAX30102_DRV"

static i2c_master_bus_handle_t bus_handle;
static i2c_master_dev_handle_t dev_handle;

esp_err_t MAX30102_I2C_Init(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = MAX30102_I2C_MASTER_NUM,
        .sda_io_num = MAX30102_I2C_MASTER_SDA_IO,
        .scl_io_num = MAX30102_I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t ret = i2c_new_master_bus(&bus_config, &bus_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2C bus: %s", esp_err_to_name(ret));
        return ret;
    }

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MAX30102_I2C_ADDR,
        .scl_speed_hz = MAX30102_I2C_MASTER_FREQ_HZ,
    };

    ret = i2c_master_bus_add_device(bus_handle, &dev_config, &dev_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add MAX30102 device: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "I2C initialized successfully");
    return ESP_OK;
}

esp_err_t MAX30102_Write_Byte(uint8_t reg_addr, uint8_t value)
{
    uint8_t write_buf[2] = {reg_addr, value};

    esp_err_t ret = i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf),
                                        MAX30102_I2C_TIMEOUT_MS / portTICK_PERIOD_MS);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C write failed: reg=0x%02X, val=0x%02X, err=%s",
                 reg_addr, value, esp_err_to_name(ret));
    }

    return ret;
}

int16_t MAX30102_Read_Byte(uint8_t reg_addr)
{
    uint8_t data = 0;

    esp_err_t ret = i2c_master_transmit_receive(dev_handle, &reg_addr, 1, &data, 1,
                                                MAX30102_I2C_TIMEOUT_MS / portTICK_PERIOD_MS);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C read failed: reg=0x%02X, err=%s",
                 reg_addr, esp_err_to_name(ret));
        return -1;
    }

    return data;
}

esp_err_t MAX30102_Reset(void)
{
    esp_err_t ret = MAX30102_Write_Byte(MAX30102_REG_MODE_CONFIG, 0x40);
    if (ret != ESP_OK) {
        return ret;
    }

    for (int i = 0; i < 100; i++) {
        int16_t mode = MAX30102_Read_Byte(MAX30102_REG_MODE_CONFIG);
        if (mode < 0) {
            return ESP_FAIL;
        }
        if ((mode & 0x40) == 0) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    ESP_LOGE(TAG, "Reset timeout");
    return ESP_ERR_TIMEOUT;
}

esp_err_t MAX30102_Sensor_Init(void)
{
    esp_err_t ret;
    int16_t part_id;

    ret = MAX30102_Reset();
    if (ret != ESP_OK) {
        return ret;
    }

    part_id = MAX30102_Read_Byte(MAX30102_REG_PART_ID);
    if (part_id != MAX30102_PART_ID) {
        ESP_LOGE(TAG, "Invalid PART_ID: 0x%02X (expected 0x%02X)", part_id, MAX30102_PART_ID);
        return ESP_ERR_NOT_FOUND;
    }

    // 配置序列对照 STM32 参考工程 MAX30102_Init()
    ret = MAX30102_Write_Byte(MAX30102_REG_INTR_ENABLE_1, 0xC0);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_INTR_ENABLE_2, 0x00);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_FIFO_WR_PTR, 0x00);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_OVF_COUNTER, 0x00);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_FIFO_RD_PTR, 0x00);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_FIFO_CONFIG, 0x0F);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_MODE_CONFIG, 0x03);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_SPO2_CONFIG, 0x27);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_LED1_PA, 0x24);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_LED2_PA, 0x24);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = MAX30102_Write_Byte(MAX30102_REG_PILOT_PA, 0x7F);
    if (ret != ESP_OK) {
        return ret;
    }

    ESP_LOGI(TAG, "Sensor configured, PART_ID=0x%02X", part_id);
    return ESP_OK;
}

esp_err_t MAX30102_Read_FIFO(uint32_t *red, uint32_t *ir)
{
    uint8_t fifo_data[6];
    uint32_t red_val = 0;
    uint32_t ir_val = 0;

    if (red == NULL || ir == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    // 读并清除中断状态寄存器
    if (MAX30102_Read_Byte(MAX30102_REG_INTR_STATUS_1) < 0) {
        return ESP_FAIL;
    }
    if (MAX30102_Read_Byte(MAX30102_REG_INTR_STATUS_2) < 0) {
        return ESP_FAIL;
    }

    uint8_t reg_addr = MAX30102_REG_FIFO_DATA;

    esp_err_t ret = i2c_master_transmit_receive(dev_handle, &reg_addr, 1,
                                                fifo_data, sizeof(fifo_data),
                                                MAX30102_I2C_TIMEOUT_MS / portTICK_PERIOD_MS);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FIFO read failed: %s", esp_err_to_name(ret));
        return ret;
    }

    red_val = ((uint32_t)fifo_data[0] << 16) | ((uint32_t)fifo_data[1] << 8) | fifo_data[2];
    ir_val = ((uint32_t)fifo_data[3] << 16) | ((uint32_t)fifo_data[4] << 8) | fifo_data[5];

    *red = red_val & MAX30102_FIFO_DATA_MASK;
    *ir = ir_val & MAX30102_FIFO_DATA_MASK;

    return ESP_OK;
}

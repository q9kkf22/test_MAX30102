idf_component_register(SRCS "MAX30102.c" "MAX30102_driver.c"
                    INCLUDE_DIRS "include"
                    REQUIRES esp_driver_i2c freertos)

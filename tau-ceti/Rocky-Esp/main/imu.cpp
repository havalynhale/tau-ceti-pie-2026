#include "imu.h"
#include "rocky_config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

extern "C"
{
#include "i2cdev.h"
}

static i2c_dev_t imu = {};
static bool ok = false;
static int failsInARow = 0;
static const int MAX_FAILS_IN_A_ROW = 20; // ~0.4 s of bad reads then give up

static bool wr(uint8_t reg, uint8_t val)
{
    return i2c_dev_write_reg(&imu, reg, &val, 1) == ESP_OK;
}

bool imu_init()
{
    imu.port = I2C_NUM_1; // PCA is on 0
    imu.addr = IMU_ADDR;
    imu.cfg.sda_io_num = (gpio_num_t)IMU_SDA;
    imu.cfg.scl_io_num = (gpio_num_t)IMU_SCL;
    imu.cfg.sda_pullup_en = 1; // got random NACKs without these
    imu.cfg.scl_pullup_en = 1;
    imu.cfg.master.clk_speed = 50000; // slow but handles servo noise better
    if (i2c_dev_create_mutex(&imu) != ESP_OK)
        return false;

    // check its even there first so it doesnt hang
    if (i2c_dev_check_present(&imu) != ESP_OK)
        return false;

    uint8_t who = 0;
    if (i2c_dev_read_reg(&imu, 0x75, &who, 1) != ESP_OK)
        return false;
    wr(0x6B, 0x80); // reset
    vTaskDelay(pdMS_TO_TICKS(100));
    wr(0x6B, 0x01); // wake up
    vTaskDelay(pdMS_TO_TICKS(50));
    wr(0x1A, 0x03); // gyro low pass
    wr(0x1C, 0x00); // +-2 g
    if (who != 0x68)
        wr(0x1D, 0x03); // 6500 needs this one too
    vTaskDelay(pdMS_TO_TICKS(50));

    ok = true;
    failsInARow = 0;
    float a[3];
    for (int tries = 0; tries < 5; tries++) // js has to answer once
        if (imu_accel(a))
            return true;
    ok = false;
    return false;
}

bool imu_ok()
{
    return ok;
}

bool imu_accel(float r[3])
{
    if (!ok)
        return false;
    uint8_t b[6];
    if (i2c_dev_read_reg(&imu, 0x3B, b, 6) != ESP_OK)
    {
        // one bad read is fine, only give up if it keeps failing
        if (++failsInARow >= MAX_FAILS_IN_A_ROW)
        {
            ok = false;
            ESP_LOGE("imu", "IMU stopped answering (%d bad reads in a row): tip-stop off. i = try again.", failsInARow);
        }
        return false;
    }
    failsInARow = 0;
    float s[3];
    for (int k = 0; k < 3; k++)
        s[k] = (int16_t)((b[2 * k] << 8) | b[2 * k + 1]) / 16384.0f;
    for (int k = 0; k < 3; k++)
        r[k] = IMU_SIGN[k] * s[IMU_MAP[k]]; // fixes how its mounted, see rocky_config.h
    return true;
}

#include "servos.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_log.h"

extern "C"
{
#include "i2cdev.h"
#include "pca9685.h"
}

static i2c_dev_t pwm = {};

#define SERVO_FREQ 300 // tried 50, way more jitter
#define SERVOMIN 500
#define SERVOMAX 2500
#define ANGLE_MIN 0
#define ANGLE_MAX 180
#define SERVO_RANGE_DEG 180.0

#define OSC_FREQ 27246174.208 // measured 302.359 Hz on the saleae, x 4096 x 22

static uint16_t usToTicks(float us)
{
    int prescale = (int)(OSC_FREQ / (4096.0 * SERVO_FREQ) + 0.5 - 1);
    float period_us = 1e6 * 4096.0 * (prescale + 1) / OSC_FREQ;
    return us * 4096.0 / period_us;
}

static const uint16_t TICK_MIN = usToTicks(SERVOMIN);
static const uint16_t TICK_MAX = usToTicks(SERVOMAX);

const uint8_t Legs[4][3] = {{13, 12, 4}, {9, 11, 14}, {10, 6, 5}, {8, 7, 0}}; // hip, shoulder, knee

const uint8_t Hip[4] = {Legs[0][0], Legs[1][0], Legs[2][0], Legs[3][0]};
const uint8_t Shoulders[4] = {Legs[0][1], Legs[1][1], Legs[2][1], Legs[3][1]};
const uint8_t Knee[4] = {Legs[0][2], Legs[1][2], Legs[2][2], Legs[3][2]};

void servos_init()
{
    ESP_ERROR_CHECK(i2cdev_init());
    ESP_ERROR_CHECK(pca9685_init_desc(&pwm, 0x40, I2C_NUM_0, GPIO_NUM_13, GPIO_NUM_14)); // SDA 13, SCL 14 (imu is on 21/22)

    // same as what arduino did
    pwm.cfg.master.clk_speed = 100000;
    pwm.cfg.sda_pullup_en = 1;
    pwm.cfg.scl_pullup_en = 1;
    ESP_ERROR_CHECK(pca9685_init(&pwm));

    // library thinks the clock is 25 MHz so gotta set this ourselves
    int prescale = (int)(OSC_FREQ / (4096.0 * SERVO_FREQ) + 0.5 - 1);
    ESP_ERROR_CHECK(pca9685_set_prescaler(&pwm, prescale));
    vTaskDelay(pdMS_TO_TICKS(10));
    // adafruit does this for u, this library doesnt
    ESP_ERROR_CHECK(pca9685_restart(&pwm));
}

void writeAngle(int ch, float a)
{
    a = a < ANGLE_MIN ? ANGLE_MIN : (a > ANGLE_MAX ? ANGLE_MAX : a); // constrain
    uint16_t t = TICK_MIN + (a / SERVO_RANGE_DEG) * (TICK_MAX - TICK_MIN);
    pca9685_set_pwm_value(&pwm, ch, t);
}

void servos_set_ticks(int ch, uint16_t ticks)
{
    ESP_ERROR_CHECK(pca9685_set_pwm_value(&pwm, ch, ticks));
}

void servos_relax()
{
    // no ESP_ERROR_CHECK here !! if it crashes the esp reboots but the servos stay on
    for (int i = 0; i < 3; i++)
        if (pca9685_set_pwm_value(&pwm, PCA9685_CHANNEL_ALL, 0) == ESP_OK) // 0 = off
            return;
    ESP_LOGE("servos", "RELAX FAILED: unplug servo power!");
}

void servos_turn_on()
{
}

void servos_debug_dump()
{
    uint8_t mode1 = 0, mode2 = 0, pre = 0, led1[4] = {};
    ESP_ERROR_CHECK(i2c_dev_read_reg(&pwm, 0x00, &mode1, 1)); // MODE1
    ESP_ERROR_CHECK(i2c_dev_read_reg(&pwm, 0x01, &mode2, 1)); // MODE2
    ESP_ERROR_CHECK(i2c_dev_read_reg(&pwm, 0xFE, &pre, 1)); // prescale
    ESP_ERROR_CHECK(i2c_dev_read_reg(&pwm, 0x0A, led1, 4)); // channel 1 on/off ticks
    ESP_LOGI("pca", "MODE1=0x%02X (SLEEP=%d, AI=%d, RESTART=%d)  MODE2=0x%02X  PRESCALE=%d",
             mode1, (mode1 >> 4) & 1, (mode1 >> 5) & 1, (mode1 >> 7) & 1, mode2, pre);
    ESP_LOGI("pca", "LED1 on=%d off=%d", led1[0] | ((led1[1] & 0x0F) << 8), led1[2] | ((led1[3] & 0x0F) << 8));
}

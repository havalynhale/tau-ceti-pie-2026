// main loop + all the typed commands

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_log.h"
#include "servos.h"
#include "gait.h"
#include "imu.h"
#include "wifi.h"
#include <math.h>

// i = check the imu, works even if USE_IMU is false
static void imuCheck()
{
    if (!imu_ok() && !imu_init())
    {
        printf("IMU: NO ANSWER at 0x68 on SDA 21 / SCL 22. Check its power (3.3V + GND) and wiring.\n");
        return;
    }
    printf("IMU: answered. Readings for 3 s (hold the robot still, then tilt it):\n");
    int bad = 0;
    for (int n = 0; n < 15; n++)
    {
        float a[3];
        if (!imu_accel(a))
        {
            bad++;
            if (!imu_ok())
            {
                printf("IMU: stopped answering (loose wire?)\n");
                return;
            }
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        float mag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
        float roll = atan2f(a[1], a[2]) * 180.0f / (float)M_PI;
        float pitch = atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])) * 180.0f / (float)M_PI;
        printf("  x %+.2f  y %+.2f  z %+.2f g   |a| %.2f   roll %+5.1f  pitch %+5.1f\n",
               a[0], a[1], a[2], mag, roll, pitch);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (bad)
        printf("%d of 15 reads failed (noise on the IMU wires?)\n", bad);
    printf("Good: still and level -> z near +1.00, |a| near 1.00, roll/pitch near 0.\n"
           "      nose down -> pitch +,  left side down -> roll -.\n");
}

static void help()
{
    printf("\nCommands (type, then Enter):\n"
           "  g  stand (IK pose)        s  stop walking\n"
           "  w  walk forward   b  backward   q / e  turn left / right   a / d  sideways left / right\n"
           "  +  faster    -  slower    ]  longer steps    [  shorter steps    z  z pose\n"
           "  p  rest pose from limp, one servo at a time (do this first after power-on or x)\n"
           "  r  rest from standing (crouch and hold; g = stand back up)\n"
           "  i  IMU check (prints a few readings)\n"
           "  v  print every joint's current angle\n"
           "  k  'Rocky is level now' (check with a phone first): IMU remembers it\n"
           "  l  auto-level: stand on the IMU's level (after g), prints STAND_TRIM to paste\n"
           "  c  measure centre of mass (stand first, ~4 min)\n"
           "  1 wiggle   4 circle   5 dance   (stand first; feet stay down)\n"
           "  hip/shoulder/knee <leg 1-4> <angle>   e.g. knee 2 90\n"
           "  x  EMERGENCY: all servos limp (works any time, no Enter needed)\n"
           "While moving, x / s / + / - / [ / ] and the direction keys work instantly without Enter.\n\n");
}

// runs after u press enter
static void runCommand(const char *line)
{
    if (strcmp(line, "g") == 0)
        stand();
    else if (strlen(line) == 1 && strchr("wbqead", line[0]))
        walk_start(line[0]);
    else if (strcmp(line, "s") == 0)
        walk_stop();
    else if (strcmp(line, "+") == 0 || strcmp(line, "=") == 0)
        gait_speed(true);
    else if (strcmp(line, "-") == 0)
        gait_speed(false);
    else if (strcmp(line, "]") == 0 || strcmp(line, "[") == 0)
        gait_stride(line[0] == ']');
    else if (strcmp(line, "p") == 0)
        start_pose();
    else if (strcmp(line, "z") == 0)
        z_pose();
    else if (strcmp(line, "i") == 0)
        imuCheck();
    else if (strcmp(line, "c") == 0)
        com_measure();
    else if (strcmp(line, "r") == 0)
        rest_pose();
    else if (strcmp(line, "k") == 0)
        calibrate_level();
    else if (strcmp(line, "l") == 0)
        auto_level();
    else if (strcmp(line, "v") == 0)
        gait_print_angles();
    else if (strlen(line) == 1 && strchr("145", line[0]))
        fun_pose(line[0] - '0');
    else
    {
        char joint[16];
        int leg;
        float angle;
        int ch = -1;
        if (sscanf(line, "%15s %d %f", joint, &leg, &angle) == 3 && leg >= 1 && leg <= 4)
        {
            if (strcasecmp(joint, "hip") == 0)
                ch = Hip[leg - 1];
            else if (strcasecmp(joint, "shoulder") == 0)
                ch = Shoulders[leg - 1];
            else if (strcasecmp(joint, "knee") == 0)
                ch = Knee[leg - 1];
        }
        if (ch >= 0)
        {
            gait_write(ch, angle);
            printf("%s %d (ch %d) -> %.1f deg\n", joint, leg, ch, angle);
        }
        else
        {
            help();
        }
    }
}

// setup + loop but esp idf
extern "C" void app_main(void)
{
    // serial goes first so x always works
    uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
    uart_vfs_dev_use_driver(UART_NUM_0); // so prints dont come out garbled

    esp_log_level_set("i2c.common", ESP_LOG_ERROR); // hides the annoying gpio warnings

    servos_init();
    gait_init(); // imu too if its on
    wifi_start(); // phone remote

    // nothing moves on boot until u type something
    // if u js reflashed, the servos still hold their last angle bc the PCA stays powered
    printf("Ready. Nothing moves until you say so: p = rest pose (then g = stand).\n");
    help();

    char line[32];
    int len = 0;
    while (true)
    {
        uint8_t c;
        if (uart_read_bytes(UART_NUM_0, &c, 1, pdMS_TO_TICKS(10)) > 0 || remote_read(&c)) // serial or phone
        {
            if (c == 'x' || c == 'X') // x = go limp rn, no enter needed
            {
                printf("\n");
                gait_relax();
                len = 0;
            }
            else if (c == 0x08 || c == 0x7F) // backspace
            {
                if (len > 0)
                {
                    len--;
                    printf("\b \b");
                    fflush(stdout);
                }
            }
            else if (c == '\r' || c == '\n') // enter
            {
                if (len > 0) // enter can send \r and \n so skip the empty one
                {
                    printf("\n");
                    line[len] = '\0';
                    len = 0;
                    runCommand(line);
                }
            }
            else if (c >= ' ' && c <= '~' && len < (int)sizeof(line) - 1) // normal key, save it and show it
            {
                line[len++] = c;
                putchar(c);
                fflush(stdout);
            }
        }

        gait_update(); // does the next step if walking
    }
}

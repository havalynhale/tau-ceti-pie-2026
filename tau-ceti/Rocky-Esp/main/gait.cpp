// IK, standing and walking. numbers are in rocky_config.h
#include "gait.h"
#include "servos.h"
#include "imu.h"
#include "wifi.h"
#include "rocky_config.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "driver/uart.h"

// arduino functions esp idf doesnt have
static uint32_t millis() { return (uint32_t)(esp_timer_get_time() / 1000); }
static void delayMs(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
static float rad(float d) { return d * (float)M_PI / 180.0f; }
static float deg(float r) { return r * 180.0f / (float)M_PI; }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

struct Vec3
{
    float x, y, z;
};
struct Joints // servo angles for one leg
{
    float hip, joint, foot;
    bool ok;
    const char *why;
};
struct QPlan
{
    int L;
    float d[4][2]; // how far each foot slides back
    float f0[4][2]; // where the feet start
    float st[2], land[2], end[2]; // moving foot: lift, land, end
    float b0[2], bA[2], bB[2]; // sway: start, lift, land
};

static bool standing = false, relaxed = false, walking = false, stopRequested = false, inGait = false;
static bool crouched = false;
// vx forward/back, vy left/right, wz turn left/right
static float walkVx = 1, walkVy = 0, walkWz = 0;
static const char *walkName = "forward";
static Vec3 offsetNow[4] = {};
static float fx[4] = {}, fy[4] = {};
static int phase = 0;
static float qMs = STEP_MS_START;
static float strideNow = STRIDE;
static float bsNow[2] = {0, 0}; // body sway rn (mm)

// last angle for each channel, -1 = dont know
static float lastAngle[16] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};

static Vec3 standTarget(int i);
static void requestStop();

static void setAngle(int ch, float a)
{
    writeAngle(ch, a);
    lastAngle[ch] = a;
}

// runs during every move so the keys still work
static void pollBusy()
{
    uint8_t c;
    while (uart_read_bytes(UART_NUM_0, &c, 1, 0) > 0 || remote_read(&c)) // serial or phone
    {
        if (c == 'x' || c == 'X')
            gait_relax();
        else if (c == 's' || c == 'S')
            requestStop();
        else if (c == '+' || c == '=' || c == '-')
            gait_speed(c != '-');
        else if (c == ']' || c == '[')
            gait_stride(c == ']');
        else if (walking && strchr("wbqead", c))
            walk_start(c);
    }
}

static float tRoll = 0, tPitch = 0; // tilt in deg
static float refRoll = 0, refPitch = 0; // tilt when we started watching
static float peakTilt = 0; // most it tipped
static float watchUx = 0, watchUy = 0; // points at the lifted foot

static float tiltAny()
{
    return sqrtf((tRoll - refRoll) * (tRoll - refRoll) + (tPitch - refPitch) * (tPitch - refPitch));
}
// how far its tipping toward the lifted foot
static float tiltNow()
{
    if (watchUx == 0 && watchUy == 0)
        return tiltAny();
    float dp = tPitch - refPitch, dr = tRoll - refRoll;
    return dp * watchUx - dr * watchUy;
}
static void imuUpdate()
{
    float a[3];
    if (!imu_accel(a))
        return;
    float r = deg(atan2f(a[1], a[2]));
    float p = deg(atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])));
    tRoll += 0.12f * (r - tRoll);
    tPitch += 0.12f * (p - tPitch);
    float t = tiltNow();
    if (t > peakTilt)
        peakTilt = t;
}
static void watchFromHere(int L)
{
    refRoll = tRoll;
    refPitch = tPitch;
    peakTilt = 0;
    Vec3 s = standTarget(L);
    float n = sqrtf(s.x * s.x + s.y * s.y);
    watchUx = s.x / n;
    watchUy = s.y / n;
}

void gait_init()
{
    if (!USE_IMU)
    {
        printf("IMU off (USE_IMU = false in rocky_config.h): no automatic tip-stop, watch the robot.\n");
        return;
    }
    if (imu_init())
    {
        float a[3];
        if (imu_accel(a))
        {
            tRoll = deg(atan2f(a[1], a[2]));
            tPitch = deg(atan2f(-a[0], sqrtf(a[1] * a[1] + a[2] * a[2])));
        }
        printf("IMU ok.\n");
    }
    else
    {
        printf("IMU NOT FOUND: no automatic tip-stop, watch the robot.\n");
    }
}

static Vec3 hipPosition(int i)
{
    float V = rad(LEG_ANGLE[i]);
    return {R_BODY * cosf(V), R_BODY * sinf(V), 0};
}
static Vec3 addVec(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static bool inRange(float a) { return a >= ANGLE_MIN && a <= ANGLE_MAX; }

static Joints legIK(int i, Vec3 P)
{
    Joints s;
    s.ok = true;
    s.why = "";
    Vec3 h = hipPosition(i);
    Vec3 v = {P.x - h.x, P.y - h.y, P.z - h.z};
    float rh = sqrtf(v.x * v.x + v.y * v.y);
    if (rh < MIN_HIP_DIST)
    {
        s.ok = false;
        s.why = "foot too close to hip axis";
    }
    float yaw = deg(atan2f(v.y, v.x)) - LEG_ANGLE[i];
    while (yaw > 180)
        yaw -= 360;
    while (yaw < -180)
        yaw += 360;
    float r = rh - COXA, y = v.z;
    float d = sqrtf(r * r + y * y);
    if (d > MAX_REACH) // too far so pull the foot in
    {
        r *= MAX_REACH / d;
        y *= MAX_REACH / d;
        d = MAX_REACH;
    }
    if (s.ok && !(d >= fabsf(L1 - L2) && d <= L1 + L2))
    {
        s.ok = false;
        s.why = "out of reach";
    }
    float c = clampf((d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2), -1.0f, 1.0f);
    float tK = acosf(c);
    float tT = atan2f(y, r) + atan2f(L2 * sinf(tK), L1 + L2 * cosf(tK));
    s.hip = HIP_OFF[i] + HIP_SIGN[i] * yaw * HIP_SCALE[i];
    s.joint = JOINT_OFF[i] + JOINT_SIGN * deg(tT) * JOINT_SCALE;
    s.foot = FOOT_OFF[i] + FOOT_SIGN * deg(tK) * FOOT_SCALE; // 270 deg servos
    if (s.ok && fabsf(yaw) > MAX_YAW)
    {
        s.ok = false;
        s.why = "hip turn too big";
    }
    if (s.ok && !(inRange(s.hip) && inRange(s.joint) && inRange(s.foot)))
    {
        s.ok = false;
        s.why = "servo out of range";
    }
    if (s.ok && s.joint > SHOULDER_MAX[i])
    {
        s.ok = false;
        s.why = "thigh would hit the casing";
    }
    return s;
}

// v, also prints the offsets to paste if u hand tuned the stand
void gait_print_angles()
{
    printf("Last angle sent (-1 = unknown / limp):\n");
    printf("         hip     shoulder  knee\n");
    for (int i = 0; i < 4; i++)
        printf("  leg %d  %6.1f  %6.1f  %6.1f\n", i + 1, lastAngle[Hip[i]], lastAngle[Shoulders[i]], lastAngle[Knee[i]]);

    float ho[4], jo[4], fo[4];
    bool ok = true;
    for (int i = 0; i < 4; i++)
    {
        Joints s = legIK(i, standTarget(i));
        float h = lastAngle[Hip[i]], j = lastAngle[Shoulders[i]], k = lastAngle[Knee[i]];
        if (!s.ok || h < 0 || j < 0 || k < 0)
            ok = false;
        ho[i] = h - (s.hip - HIP_OFF[i]); // angle minus what g adds
        jo[i] = j - (s.joint - JOINT_OFF[i]);
        fo[i] = k - (s.foot - FOOT_OFF[i]);
    }
    if (!ok)
    {
        printf("(Offsets not shown: some joint position is unknown.)\n");
        return;
    }
    printf("If this is your tuned STAND pose (thigh axis ~%.0f mm up), these offsets make g match it:\n", STAND_H);
    printf("const float HIP_OFF[4] = {%.1f, %.1f, %.1f, %.1f};\n", ho[0], ho[1], ho[2], ho[3]);
    printf("const float JOINT_OFF[4] = {%.1f, %.1f, %.1f, %.1f};\n", jo[0], jo[1], jo[2], jo[3]);
    printf("const float FOOT_OFF[4] = {%.1f, %.1f, %.1f, %.1f};\n", fo[0], fo[1], fo[2], fo[3]);
}

// height trim per corner, l changes it
static float trimNow[4] = {STAND_TRIM[0], STAND_TRIM[1], STAND_TRIM[2], STAND_TRIM[3]};

static Vec3 standTarget(int i)
{
    Vec3 h = hipPosition(i);
    float a = rad(LEG_ANGLE[i] + STAND_SWING[i]);
    float out = COXA + STAND_R;
    return {h.x + out * cosf(a), h.y + out * sinf(a), -(STAND_H + trimNow[i])};
}

static void writeLeg(int i, const Joints &s)
{
    if (relaxed)
        return;
    setAngle(Hip[i], s.hip);
    setAngle(Shoulders[i], s.joint);
    setAngle(Knee[i], s.foot);
}

void gait_write(int ch, float a)
{
    relaxed = false;
    setAngle(ch, a);
}

void gait_relax()
{
    servos_relax();
    relaxed = true;
    standing = walking = stopRequested = inGait = crouched = false;
    phase = 0;
    bsNow[0] = bsNow[1] = 0;
    for (int i = 0; i < 4; i++)
    {
        fx[i] = fy[i] = 0;
        offsetNow[i] = {0, 0, 0};
    }
    for (int ch = 0; ch < 16; ch++)
        lastAngle[ch] = -1; // limp so we dont know where they are
    printf("RELAXED. All servos limp. g = stand, p = start pose.\n");
}

void gait_speed(bool faster)
{
    qMs = clampf(qMs + (faster ? -STEP_MS_INC : STEP_MS_INC), STEP_MS_MIN, STEP_MS_MAX);
    // 4 steps = one cycle
    printf("Speed: %.0f ms per step, about %.0f mm/s%s\n", qMs, strideNow / (4 * qMs / 1000.0f),
           qMs <= STEP_MS_MIN ? "  (fastest)" : qMs >= STEP_MS_MAX ? "  (slowest)" : "");
}

// starts on the next step
void gait_stride(bool longer)
{
    strideNow = clampf(strideNow + (longer ? STRIDE_INC : -STRIDE_INC), STRIDE_MIN, STRIDE_MAX);
    printf("Stride: %.0f mm per cycle (sideways capped at %.0f), about %.0f mm/s%s\n", strideNow, SIDE_STRIDE_MAX,
           strideNow / (4 * qMs / 1000.0f),
           strideNow <= STRIDE_MIN ? "  (shortest)" : strideNow >= STRIDE_MAX ? "  (longest)" : "");
}

static void requestStop()
{
    if (walking && !stopRequested)
    {
        stopRequested = true;
        printf("Stopping after this step...\n");
    }
}

// delay but x and s still work, false if it went limp
static bool waitBusy(int ms)
{
    uint32_t start = millis();
    while (millis() - start < (uint32_t)ms)
    {
        pollBusy();
        if (relaxed)
            return false;
        delayMs(20);
    }
    return true;
}

// slides all the feet to a new spot, stops early if it tips past tipLimit
static bool rampFeet(Vec3 to[4], uint32_t ms, float tipLimit = 0)
{
    Vec3 from[4];
    for (int i = 0; i < 4; i++)
        from[i] = offsetNow[i];
    uint32_t start = millis();
    while (true)
    {
        float f = (millis() - start) / (float)ms;
        if (f > 1)
            f = 1;
        for (int i = 0; i < 4; i++)
        {
            Vec3 o = {from[i].x + (to[i].x - from[i].x) * f,
                      from[i].y + (to[i].y - from[i].y) * f,
                      from[i].z + (to[i].z - from[i].z) * f};
            Joints s = legIK(i, addVec(standTarget(i), o));
            if (s.ok)
            {
                writeLeg(i, s);
                offsetNow[i] = o;
            }
        }
        imuUpdate();
        pollBusy();
        if (relaxed)
            return false;
        if (tipLimit > 0 && tiltNow() > tipLimit)
            return false;
        if (f >= 1)
            break;
        delayMs(20);
    }
    return true;
}

// which way to lean so it doesnt fall when a foot lifts
static int diagonalPartner(int leg) { return (leg == 0) ? 3 : (leg == 3) ? 0 : (leg == 1) ? 2 : 1; }

static Vec3 bodyShiftDir(int lift)
{
    int partner = diagonalPartner(lift);
    int a = -1, b = -1;
    for (int k = 0; k < 4; k++)
    {
        if (k == lift || k == partner)
            continue;
        if (a < 0)
            a = k;
        else
            b = k;
    }
    Vec3 A_ = standTarget(a), B_ = standTarget(b), P_ = standTarget(partner);
    float ex = B_.x - A_.x, ey = B_.y - A_.y;
    float L = sqrtf(ex * ex + ey * ey);
    float nx = -ey / L, ny = ex / L;
    if ((P_.x - A_.x) * nx + (P_.y - A_.y) * ny < 0)
    {
        nx = -nx;
        ny = -ny;
    }
    return {nx, ny, 0};
}

static float triMargin(float qx, float qy, const float tx[3], const float ty[3])
{
    float best = 1e9;
    for (int k = 0; k < 3; k++)
    {
        int a = k, b = (k + 1) % 3, o = (k + 2) % 3;
        float ex = tx[b] - tx[a], ey = ty[b] - ty[a];
        float L = sqrtf(ex * ex + ey * ey);
        float nx = -ey / L, ny = ex / L;
        if ((tx[o] - tx[a]) * nx + (ty[o] - ty[a]) * ny < 0)
        {
            nx = -nx;
            ny = -ny;
        }
        best = fminf(best, (qx - tx[a]) * nx + (qy - ty[a]) * ny);
    }
    return best;
}

// walking: one leg at a time, body keeps moving and leans away from the lifted foot
// checks every step before moving, if it cant reach it moves the body less
static const float S0 = 0.40f, S1 = 0.90f; // foot is up from 40% to 90% of the step
static const float SWING_MOVE = 0.25f; // how much the body moves while a foot is up

static float ease(float a)
{
    a = clampf(a, 0.0f, 1.0f);
    return (1 - cosf((float)M_PI * a)) / 2;
}

static float prog(float u) // body progress 0 to 1, slower when a foot is up
{
    float a = (1 - SWING_MOVE) / (S0 + (1 - S1));
    float b = SWING_MOVE / (S1 - S0);
    if (u <= S0)
        return a * u;
    if (u <= S1)
        return a * S0 + b * (u - S0);
    return a * S0 + SWING_MOVE + a * (u - S1);
}

static void qFoot(const QPlan &p, int i, float u, float &x, float &y, float &z)
{
    z = 0;
    if (i != p.L || u <= S0)
    {
        x = p.f0[i][0] - p.d[i][0] * prog(u);
        y = p.f0[i][1] - p.d[i][1] * prog(u);
        return;
    }
    if (u >= S1)
    {
        float t = prog(u) - prog(S1);
        x = p.land[0] - p.d[i][0] * t;
        y = p.land[1] - p.d[i][1] * t;
        return;
    }
    float a = (u - S0) / (S1 - S0), e = ease(a);
    x = p.st[0] + (p.land[0] - p.st[0]) * e;
    y = p.st[1] + (p.land[1] - p.st[1]) * e;
    z = LIFT * sqrtf(fmaxf(0.0f, sinf((float)M_PI * a))); // goes up fast so it doesnt drag
}

static Vec3 qOffset(const QPlan &p, int i, float u)
{
    float x, y, z, b[2];
    qFoot(p, i, u, x, y, z);
    if (u <= S0)
    {
        float e = ease(u / S0);
        b[0] = p.b0[0] + (p.bA[0] - p.b0[0]) * e;
        b[1] = p.b0[1] + (p.bA[1] - p.b0[1]) * e;
    }
    else if (u <= S1)
    {
        float a = (u - S0) / (S1 - S0);
        b[0] = p.bA[0] + (p.bB[0] - p.bA[0]) * a;
        b[1] = p.bA[1] + (p.bB[1] - p.bA[1]) * a;
    }
    else
    {
        b[0] = p.bB[0];
        b[1] = p.bB[1];
    }
    if (u > S0 && u < S1 && i != p.L && i != diagonalPartner(p.L))
        z = -SAG_COMP * clampf(2 * sinf((float)M_PI * (u - S0) / (S1 - S0)), 0.0f, 1.0f);
    return {x - b[0], y - b[1], z};
}

static float qMargin(const QPlan &p, Vec3 n, float t, float u)
{
    float tx[3], ty[3];
    int j = 0;
    for (int k = 0; k < 4; k++)
    {
        if (k == p.L)
            continue;
        float x, y, z;
        qFoot(p, k, u, x, y, z);
        Vec3 s = standTarget(k);
        tx[j] = s.x + x;
        ty[j] = s.y + y;
        j++;
    }
    return triMargin(COM_X + n.x * t, COM_Y + n.y * t, tx, ty);
}

static float qNeed(const QPlan &p, Vec3 n, float u) // smallest lean that works, -1 if none
{
    for (int j = 0; j <= 160; j++)
        if (qMargin(p, n, j * 0.5f, u) >= LEG_MARGIN[p.L])
            return j * 0.5f;
    return -1;
}

static bool qBuild(QPlan &p, int L, float c[4][2], float k, const float end[2])
{
    p.L = L;
    for (int i = 0; i < 4; i++)
    {
        p.d[i][0] = c[i][0] * k / 4;
        p.d[i][1] = c[i][1] * k / 4;
        p.f0[i][0] = fx[i];
        p.f0[i][1] = fy[i];
    }
    p.end[0] = end[0];
    p.end[1] = end[1];
    p.st[0] = fx[L] - p.d[L][0] * prog(S0);
    p.st[1] = fy[L] - p.d[L][1] * prog(S0);
    p.land[0] = end[0] + p.d[L][0] * (1 - prog(S1));
    p.land[1] = end[1] + p.d[L][1] * (1 - prog(S1));
    p.b0[0] = bsNow[0];
    p.b0[1] = bsNow[1];

    Vec3 n = bodyShiftDir(L);
    float tA = qNeed(p, n, S0), tB = qNeed(p, n, S1);
    if (tA < 0 || tB < 0)
        return false;
    float pad = -1;
    for (int j = 0; j <= 40 && pad < 0; j++) // check the middle of the step too
    {
        float pp = j * 0.5f;
        bool ok = true;
        for (int q = 0; q <= 10 && ok; q++)
            ok = qMargin(p, n, tA + (tB - tA) * q / 10.0f + pp, S0 + (S1 - S0) * q / 10.0f) >= LEG_MARGIN[p.L];
        if (ok)
            pad = pp;
    }
    if (pad < 0)
        return false;
    p.bA[0] = n.x * (tA + pad);
    p.bA[1] = n.y * (tA + pad);
    p.bB[0] = n.x * (tB + pad);
    p.bB[1] = n.y * (tB + pad);

    for (int q = 0; q <= 30; q++) // can every leg actually reach
        for (int i = 0; i < 4; i++)
            if (!legIK(i, addVec(standTarget(i), qOffset(p, i, q / 30.0f))).ok)
                return false;
    return true;
}

// does the step
static bool qRun(const QPlan &p, uint32_t ms)
{
    uint32_t start = millis();
    bool watching = false;
    while (true)
    {
        float u = (millis() - start) / (float)ms;
        if (u > 1)
            u = 1;
        for (int i = 0; i < 4; i++)
        {
            Vec3 o = qOffset(p, i, u);
            Joints s = legIK(i, addVec(standTarget(i), o));
            if (s.ok)
            {
                writeLeg(i, s);
                offsetNow[i] = o;
            }
        }
        imuUpdate();
        pollBusy();
        if (relaxed)
            return false;
        if (!watching && u >= S0)
        {
            watchFromHere(p.L);
            watching = true;
        }
        if (watching && u <= S1 && tiltNow() > WALK_STOP_DEG)
        {
            printf("Tipping: stopped. s = put the feet back to standing, x = relax.\n");
            return false;
        }
        if (u >= 1)
            break;
        delayMs(20);
    }
    return true;
}

static void cycleMove(float vx, float vy, float wz, float c[4][2])
{
    float th = rad(TURN_DEG_PER_CYCLE) * wz, cs = cosf(th), sn = sinf(th), longest = 0;
    // sideways has its own max
    float S = (vx == 0 && vy == 0) ? TURN_STRIDE : (vx == 0 ? fminf(strideNow, SIDE_STRIDE_MAX) : strideNow);
    for (int i = 0; i < 4; i++)
    {
        Vec3 p = standTarget(i);
        c[i][0] = vx * S + (cs * p.x - sn * p.y - p.x);
        c[i][1] = vy * S + (sn * p.x + cs * p.y - p.y);
        longest = fmaxf(longest, sqrtf(c[i][0] * c[i][0] + c[i][1] * c[i][1]));
    }
    if (longest > S)
        for (int i = 0; i < 4; i++)
        {
            c[i][0] *= S / longest;
            c[i][1] *= S / longest;
        }
    c[0][0] *= LEFT_STRIDE_K; // left legs
    c[0][1] *= LEFT_STRIDE_K;
    c[2][0] *= LEFT_STRIDE_K;
    c[2][1] *= LEFT_STRIDE_K;
}

// one step, recenter = put the foot back to standing
static bool smoothStep(float vx, float vy, float wz, bool recenter)
{
    // backward / right is js the same thing mirrored
    int L = (vx < 0 || wz < 0) ? ORDER[3 - phase] : ORDER[phase];
    float c[4][2] = {{0, 0}, {0, 0}, {0, 0}, {0, 0}};
    if (!recenter)
        cycleMove(vx, vy, wz, c);
    float end[2] = {c[L][0] / 4, c[L][1] / 4};
    QPlan p;
    bool ok = false;
    const float tries[5] = {1.0f, 0.75f, 0.5f, 0.25f, 0.0f};
    for (int t = (recenter ? 4 : 0); t < 5 && !ok; t++)
        ok = qBuild(p, L, c, tries[t], end);
    if (!ok) // still no so put the foot back to standing
    {
        end[0] = end[1] = 0;
        ok = qBuild(p, L, c, 0, end);
    }
    if (!ok)
    {
        printf("Step not reachable. Stopping.\n");
        return false;
    }
    if (!qRun(p, (uint32_t)qMs))
        return false;
    for (int i = 0; i < 4; i++)
    {
        if (i == L)
        {
            fx[i] = p.end[0];
            fy[i] = p.end[1];
        }
        else
        {
            fx[i] -= p.d[i][0];
            fy[i] -= p.d[i][1];
        }
    }
    bsNow[0] = p.bB[0];
    bsNow[1] = p.bB[1];
    phase = (phase + 1) % 4;
    return true;
}

static void smoothEnd()
{
    printf("Returning feet to stand...\n");
    for (int k = 0; k < 4 && !relaxed; k++)
        if (!smoothStep(0, 0, 0, true))
            return;
    Vec3 home[4] = {};
    if (!rampFeet(home, 1000)) // body back to center
        return;
    bsNow[0] = bsNow[1] = 0;
    inGait = false;
    phase = 0;
    printf("Standing.\n");
}

// moves all 3 servos of a leg together
static bool glideLeg(int i, const Joints &t, uint32_t ms)
{
    const int ch[3] = {Hip[i], Shoulders[i], Knee[i]};
    const float to[3] = {t.hip, t.joint, t.foot};
    float from[3];
    bool snapped = false;
    for (int k = 0; k < 3; k++)
    {
        if (lastAngle[ch[k]] < 0) // limp so its gonna jump anyway
        {
            setAngle(ch[k], to[k]);
            snapped = true;
        }
        from[k] = lastAngle[ch[k]];
    }
    if (snapped && !waitBusy(500))
        return false;

    uint32_t start = millis();
    while (true)
    {
        float f = (millis() - start) / (float)ms;
        if (f > 1)
            f = 1;
        for (int k = 0; k < 3; k++)
            setAngle(ch[k], from[k] + (to[k] - from[k]) * f);
        pollBusy();
        if (relaxed)
            return false;
        if (f >= 1)
            break;
        delayMs(20);
    }
    return true;
}

void stand()
{
    if (inGait)
    {
        printf("Stop walking first (s).\n");
        return;
    }
    if (standing && crouched) // get up from crouch
    {
        Vec3 home[4] = {};
        if (rampFeet(home, REST_MS))
        {
            crouched = false;
            printf("Standing. w = walk.\n");
        }
        return;
    }
    if (standing)
    {
        printf("Already standing.\n");
        return;
    }
    Joints target[4];
    for (int i = 0; i < 4; i++)
    {
        target[i] = legIK(i, standTarget(i));
        if (!target[i].ok)
        {
            printf("Stand pose unreachable for leg %d: %s\n", i + 1, target[i].why);
            return;
        }
        printf("leg %d stand: hip %.1f  shoulder %.1f  knee %.1f\n", i + 1, target[i].hip, target[i].joint, target[i].foot);
    }
    relaxed = false;
    printf("Standing up, one leg at a time (x = relax)...\n");
    for (int i = 0; i < 4; i++)
    {
        if (!glideLeg(i, target[i], 2000))
            return;
        offsetNow[i] = {0, 0, 0};
        if (!waitBusy(800))
            return;
    }
    standing = true;
    printf("Standing. w = walk.\n");
}

static bool setDirection(char key)
{
    switch (key)
    {
    case 'w': walkVx = 1, walkVy = 0, walkWz = 0, walkName = "forward"; break;
    case 'b': walkVx = -1, walkVy = 0, walkWz = 0, walkName = "backward"; break;
    case 'q': walkVx = 0, walkVy = 0, walkWz = 1, walkName = "turning left"; break;
    case 'e': walkVx = 0, walkVy = 0, walkWz = -1, walkName = "turning right"; break;
    case 'a': walkVx = 0, walkVy = 1, walkWz = 0, walkName = "sideways left"; break;
    case 'd': walkVx = 0, walkVy = -1, walkWz = 0, walkName = "sideways right"; break;
    default: return false;
    }
    return true;
}

void walk_start(char dir)
{
    if (!setDirection(dir))
        return;
    if (walking) // already walking so js switch direction
    {
        printf("Now walking %s.\n", walkName);
        return;
    }
    if (!standing)
    {
        printf("Stand first (g).\n");
        return;
    }
    if (crouched)
    {
        printf("Resting: g to stand up first.\n");
        return;
    }
    if (inGait)
    {
        printf("Press s first to put the feet back to standing.\n");
        return;
    }
    inGait = walking = true;
    stopRequested = false;
    printf("Walking %s (%.0f ms per step). s = stop, x = relax, w b q e a d = change direction.\n", walkName, qMs);
}

void walk_stop()
{
    if (walking)
        requestStop();
    else if (inGait)
        smoothEnd(); // stopped halfway so put the feet back
    else
        printf("Not walking.\n");
}

void step()
{
    if (walking)
    {
        printf("Already walking.\n");
        return;
    }
    if (!standing || crouched)
    {
        printf("Stand first (g).\n");
        return;
    }
    inGait = true;
    smoothStep(1, 0, YAW_TRIM, false);
}

void gait_update()
{
    imuUpdate();
    if (!walking)
        return;
    if (!smoothStep(walkVx, walkVy, walkWz + YAW_TRIM * walkVx, false)) // trim only for forward/back
        walking = false;
    if (walking && stopRequested && !relaxed)
    {
        walking = stopRequested = false;
        smoothEnd();
    }
}

// averages the imu for half a sec
static bool imuAverage(float &roll, float &pitch)
{
    float sx = 0, sy = 0, sz = 0;
    int n = 0;
    for (int k = 0; k < 25; k++)
    {
        float a[3];
        if (imu_accel(a))
        {
            sx += a[0];
            sy += a[1];
            sz += a[2];
            n++;
        }
        pollBusy();
        if (relaxed)
            return false;
        delayMs(20);
    }
    if (n < 10)
        return false;
    roll = deg(atan2f(sy, sz));
    pitch = deg(atan2f(-sx, sqrtf(sy * sy + sz * sz)));
    return true;
}

// what the imu reads when level, k sets it
static float levelRoll = LEVEL_ROLL, levelPitch = LEVEL_PITCH;
static bool levelLoaded = false;

static void loadLevel()
{
    if (levelLoaded)
        return;
    levelLoaded = true;
    nvs_flash_init(); // fine if wifi already did it
    nvs_handle_t h;
    if (nvs_open("rocky", NVS_READONLY, &h) != ESP_OK)
        return;
    int32_t r, p;
    if (nvs_get_i32(h, "lvl_r", &r) == ESP_OK && nvs_get_i32(h, "lvl_p", &p) == ESP_OK)
    {
        levelRoll = r / 100.0f;
        levelPitch = p / 100.0f;
    }
    nvs_close(h);
}

// k, check w a phone level first. saves to flash so it stays after power off
void calibrate_level()
{
    if (!USE_IMU || !imu_ok())
    {
        printf("Needs the IMU (i to check it).\n");
        return;
    }
    loadLevel();
    printf("Hold still: reading the IMU...\n");
    float roll, pitch;
    if (!imuAverage(roll, pitch) || !imuAverage(roll, pitch)) // read twice, use the 2nd
    {
        printf("IMU read failed. Nothing saved.\n");
        return;
    }
    nvs_handle_t h;
    bool saved = false;
    if (nvs_open("rocky", NVS_READWRITE, &h) == ESP_OK)
    {
        saved = nvs_set_i32(h, "lvl_r", (int32_t)lroundf(roll * 100)) == ESP_OK &&
                nvs_set_i32(h, "lvl_p", (int32_t)lroundf(pitch * 100)) == ESP_OK && nvs_commit(h) == ESP_OK;
        nvs_close(h);
    }
    printf("Level is now roll %+.1f, pitch %+.1f (was %+.1f, %+.1f)%s\n", roll, pitch, levelRoll, levelPitch,
           saved ? ". Saved: kept after power-off." : ". NOT saved to flash (only until reboot).");
    levelRoll = roll;
    levelPitch = pitch;
}

void auto_level()
{
    loadLevel();
    if (inGait || !standing || crouched)
    {
        printf("Stand first (g), not walking or resting.\n");
        return;
    }
    if (!USE_IMU || !imu_ok())
    {
        printf("Auto-level needs the IMU (i to check it).\n");
        return;
    }
    printf("Auto-level: aiming for roll %.1f, pitch %.1f (x = stop)...\n", levelRoll, levelPitch);
    for (int it = 1; it <= LEVEL_MAX_TRIES; it++)
    {
        if (!waitBusy(400)) // let it settle
            return;
        float roll, pitch;
        if (!imuAverage(roll, pitch))
        {
            printf("IMU read failed (or x). Stopped.\n");
            return;
        }
        float eR = roll - levelRoll, eP = pitch - levelPitch;
        printf("  try %d: roll %+.1f  pitch %+.1f  (off by %+.1f / %+.1f deg)\n", it, roll, pitch, eR, eP);
        if (fabsf(eR) < LEVEL_TOL && fabsf(eP) < LEVEL_TOL)
        {
            printf("Level. Paste this into rocky_config.h so g stands like this every time:\n");
            printf("const float STAND_TRIM[4] = {%.1f, %.1f, %.1f, %.1f};\n", trimNow[0], trimNow[1], trimNow[2], trimNow[3]);
            return;
        }
        // nose down = raise the front, left down = raise the left
        float d[4], mean = 0;
        for (int i = 0; i < 4; i++)
        {
            Vec3 h = hipPosition(i);
            d[i] = LEVEL_GAIN * (h.x * tanf(rad(eP)) - h.y * tanf(rad(eR)));
            mean += d[i] / 4;
        }
        float next[4];
        Vec3 to[4];
        for (int i = 0; i < 4; i++)
        {
            next[i] = clampf(trimNow[i] + d[i] - mean, -LEVEL_MAX_TRIM, LEVEL_MAX_TRIM); // keeps the same height overall
            to[i] = {0, 0, -(next[i] - trimNow[i])}; // foot down = corner up
            if (!legIK(i, addVec(standTarget(i), to[i])).ok)
            {
                printf("Leg %d can't reach that. Stopped (trim now {%.1f, %.1f, %.1f, %.1f}).\n", i + 1,
                       trimNow[0], trimNow[1], trimNow[2], trimNow[3]);
                return;
            }
        }
        if (!rampFeet(to, LEVEL_MOVE_MS))
            return;
        for (int i = 0; i < 4; i++)
        {
            trimNow[i] = next[i];
            offsetNow[i] = {0, 0, 0}; // trim is in standTarget now
        }
    }
    printf("Not level after %d tries. Trim now {%.1f, %.1f, %.1f, %.1f}. Run l again, or check the IMU / feet slipping.\n",
           LEVEL_MAX_TRIES, trimNow[0], trimNow[1], trimNow[2], trimNow[3]);
}

// r, crouch and hold
void rest_pose()
{
    if (inGait)
    {
        printf("Stop walking first (s).\n");
        return;
    }
    if (!standing)
    {
        printf("Stand first (g).\n");
        return;
    }
    if (crouched)
    {
        printf("Already resting. g = stand up.\n");
        return;
    }
    Vec3 down[4];
    for (int i = 0; i < 4; i++)
    {
        down[i] = {0, 0, REST_DROP}; // feet up = body down
        Joints s = legIK(i, addVec(standTarget(i), down[i]));
        if (!s.ok)
        {
            printf("Rest pose unreachable for leg %d: %s\n", i + 1, s.why);
            return;
        }
    }
    if (rampFeet(down, REST_MS))
    {
        crouched = true;
        printf("Resting (body %.0f mm lower). g = stand up, x = relax.\n", REST_DROP);
    }
}

// feet stay down, only the body moves. keep them short bc the knees get hot
static const float FUN_DOWN = 20.0f; // mm, keeps the legs bent
static const float FUN_SLOW = 2.0f; // how much slower, 1 = normal

// roll + = left side down, pitch + = nose down, dz = extra sink
static void bodyPose(Vec3 o[4], float bx, float by, float roll, float pitch, float dz = 0)
{
    for (int i = 0; i < 4; i++)
    {
        bool left = (i == 0 || i == 2), front = (i < 2);
        o[i] = {-bx, -by, FUN_DOWN + dz + (left ? roll : -roll) + (front ? pitch : -pitch)};
    }
}

static bool funMove(float bx, float by, float roll, float pitch, uint32_t ms, float dz = 0)
{
    Vec3 o[4];
    bodyPose(o, bx, by, roll, pitch, dz);
    for (int i = 0; i < 4; i++)
        if (!legIK(i, addVec(standTarget(i), o[i])).ok)
        {
            printf("Leg %d can't reach that pose: skipped.\n", i + 1);
            return true; // skip it and keep going
        }
    return rampFeet(o, (uint32_t)(ms * FUN_SLOW));
}

static bool funHome()
{
    Vec3 home[4] = {};
    bool ok = rampFeet(home, (uint32_t)(700 * FUN_SLOW));
    if (ok)
        printf("Done. Standing.\n");
    return ok;
}

static bool funReady()
{
    if (inGait)
    {
        printf("Stop walking first (s).\n");
        return false;
    }
    if (!standing || crouched)
    {
        printf("Stand first (g).\n");
        return false;
    }
    return true;
}

static bool doWiggle()
{
    printf("Wiggle!\n");
    for (int k = 0; k < 4; k++)
        if (!funMove(0, 30, 15, 0, k == 0 ? 500 : 350) || !funMove(0, -30, -15, 0, 350))
            return false;
    return true;
}
static bool doBow() // only for the dance
{
    printf("Bow.\n");
    // back legs stay bent or the knee twitches
    return funMove(-15, 0, 0, 30, 900, 15) && waitBusy((int)(1200 * FUN_SLOW));
}
static bool doCircle()
{
    printf("Circle.\n");
    for (int k = 0; k <= 32; k++) // 2 loops
    {
        float a = k * 2 * (float)M_PI / 16;
        if (!funMove(25 * cosf(a), 25 * sinf(a), 10 * sinf(a), -10 * cosf(a), k == 0 ? 500 : 150))
            return false;
    }
    return true;
}

void fun_pose(int n)
{
    if (!funReady())
        return;
    bool ok = true;
    if (n == 1)
        ok = doWiggle();
    else if (n == 4)
        ok = doCircle();
    else if (n == 5)
        ok = doWiggle() && doCircle() && doBow();
    if (ok)
        funHome();
}

static const float SLOW_DEG_PER_S = 30; // deg/s
static const float Z_DEG_PER_S = 8; // z is extra slow
static const int PAUSE_MS = 300; // ms between servos

// moves one servo slowly, false if it went limp
static bool moveSlow(int ch, float target, float degPerS = SLOW_DEG_PER_S)
{
    // limp servos jump on the first pulse no matter what, so js go to the target
    if (lastAngle[ch] < 0)
    {
        setAngle(ch, target);
        if (!waitBusy(500))
            return false;
    }

    float from = lastAngle[ch];
    int steps = (int)(fabsf(target - from) / (degPerS * 0.02f)) + 1;
    for (int i = 1; i <= steps; i++)
    {
        setAngle(ch, from + (target - from) * i / steps);
        pollBusy();
        if (relaxed)
            return false;
        delayMs(20);
    }
    return waitBusy(PAUSE_MS);
}

// one leg at a time, knee then shoulder then hip
static void slowPose(const float hip[4], const float shoulder[4], const float knee[4], float degPerS = SLOW_DEG_PER_S)
{
    if (inGait)
    {
        printf("Stop walking first (s).\n");
        return;
    }
    relaxed = false;
    standing = crouched = false; // gotta press g before walking
    for (int leg = 0; leg < 4; leg++)
    {
        if (!moveSlow(Knee[leg], knee[leg], degPerS))
            return;
        if (!moveSlow(Shoulders[leg], fminf(shoulder[leg], SHOULDER_MAX[leg]), degPerS)) // dont hit the casing
            return;
        if (!moveSlow(Hip[leg], hip[leg], degPerS))
            return;
    }
}

// hand tuned, backup if the IK cant reach
static const float START_HIP[4] = {90, 90, 90, 90};
static const float START_SHOULDER[4] = {60, 68, 60, 68};
static const float START_KNEE[4] = {76, 72, 70, 72};

// p, goes to the crouch one servo at a time, then g stands up
void start_pose()
{
    float hip[4], shoulder[4], knee[4];
    for (int i = 0; i < 4; i++)
    {
        Joints s = legIK(i, addVec(standTarget(i), {0, 0, REST_DROP}));
        if (!s.ok)
        {
            printf("Rest pose unreachable for leg %d (%s): using the hand-tuned start pose. g = stand.\n", i + 1, s.why);
            slowPose(START_HIP, START_SHOULDER, START_KNEE);
            return;
        }
        hip[i] = s.hip;
        shoulder[i] = s.joint;
        knee[i] = s.foot;
    }
    slowPose(hip, shoulder, knee);
    if (relaxed || inGait)
        return;
    for (int i = 0; i < 4; i++)
        offsetNow[i] = {0, 0, REST_DROP};
    standing = crouched = true;
    printf("Resting. g = stand up.\n");
}

// z, legs straight out
void z_pose()
{
    slowPose(HIP_OFF, JOINT_OFF, FOOT_OFF, Z_DEG_PER_S);
}

// c, finds the center of mass
// lifts each foot and leans less and less until it dips, then solves for the CoM from that
static const float COM_START_MARGIN = 35.0f, COM_STEP_MARGIN = 2.5f;
static const float COM_MIN_MARGIN = 0.0f, COM_MAX_MARGIN = 55.0f;
static const float COM_LIFT = 35.0f; // mm, js enough to get the foot off the ground
static const float COM_DIP_DEG = 3.0f; // counts as a dip
static const float COM_TIP_DEG = 6.0f; // too much, put the foot down
static const uint32_t COM_SHIFT_MS = 1000, COM_LIFT_MS = 1000, COM_HOLD_MS = 1500, COM_LOWER_MS = 1000;

static void comNeighbours(int L, int &a, int &b)
{
    int p = diagonalPartner(L);
    a = b = -1;
    for (int k = 0; k < 4; k++)
    {
        if (k == L || k == p)
            continue;
        if (a < 0)
            a = k;
        else
            b = k;
    }
}

// how far to lean for this margin, -1 = cant
static float comShiftFor(int L, float margin)
{
    float tx[3], ty[3];
    int j = 0;
    for (int k = 0; k < 4; k++)
    {
        if (k == L)
            continue;
        Vec3 p = standTarget(k);
        tx[j] = p.x;
        ty[j] = p.y;
        j++;
    }
    Vec3 n = bodyShiftDir(L);
    for (int i = 0; i <= 160; i++)
    {
        float t = i * 0.5f;
        if (triMargin(COM_X + n.x * t, COM_Y + n.y * t, tx, ty) >= margin)
            return t;
    }
    return -1;
}

// distance from the tipping edge
static float comEdgeDist(int L, float qx, float qy)
{
    int a, b;
    comNeighbours(L, a, b);
    Vec3 A = standTarget(a), n = bodyShiftDir(L);
    return (qx - A.x) * n.x + (qy - A.y) * n.y;
}

static bool comWait(uint32_t ms) // delay but still reads the imu
{
    uint32_t t = millis();
    while (millis() - t < ms)
    {
        imuUpdate();
        pollBusy();
        if (relaxed)
            return false;
        delayMs(10);
    }
    return true;
}

// 0 = fine, 1 = dipped, 2 = tipped, -1 = couldnt do it
static int comTryLift(int L, float margin)
{
    float t = comShiftFor(L, margin);
    if (t < 0)
        return -1;
    Vec3 n = bodyShiftDir(L);
    Vec3 pShift[4], pLift[4], home[4];
    for (int i = 0; i < 4; i++)
    {
        pShift[i] = {-n.x * t, -n.y * t, 0};
        pLift[i] = pShift[i];
        home[i] = {0, 0, 0};
        if (i == L)
            pLift[i].z = COM_LIFT;
        else if (i != diagonalPartner(L))
            pLift[i].z = -SAG_COMP;
    }
    for (int i = 0; i < 4; i++)
        if (!legIK(i, addVec(standTarget(i), pShift[i])).ok || !legIK(i, addVec(standTarget(i), pLift[i])).ok)
        {
            printf("  b%d margin %.1f: pose not reachable\n", L + 1, margin);
            return -1;
        }

    if (!rampFeet(pShift, COM_SHIFT_MS) || !comWait(500))
        return -1;
    watchFromHere(L); // zero the tilt here

    bool held = rampFeet(pLift, COM_LIFT_MS, COM_TIP_DEG);
    if (relaxed)
        return -1;
    if (held)
    {
        uint32_t t0 = millis();
        while (millis() - t0 < COM_HOLD_MS)
        {
            imuUpdate();
            pollBusy();
            if (relaxed)
                return -1;
            if (tiltNow() > COM_TIP_DEG)
            {
                held = false;
                break;
            }
            delayMs(10);
        }
    }
    float peak = peakTilt;
    if (!rampFeet(pShift, held ? COM_LOWER_MS : 300) || !rampFeet(home, COM_SHIFT_MS) || !comWait(300))
        return -1;
    int res = !held ? 2 : (peak > COM_DIP_DEG ? 1 : 0);
    printf("  b%d  margin %4.1f  shift %4.1f mm  dip %4.1f deg  -> %s\n", L + 1, margin, t, fmaxf(0.0f, peak),
           res == 0 ? "OK" : res == 1 ? "DIPPED" : "TIPPED");
    return res;
}

// finds the margin where this leg starts dipping
static bool comFindThreshold(int L, float &mThresh, float &tThresh)
{
    float m = COM_START_MARGIN, okM = -1, dipM = -1;
    int r = comTryLift(L, m);
    if (r < 0)
        return false;
    if (r == 0) // fine so go down until it dips
    {
        okM = m;
        while (m - COM_STEP_MARGIN >= COM_MIN_MARGIN)
        {
            m -= COM_STEP_MARGIN;
            r = comTryLift(L, m);
            if (r < 0)
                return false;
            if (r > 0)
            {
                dipM = m;
                break;
            }
            okM = m;
        }
        if (dipM < 0)
        {
            printf("  b%d never dipped down to %.1f: using that as its limit\n", L + 1, COM_MIN_MARGIN);
            dipM = okM - COM_STEP_MARGIN;
        }
    }
    else // already dipping so go up
    {
        dipM = m;
        while (m + COM_STEP_MARGIN <= COM_MAX_MARGIN)
        {
            m += COM_STEP_MARGIN;
            r = comTryLift(L, m);
            if (r < 0)
                return false;
            if (r == 0)
            {
                okM = m;
                break;
            }
            dipM = m;
        }
        if (okM < 0)
        {
            printf("  b%d still dips at %.1f: something else is wrong (check that leg)\n", L + 1, COM_MAX_MARGIN);
            return false;
        }
    }
    mThresh = (okM + dipM) / 2;
    tThresh = comShiftFor(L, mThresh);
    if (tThresh < 0)
        tThresh = comShiftFor(L, okM);
    return tThresh >= 0;
}

static float det3(float M[3][3])
{
    return M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
           M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
}
static bool solve3(float A[3][3], float b[3], float x[3]) // cramers rule
{
    float D = det3(A);
    if (fabsf(D) < 1e-6f)
        return false;
    for (int c = 0; c < 3; c++)
    {
        float M[3][3];
        for (int r = 0; r < 3; r++)
            for (int k = 0; k < 3; k++)
                M[r][k] = (k == c) ? b[r] : A[r][k];
        x[c] = det3(M) / D;
    }
    return true;
}

void com_measure()
{
    if (!standing || inGait || crouched)
    {
        printf("Stand first (g), and not while walking or resting.\n");
        return;
    }
    if (!USE_IMU || !imu_ok())
    {
        printf("No IMU (USE_IMU off or not found): can't measure.\n");
        return;
    }
    printf("\n=== Measuring the centre of mass. ~4 min. Keep a hand near it; x = stop at any time. ===\n");
    float d[4], nx[4], ny[4], mth[4];
    int legs[4], n = 0;
    for (int k = 0; k < 4; k++)
    {
        int L = ORDER[k];
        printf("Leg b%d:\n", L + 1);
        float m, t;
        if (!comFindThreshold(L, m, t))
        {
            if (relaxed)
                return;
            printf("  b%d: no result, skipped\n", L + 1);
            continue;
        }
        Vec3 s = bodyShiftDir(L);
        // real CoM is the same distance from the edge at every dip, thats how we solve for it
        d[n] = comEdgeDist(L, COM_X + s.x * t, COM_Y + s.y * t);
        nx[n] = s.x;
        ny[n] = s.y;
        mth[n] = m;
        legs[n] = L;
        n++;
        printf("  => b%d starts dipping at margin %.2f (shift %.1f mm)\n", L + 1, m, t);
    }
    if (n < 3)
    {
        printf("Not enough legs measured (need 3+). Nothing to fit.\n");
        return;
    }

    // least squares
    float A[3][3] = {}, b[3] = {};
    for (int i = 0; i < n; i++)
    {
        float row[3] = {-nx[i], -ny[i], 1};
        for (int r = 0; r < 3; r++)
        {
            b[r] += row[r] * d[i];
            for (int c = 0; c < 3; c++)
                A[r][c] += row[r] * row[c];
        }
    }
    float x[3];
    if (!solve3(A, b, x))
    {
        printf("Fit failed (legs too similar).\n");
        return;
    }
    float dX = x[0], dY = x[1], mStar = x[2], res = 0;
    for (int i = 0; i < n; i++)
    {
        float e = d[i] + dX * nx[i] + dY * ny[i] - mStar;
        res += e * e;
    }
    float newX = COM_X + dX, newY = COM_Y + dY, rms = sqrtf(res / n), moved = sqrtf(dX * dX + dY * dY);
    float newMargin = ceilf((mStar + 5.0f) / 2.5f) * 2.5f;

    printf("\n=== RESULT ===\n");
    for (int i = 0; i < n; i++)
        printf("  b%d dipped at margin %.2f\n", legs[i] + 1, mth[i]);
    printf("Centre of mass: %.1f mm forward, %.1f mm left  (old %.1f, %.1f; moved %.1f mm)\n", newX, newY, COM_X, COM_Y, moved);
    printf("Every leg starts dipping at a true margin of about %.1f mm (fit error %.1f mm)\n", mStar, rms);
    if (moved > 40 || rms > 5)
        printf("WARNING: big change or poor fit. Run it again before trusting it.\n");
    printf("\nPASTE THESE into Rocky-Esp/main/rocky_config.h:\n");
    printf("const float COM_X = %.1f;\n", newX);
    printf("const float COM_Y = %.1f;\n", newY);
    printf("const float STABILITY_MARGIN = %.1f; // dip point %.1f + 5 buffer\n", newMargin, mStar);
}

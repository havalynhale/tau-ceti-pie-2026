// tests one servo, serial monitor 115200, newline
// type an angle, + / - 15 deg, p5 switches to pin 5, x limp

const bool USE_PCA = true; // true = PCA channel, false = esp32 pin
int PIN = 1; // pin, p changes it too

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int PCA_SDA = 13, PCA_SCL = 14;
const float SERVO_FREQ = 300; // digital servos
const uint32_t OSC_FREQ = 26034545UL; // measured clock
const int US_MIN = 500, US_MAX = 2500; // 0 and 180 deg
const float STEP_DEG = 15;

const int LEDC_CH = 0, LEDC_BITS = 14; // only for esp32 pins

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire1);
float angle = 90;
bool on = false;
bool gpioAttached = false;

void gpioAttach(int pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, SERVO_FREQ, LEDC_BITS, LEDC_CH);
#else
  ledcSetup(LEDC_CH, SERVO_FREQ, LEDC_BITS);
  ledcAttachPin(pin, LEDC_CH);
#endif
  gpioAttached = true;
}

void gpioWrite(uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN, duty);
#else
  ledcWrite(LEDC_CH, duty);
#endif
}

void gpioDetach(int pin) {
  if (!gpioAttached) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(pin);
#else
  ledcDetachPin(pin);
#endif
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  gpioAttached = false;
}

void writeAngle(float a) {
  int us = US_MIN + (int)(a / 180.0 * (US_MAX - US_MIN));
  if (USE_PCA) {
    pwm.writeMicroseconds(PIN, us);
  } else {
    if (!gpioAttached) gpioAttach(PIN);
    float periodUs = 1000000.0 / SERVO_FREQ;
    gpioWrite((uint32_t)(us / periodUs * ((1 << LEDC_BITS) - 1)));
  }
}

void relax() {
  if (USE_PCA) pwm.setPWM(PIN, 0, 4096); // no pulse = limp
  else gpioDetach(PIN);
  on = false;
  Serial.printf("Pin %d limp.\n", PIN);
}

void glideTo(float target) {
  if (target < 0) target = 0;
  if (target > 180) target = 180;
  if (!on) { // first move so js jump there
    angle = target; writeAngle(angle); on = true;
    Serial.printf("Pin %d on at %d deg\n", PIN, (int)angle);
    return;
  }
  while (angle != target) {
    float left = target - angle;
    if (left > 1) angle += 1;
    else if (left < -1) angle -= 1;
    else angle = target;
    writeAngle(angle);
    delay(10);
    if (Serial.available() && Serial.peek() == 'x') return; // x still works
  }
  Serial.printf("Pin %d at %d deg\n", PIN, (int)angle);
}

bool pinOk(int p) {
  if (USE_PCA) return p >= 0 && p <= 15;
  return p >= 0 && p <= 48 && p != PCA_SDA && p != PCA_SCL;
}

void setup() {
  Serial.begin(115200);
  delay(300);
  if (USE_PCA) {
    Wire1.begin(PCA_SDA, PCA_SCL);
    pwm.begin();
    pwm.setOscillatorFrequency(OSC_FREQ);
    pwm.setPWMFreq(SERVO_FREQ);
    for (int c = 0; c < 16; c++) pwm.setPWM(c, 0, 4096); // all limp
  }
  Serial.printf("rocky_single_servo_test: %s %d\n", USE_PCA ? "PCA channel" : "GPIO", PIN);
  Serial.println("  <angle> glide | + / - 15 deg | p<n> change pin | x limp");
}

void loop() {
  if (!Serial.available()) return;
  String s = Serial.readStringUntil('\n');
  s.trim();
  if (s.length() == 0) return;
  char c = s[0];

  if (c == 'x') relax();
  else if (c == '+' || c == '=') glideTo(on ? angle + STEP_DEG : 90);
  else if (c == '-') glideTo(on ? angle - STEP_DEG : 90);
  else if (c == 'p') {
    int p = s.substring(1).toInt();
    if (s.length() < 2 || !pinOk(p)) {
      Serial.printf("Bad pin. Use %s\n", USE_PCA ? "p0 - p15" : "an ESP32 GPIO (not 13/14, those are the PCA's I2C)");
      return;
    }
    relax();
    PIN = p;
    Serial.printf("Now on %s %d (limp). Type an angle to start.\n", USE_PCA ? "PCA channel" : "GPIO", PIN);
  }
  else if (isdigit(c)) glideTo(s.toFloat());
  else Serial.println("?  <angle> | + | - | p<n> | x");
}

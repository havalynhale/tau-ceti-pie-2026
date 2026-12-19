// sets one servo at a time, serial monitor 115200, newline
// type the pin then the angle, or both like 5 90
// x all limp, x 5 js pin 5 limp, p print everything

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int PCA_SDA = 13, PCA_SCL = 14;
const float SERVO_FREQ = 300; // digital servos
const uint32_t OSC_FREQ = 26034545UL; // measured clock
const int US_MIN = 500, US_MAX = 2500; // 0 and 180 deg
const float DEG_MIN = 0, DEG_MAX = 180;

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40, Wire1);
float angle[16];
bool on[16];
int pendingPin = -1; // pin we typed, still needs an angle

void writeDeg(int ch, float a) {
  int us = US_MIN + (int)(a / 180.0 * (US_MAX - US_MIN));
  pwm.writeMicroseconds(ch, us);
}

void limp(int ch) {
  pwm.setPWM(ch, 0, 4096); // no pulse = limp
  on[ch] = false;
}

void moveTo(int ch, float target) {
  if (target < DEG_MIN || target > DEG_MAX) {
    target = constrain(target, DEG_MIN, DEG_MAX);
    Serial.printf("  (clamped to %.0f)\n", target);
  }
  if (!on[ch]) { // was limp so js jump there
    angle[ch] = target; writeDeg(ch, target); on[ch] = true;
  } else {
    while (angle[ch] != target) {
      float d = target - angle[ch];
      angle[ch] = (fabs(d) <= 1) ? target : angle[ch] + (d > 0 ? 1 : -1);
      writeDeg(ch, angle[ch]);
      delay(5);
    }
  }
  Serial.printf("Pin %d -> %.1f deg\n", ch, angle[ch]);
}

void printStatus() {
  Serial.println("Pin : state");
  for (int ch = 0; ch < 16; ch++) {
    if (on[ch]) Serial.printf("%3d : %.1f deg\n", ch, angle[ch]);
    else        Serial.printf("%3d : limp\n", ch);
  }
}

bool parsePin(const String &s, int &ch) {
  if (s.length() == 0 || !isDigit(s[0])) return false;
  ch = s.toInt();
  if (ch < 0 || ch > 15) { Serial.println("Pin must be 0-15."); return false; }
  return true;
}

bool parseDeg(const String &s, float &a) {
  if (s.length() == 0 || !(isDigit(s[0]) || s[0] == '-' || s[0] == '.')) return false;
  a = s.toFloat();
  return true;
}

void prompt() {
  if (pendingPin >= 0) Serial.printf("Angle for pin %d? ", pendingPin);
  else                 Serial.print("Pin? ");
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0) { prompt(); return; }

  if (line == "p") { printStatus(); prompt(); return; }

  if (line[0] == 'x') { // x = all limp, x 5 = pin 5
    String rest = line.substring(1); rest.trim();
    int ch;
    if (rest.length() == 0) {
      for (int c = 0; c < 16; c++) limp(c);
      Serial.println("All limp.");
    } else if (parsePin(rest, ch)) {
      limp(ch);
      Serial.printf("Pin %d limp.\n", ch);
    }
    pendingPin = -1;
    prompt();
    return;
  }

  int sp = line.indexOf(' ');
  if (sp > 0) { // both on one line
    String a = line.substring(0, sp), b = line.substring(sp + 1);
    b.trim();
    int ch; float deg;
    if (parsePin(a, ch) && parseDeg(b, deg)) moveTo(ch, deg);
    else Serial.println("Didn't understand. Example: 5 90");
    pendingPin = -1;
  } else if (pendingPin < 0) { // first number is the pin
    int ch;
    if (parsePin(line, ch)) pendingPin = ch;
    else Serial.println("Type a pin 0-15 (or x / p).");
  } else { // second is the angle
    float deg;
    if (parseDeg(line, deg)) { moveTo(pendingPin, deg); pendingPin = -1; }
    else Serial.println("Type an angle 0-180.");
  }
  prompt();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire1.begin(PCA_SDA, PCA_SCL);
  pwm.begin();
  pwm.setOscillatorFrequency(OSC_FREQ);
  pwm.setPWMFreq(SERVO_FREQ);
  for (int ch = 0; ch < 16; ch++) limp(ch);
  Serial.println("\nrocky_servo_set: all limp.");
  Serial.println("Type pin then angle (or '5 90'). x = all limp, x 5 = pin 5 limp, p = status.");
  prompt();
}

void loop() {
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { Serial.println(buf); handleLine(buf); buf = ""; }
    else buf += c;
  }
}

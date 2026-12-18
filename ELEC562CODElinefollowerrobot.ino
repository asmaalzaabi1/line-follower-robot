//ASMA ALZAABI , MEERA ALKATHEERI , AISHA TAMMAM
// ===================== PINS =====================
const int SENSOR_PINS[5] = {A0, A1, A2, A3, A4};   // left -> right

const int TRIG_PIN  = 12;
const int ECHO_PIN  = 11;

const int LEFT_PWM  = 10;
const int LEFT_DIR  = 7;
const int RIGHT_PWM = 9;
const int RIGHT_DIR = 8;

const int LED_PIN   = 13;

// ===================== SETTINGS =====================
const int   BASE_SPEED   = 135;   // normal speed (0-255). Too low = motors only buzz.
const int   MAX_SPEED    = 230;   // max speed of any wheel
const int   TURN_SPEED   = 155;   // pivot speed for sharp 90-degree turns
const int   SEARCH_SPEED = 160;   // pivot speed when the line is lost
const int   CAL_SPEED    = 150;   // pivot speed during calibration
const float KP           = 35.0;  // steering strength
const float KD           = 20.0;  // damping (stops zig-zag)

const int STOP_DISTANCE  = 7;     // cm: stop if the box is closer than this
const int GO_DISTANCE    = 12;    // cm: continue when the box is farther than this

const unsigned long CROSS_LINE_MS = 40;   // all 5 on black this long = start/finish strip

const bool LEFT_MOTOR_REVERSED  = false;  // true if the left wheel spins backwards
const bool RIGHT_MOTOR_REVERSED = false;  // true if the right wheel spins backwards

// ===================== VARIABLES =====================
int  minV[5], maxV[5], thr[5];   // calibration of each sensor
bool blackIsHigh = true;         // set automatically
bool swapSides   = false;        // set automatically (steering direction)

int   s[5];                      // 1 = black, 0 = white (left -> right)
float lastError  = 0;
int   lastSide   = 0;            // -1 line was left, +1 right, 0 unknown
int   crossLines = 0;            // 1 = start line passed, 2 = finish line passed
bool  onCrossLine  = false;
bool  crossCounted = false;
unsigned long crossStart = 0;

// ===================== SETUP =====================
void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LEFT_PWM, OUTPUT);  pinMode(LEFT_DIR, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT); pinMode(RIGHT_DIR, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  stopMotors();

  calibrateSweep();     // robot turns left/right by itself and learns black/white
  delay(500);
  directionCheck();     // fixes the steering direction automatically
  digitalWrite(LED_PIN, LOW);
  delay(1000);
}

// ===================== MAIN LOOP =====================
void loop() {
  // ---- 1) Finished: stay stopped ----
  if (crossLines >= 2) {
    stopMotors();
    return;
  }

  // ---- 2) Obstacle ----
  // needs 3 close readings in a row, so one wrong echo does not make it stop-start
  static int closeCount = 0;
  int d = readDistance();
  if (d > 0 && d < STOP_DISTANCE) closeCount++;
  else closeCount = 0;
  if (closeCount >= 3) {
    closeCount = 0;
    stopMotors();
    int clearCount = 0;                       // wait for 2 clear readings in a row
    while (clearCount < 2) {
      d = readDistance();
      if (d == 0 || d > GO_DISTANCE) clearCount++;
      else clearCount = 0;
      delay(50);
    }
  }

  // ---- 3) Read sensors ----
  readSensors();
  int blackCount = s[0] + s[1] + s[2] + s[3] + s[4];

  // ---- 4) Start / finish strip ----
  if (blackCount == 5) {
    if (!onCrossLine) {
      onCrossLine = true;
      crossCounted = false;
      crossStart = millis();
    } else if (!crossCounted && millis() - crossStart > CROSS_LINE_MS) {
      crossCounted = true;
      crossLines++;
      if (crossLines >= 2) {                  // finish: go a little past it, stop
        setMotors(BASE_SPEED, BASE_SPEED);
        delay(200);
        stopMotors();
        return;
      }
    }
    setMotors(BASE_SPEED, BASE_SPEED);        // straight across the strip
    return;
  }
  onCrossLine = false;

  // ---- 5) Line lost ----
  if (blackCount == 0) {
    if (lastSide < 0)      setMotors(-SEARCH_SPEED, SEARCH_SPEED);    // turn left
    else if (lastSide > 0) setMotors(SEARCH_SPEED, -SEARCH_SPEED);    // turn right
    else                   setMotors(BASE_SPEED / 2, BASE_SPEED / 2); // unknown: straight, slowly
    return;
  }

  // remember which side the line was on
  if (s[0] || s[1]) lastSide = -1;
  if (s[3] || s[4]) lastSide = +1;

  // ---- 6) Sharp 90-degree turn: line only on the outer side ----
  if (s[0] && !s[2] && !s[3] && !s[4]) {
    setMotors(-TURN_SPEED, TURN_SPEED);       // pivot left
    return;
  }
  if (s[4] && !s[2] && !s[1] && !s[0]) {
    setMotors(TURN_SPEED, -TURN_SPEED);       // pivot right
    return;
  }

  // ---- 7) Normal following (PD) ----
  // weights: A0=-2  A1=-1  A2=0  A3=+1  A4=+2   (negative = line on the left)
  float error = (-2.0 * s[0] - 1.0 * s[1] + 1.0 * s[3] + 2.0 * s[4]) / blackCount;
  float correction = KP * error + KD * (error - lastError);
  lastError = error;

  int leftSpeed  = constrain(BASE_SPEED + correction, 0, MAX_SPEED);
  int rightSpeed = constrain(BASE_SPEED - correction, 0, MAX_SPEED);
  setMotors(leftSpeed, rightSpeed);
}

// ===================== FUNCTIONS =====================

// Robot turns left and right over the line and records the lowest and
// highest value of EACH sensor -> its own threshold (middle value).
void calibrateSweep() {
  digitalWrite(LED_PIN, HIGH);
  delay(2000);                                // time to place the robot

  long sumMid = 0;                            // middle sensor at rest = black
  for (int n = 0; n < 20; n++) { sumMid += analogRead(SENSOR_PINS[2]); delay(2); }
  int midOnBlack = sumMid / 20;

  for (int i = 0; i < 5; i++) { minV[i] = 1023; maxV[i] = 0; }

  // +1 = turn left, -1 = turn right ; durations in ms (ends where it started)
  const int dirs[6]  = {+1, -1, +1, -1, +1, -1};
  const int times[6] = {350, 700, 700, 700, 700, 350};

  for (int k = 0; k < 6; k++) {
    unsigned long t0 = millis();
    while (millis() - t0 < (unsigned long)times[k]) {
      setMotors(-dirs[k] * CAL_SPEED, dirs[k] * CAL_SPEED);
      for (int i = 0; i < 5; i++) {
        int v = analogRead(SENSOR_PINS[i]);
        if (v < minV[i]) minV[i] = v;
        if (v > maxV[i]) maxV[i] = v;
      }
      delay(2);
    }
  }
  stopMotors();

  // Overall black/white levels from all sensors together
  int lowAll = 1023, highAll = 0;
  for (int i = 0; i < 5; i++) {
    if (minV[i] < lowAll)  lowAll  = minV[i];
    if (maxV[i] > highAll) highAll = maxV[i];
  }
  int globalThr = (lowAll + highAll) / 2;

  // A sensor that did not see BOTH black and white during the sweep has
  // min ~ max. Its own middle value would be pure noise and make the robot
  // shake left/right, so it uses the overall threshold instead.
  for (int i = 0; i < 5; i++) {
    if (maxV[i] - minV[i] > (highAll - lowAll) / 2) thr[i] = (minV[i] + maxV[i]) / 2;
    else                                           thr[i] = globalThr;
  }
  blackIsHigh = (midOnBlack > globalThr);

  // print calibration (open Serial Monitor at 9600 to see it)
  Serial.println("Sensor  min  max  threshold");
  for (int i = 0; i < 5; i++) {
    Serial.print("A"); Serial.print(i); Serial.print("  ");
    Serial.print(minV[i]); Serial.print("  ");
    Serial.print(maxV[i]); Serial.print("  ");
    Serial.println(thr[i]);
  }
  Serial.print("Black is "); Serial.println(blackIsHigh ? "HIGH" : "LOW");
}

// Turn left a little: the line must move to the RIGHT sensors.
// If it moves to the LEFT sensors, steering is backwards -> swap it.
void directionCheck() {
  // first make sure the middle sensor is on the line
  unsigned long t0 = millis();
  while (millis() - t0 < 1500) {
    readSensors();
    if (s[2]) break;
    if (s[0] || s[1]) setMotors(-CAL_SPEED, CAL_SPEED);
    else              setMotors(CAL_SPEED, -CAL_SPEED);
    delay(5);
  }
  stopMotors();
  delay(200);

  // turn left until the line reaches a side sensor
  int seenSide = 0;
  t0 = millis();
  while (millis() - t0 < 800) {
    setMotors(-CAL_SPEED, CAL_SPEED);
    delay(5);
    readSensors();
    if ((s[0] || s[1]) && !s[3] && !s[4]) { seenSide = -1; break; }
    if ((s[3] || s[4]) && !s[0] && !s[1]) { seenSide = +1; break; }
  }
  stopMotors();
  delay(200);

  if (seenSide < 0) swapSides = !swapSides;   // steering was reversed -> fix it
  Serial.print("Steering swapped: "); Serial.println(swapSides ? "YES" : "NO");

  // turn back until the middle sensor is on the line again
  t0 = millis();
  while (millis() - t0 < 1500) {
    readSensors();
    if (s[2] && !s[0] && !s[4]) break;
    if (s[0] || s[1]) setMotors(-CAL_SPEED, CAL_SPEED);  // line on the left -> turn left
    else              setMotors(CAL_SPEED, -CAL_SPEED);  // otherwise turn right
    delay(5);
  }
  stopMotors();
  lastError = 0;
  lastSide  = 0;
}

// s[i] = 1 on black, 0 on white, ordered left -> right
void readSensors() {
  for (int i = 0; i < 5; i++) {
    int v = analogRead(SENSOR_PINS[i]);
    s[i] = blackIsHigh ? (v > thr[i]) : (v < thr[i]);
  }
}

// Ultrasonic distance in cm (0 = nothing within ~1 m)
int readDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  long t = pulseIn(ECHO_PIN, HIGH, 6000);     // 6 ms timeout keeps the loop fast
  int cm = t / 58;                             // microseconds -> cm
  if (cm < 2) return 0;                        // below sensor range = wrong reading
  return cm;
}

// One motor on the MP6550: speed -255..255 (negative = backwards)
void driveMotor(int pwmPin, int dirPin, int speed) {
  speed = constrain(speed, -255, 255);
  if (speed >= 0) {
    digitalWrite(dirPin, LOW);
    analogWrite(pwmPin, speed);
  } else {
    digitalWrite(dirPin, HIGH);
    analogWrite(pwmPin, 255 + speed);         // inverted duty when DIR is HIGH
  }
}

void setMotors(int left, int right) {
  if (LEFT_MOTOR_REVERSED)  left  = -left;
  if (RIGHT_MOTOR_REVERSED) right = -right;
  if (swapSides) { int tmp = left; left = right; right = tmp; }
  driveMotor(LEFT_PWM,  LEFT_DIR,  left);
  driveMotor(RIGHT_PWM, RIGHT_DIR, right);
}

void stopMotors() {
  digitalWrite(LEFT_DIR, LOW);  analogWrite(LEFT_PWM, 0);
  digitalWrite(RIGHT_DIR, LOW); analogWrite(RIGHT_PWM, 0);
}

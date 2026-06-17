#include <Wire.h>

#define SDA_PIN   19
#define SCL_PIN   18
#define STEP_PIN  23
#define DIR_PIN   22
#define RELAY1_PIN 2
#define RELAY2_PIN 4

#define AS5600_ADDR   0x36
#define RAW_ANGLE_REG 0x0C

const float STEERING_CENTER_DEG = 309.0f;
const float STEERING_MIN_DEG    = 292.0f;
const float STEERING_MAX_DEG    = 326.0f;
const float INPUT_MAX_DEG       = 18.0f;

const unsigned long LOOP_INTERVAL_US = 5000;

const int MAX_STEP_INTERVAL = 1500;   
const int MIN_STEP_INTERVAL = 310;    

const int MAX_ACCEL_PER_TICK = 10;

const float TOLERANCE = 0.1f;

const int MIN_STEPS_BEFORE_REVERSE = 4;

const bool INVERT_MOTOR = true;

float Kp = 470.0f;
float Ki = 0.0f; 
float Kd = 0.0f; 

const float INTEGRAL_MAX = 10.0f;

const unsigned long PLOT_INTERVAL_MS = 50;

hw_timer_t   *stepTimer = NULL;
portMUX_TYPE  timerMux  = portMUX_INITIALIZER_UNLOCKED;

volatile bool stepperEnabled = false;
volatile bool stepPinState   = false;

void IRAM_ATTR onStepTimer()
{
  if (!stepperEnabled) return;
  portENTER_CRITICAL_ISR(&timerMux);
  stepPinState = !stepPinState;
  digitalWrite(STEP_PIN, stepPinState);
  portEXIT_CRITICAL_ISR(&timerMux);
}

void setStepInterval(int intervalUs)
{
  portENTER_CRITICAL(&timerMux);
  timerAlarmWrite(stepTimer, intervalUs, true);
  portEXIT_CRITICAL(&timerMux);
}

void enableStepper(bool en)
{
  portENTER_CRITICAL(&timerMux);
  stepperEnabled = en;
  if (!en) {
    stepPinState = false;
    digitalWrite(STEP_PIN, LOW);
  }
  portEXIT_CRITICAL(&timerMux);
}

void safeSetDir(bool dir)
{
  bool physicalDir = INVERT_MOTOR ? !dir : dir;
  unsigned long t = micros();
  while (stepPinState && (micros() - t < 1000));
  digitalWrite(DIR_PIN, physicalDir ? HIGH : LOW);
}

float targetSensorAngle = STEERING_CENTER_DEG;
float integral          = 0.0f;
float lastMeasurement   = 0.0f;
int   currentInterval   = MAX_STEP_INTERVAL;
bool  lastDir           = true;
int   stepsSinceReverse = 0;

unsigned long lastLoopTime  = 0;
unsigned long lastPrintTime = 0;

void resetPID()
{
  integral          = 0.0f;
  lastMeasurement   = 0.0f;
  currentInterval   = MAX_STEP_INTERVAL;
  stepsSinceReverse = 0;
  enableStepper(false);
}

uint16_t readRawAngle()
{
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(RAW_ANGLE_REG);
  Wire.endTransmission(false);
  Wire.requestFrom(AS5600_ADDR, 2);
  if (Wire.available() == 2) {
    uint16_t h = Wire.read();
    uint16_t l = Wire.read();
    return (h << 8) | l;
  }
  return 0;
}

float readAngleDeg()
{
  return readRawAngle() * (360.0f / 4096.0f);
}

float steeringError(float target, float current)
{
  return target - current;
}

float computePID(float error, float measurement, float dt)
{
  integral += error * dt;
  integral  = constrain(integral, -INTEGRAL_MAX, INTEGRAL_MAX);

  float derivative = -(measurement - lastMeasurement) / dt;
  lastMeasurement  = measurement;

  return (Kp * error) + (Ki * integral) + (Kd * derivative);
}

int pidOutputToInterval(float pidOutput)
{
  float magnitude = abs(pidOutput);
  int   interval  = (int)(MAX_STEP_INTERVAL - magnitude);
  return constrain(interval, MIN_STEP_INTERVAL, MAX_STEP_INTERVAL);
}

void readSerial()
{
  static String buf = "";
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      buf.trim();
      if (buf.length() > 0) {

        if (buf == "r1") {
          digitalWrite(RELAY1_PIN, LOW);
          digitalWrite(RELAY2_PIN, LOW);
          enableStepper(false);
          Serial.println("Relays On");

        } else if (buf == "r0") {
          digitalWrite(RELAY1_PIN, HIGH);
          digitalWrite(RELAY2_PIN, HIGH);
          Serial.println("Relays Off");

        } else {
          float input     = constrain(buf.toFloat(), -INPUT_MAX_DEG, INPUT_MAX_DEG);
          float newTarget = constrain(STEERING_CENTER_DEG + input,
                                      STEERING_MIN_DEG, STEERING_MAX_DEG);
          targetSensorAngle = newTarget;
          resetPID();
          Serial.print(">> Input: ");  Serial.print(input, 2);
          Serial.print("°  Target: "); Serial.print(targetSensorAngle, 2);
          Serial.println("°");
        }
      }
      buf = "";
    } else {
      buf += c;
    }
  }
}

void setup()
{
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  pinMode(RELAY1_PIN, OUTPUT);
  pinMode(RELAY2_PIN, OUTPUT);

  digitalWrite(RELAY1_PIN, LOW);
  digitalWrite(RELAY2_PIN, LOW);

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN,  LOW);

  stepTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(stepTimer, &onStepTimer, true);
  timerAlarmWrite(stepTimer, MAX_STEP_INTERVAL, true);
  timerAlarmEnable(stepTimer);

  delay(200);

  float bootAngle = readAngleDeg();
  lastMeasurement = bootAngle;

  targetSensorAngle = (bootAngle >= STEERING_MIN_DEG && bootAngle <= STEERING_MAX_DEG)
                      ? bootAngle : STEERING_CENTER_DEG;

  lastLoopTime  = micros();
  lastPrintTime = millis();

  Serial.println("=== Steering Controller v5 — Pure PID ===");
  Serial.print  ("Boot position : "); Serial.print(bootAngle, 2);         Serial.println("°");
  Serial.print  ("Holding at    : "); Serial.print(targetSensorAngle, 2); Serial.println("°");
  Serial.println("Send angle (-18 to +18) and press Enter.");
  Serial.println("  0  = center  |  +18 = full left  |  -18 = full right");
  Serial.println("");
  Serial.print  ("Interval range : "); Serial.print(MAX_STEP_INTERVAL - MIN_STEP_INTERVAL);
  Serial.println("µs");
  Serial.print  ("Full speed Kp  : ");
  Serial.print  ((float)(MAX_STEP_INTERVAL - MIN_STEP_INTERVAL) / INPUT_MAX_DEG, 1);
  Serial.println(" (Kp for full speed at max travel)");
}

void loop()
{
  unsigned long now = micros();
  if (now - lastLoopTime < LOOP_INTERVAL_US) return;
  float dt = (now - lastLoopTime) / 1e6f;
  lastLoopTime = now;

  readSerial();

  float currentAngle = readAngleDeg();
  float error        = steeringError(targetSensorAngle, currentAngle);

  if (currentAngle < STEERING_MIN_DEG || currentAngle > STEERING_MAX_DEG) {
    enableStepper(false);
    Serial.print("!! OUT OF RANGE: "); Serial.println(currentAngle, 2);
    return;
  }

    unsigned long nowMs = millis();
  if (nowMs - lastPrintTime >= PLOT_INTERVAL_MS) {
    Serial.print(currentAngle,      2); Serial.print(",");
    Serial.print(targetSensorAngle, 2); Serial.print(",");
    Serial.println(error,             2); 
    lastPrintTime = nowMs;
  }

  if (abs(error) <= TOLERANCE) {
    enableStepper(false);
    currentInterval = MAX_STEP_INTERVAL;
    integral = 0.0f;
    return;
  }

  float pidOutput = computePID(error, currentAngle, dt);

  bool dir = (pidOutput > 0);
  if (dir != lastDir) {
    if (stepsSinceReverse < MIN_STEPS_BEFORE_REVERSE) {
      dir = lastDir;
    } else {
      stepsSinceReverse = 0;
      integral = 0.0f;
    }
  }
  stepsSinceReverse += (dir == lastDir) ? 1 : 0;
  lastDir = dir;

  safeSetDir(dir);

  int pidInterval = pidOutputToInterval(pidOutput);

  if (pidInterval < currentInterval)
    currentInterval = max(pidInterval, currentInterval - MAX_ACCEL_PER_TICK);
  else
    currentInterval = pidInterval;

  setStepInterval(currentInterval);
  enableStepper(true);


}

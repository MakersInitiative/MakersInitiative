/* Smart Cane - classic Arduino Nano / Uno, protocol v3 (fixed)
 * Parts: MPU6050, VL53L0X, motor driver, piezo, touch sensor.
 * SDA=A4 and SCL=A5 shared by BOTH sensors. Piezo=D7, motor driver=D9.
 * Install "Adafruit_VL53L0X" with dependencies in Library Manager.
 * Copper touch (TOUCH_MODE 2) also needs "CapacitiveSensor" by Paul Stoffregen,
 * plus a 1M ohm resistor between D4 and D2, with the copper wired to D2.
 * USB dashboard: 115200 baud. The cane's alerts work without the dashboard.
 */
#include <Wire.h>
#include <EEPROM.h>
#include <Adafruit_VL53L0X.h>
#include <math.h>

// ===================== CHANGE YOUR SETTINGS HERE =====================
// touch: 0 = no touch sensor, 1 = digital touch module (TTP223), 2 = bare copper
#define TOUCH_MODE 2
#if TOUCH_MODE == 2
#include <CapacitiveSensor.h>
#endif
const uint8_t TOUCH_PIN = 2;                // copper / module signal
const uint8_t TOUCH_SEND_PIN = 4;           // copper mode only, 1M resistor D4 to D2
const long TOUCH_THRESHOLD = 200;           // copper mode: set halfway between raw values
const uint8_t TOUCH_ACTIVE_LEVEL = HIGH;    // module mode: LOW for active-low module
const unsigned long TOUCH_DEBOUNCE_MS = 50;
const uint8_t BUZZER_PIN = 7;               // your two-pin piezo
const uint8_t MOTOR_PIN = 9;                // DRIVER input, never bare motor
const int OBSTACLE_DISTANCE_CM = 100;       // vibrate at or below this distance
const int DISTANCE_HYSTERESIS_CM = 5;       // stop >105 cm with default setting
const uint8_t MOTOR_STRENGTH = 200;         // PWM 0..255, with rated motor supply
const unsigned long OBSTACLE_ALERT_MS = 3000; // one vibration burst per encounter
const unsigned long OBSTACLE_CLEAR_MS = 1000; // clear time before rearming
const unsigned long BUZZER_DURATION_MS = 3000;
const unsigned int BUZZER_HZ = 1500;
const bool PASSIVE_PIEZO = true;            // false only for an active buzzer
const uint8_t ACTIVE_BUZZER_ON = HIGH;      // for an active driver/module only
const uint8_t UP_AXIS = 2;                  // only used until you save upright (send "u")
const uint8_t MPU_ADDR = 0x68;              // 0x69 if MPU AD0 is tied HIGH
// ----- fall detection -----
// fall = cane was standing + hard hit + ends up lying down and stays down.
// If the touch sensor works, the cane also has to have been held just before the hit.
const float IMPACT_G = 2.5f;                // hit at or above this starts a check
const float LYING_TILT_DEG = 60.0f;         // tilt that counts as lying on the ground
const float UPRIGHT_TILT_DEG = 30.0f;       // tilt that counts as standing back up
const unsigned long STANDING_RECENT_MS = 2000;  // must have been standing this recently
const unsigned long FAST_TIP_MS = 400;          // 30 to 60 deg this fast = tipped over (soft falls)
const unsigned long GRIP_RECENT_MS = 2000;      // must have been held this recently
const unsigned long DROP_WINDOW_MS = 2000;      // time after the hit to end up lying
const unsigned long LYING_CONFIRM_MS = 500;     // lying this long = really down
const unsigned long PICKUP_GRACE_MS = 5000;     // countdown: pick it up to cancel
const unsigned long PICKUP_CONFIRM_MS = 800;    // standing this long = picked up
const bool FALLS_NEED_GRIP = true;  // true = ignore falls unless it was held (only if touch is reliable)
static_assert(OBSTACLE_DISTANCE_CM >= 1 && OBSTACLE_DISTANCE_CM <= 200,
              "OBSTACLE_DISTANCE_CM must be 1..200");
static_assert(UP_AXIS <= 2, "UP_AXIS must be 0 (X), 1 (Y), or 2 (Z)");
// ====================================================================
const unsigned long IMU_PERIOD_MS = 10;    // 100 Hz target
const unsigned long REPORT_MS = 100;      // 10 Hz dashboard
const unsigned long TOF_STALE_MS = 300;
const float TILT_SMOOTHING = 0.1f;         // 0..1, smaller = smoother tilt

Adafruit_VL53L0X tof;
#if TOUCH_MODE == 2
CapacitiveSensor touchSensor = CapacitiveSensor(TOUCH_SEND_PIN, TOUCH_PIN);
#endif
bool imuPresent = false, tofPresent = false;
// imu: 0=missing at startup, 1=starting, 2=ready, 3=read fault
// tofstatus: 0=missing at startup, 1=valid, 2=nothing in range, 3=stale/read fault
uint8_t imuStatus = 0, tofStatus = 0;
float ax=0, ay=0, az=0, accelG=0, peakG=0;
float smoothX=0, smoothY=0, smoothZ=1;    // smoothed gravity for tilt
bool smoothReady = false;
float refX=0, refY=0, refZ=1;             // "upright" direction in sensor axes
bool uprightSaved = false;
const uint8_t EEPROM_MAGIC = 0x5A;        // marks that an upright direction was saved
float tiltDeg=0;
int distanceMm = -1;                       // -1 means no valid reading
bool obstacle = false;
bool obstacleArmed=true, obstaclePulse=false, clearTiming=false;
unsigned long obstacleStarted=0, clearStarted=0;
uint8_t motorOutput = 0;
bool buzzerOutput = false;
unsigned long lastImuMs=0, lastTofMs=0, lastTofPollMs=0, lastReportMs=0;
unsigned long lastTouchMs=0;
// drop: 0=armed, 1=checking after a hit, 2=countdown, 3=alarm beeping, 4=fallen, waiting for pickup
const uint8_t DROP_ARMED = 0, DROP_CHECKING = 1, DROP_COUNTDOWN = 2, DROP_ALARM = 3, DROP_WAITING = 4;
uint8_t dropState = DROP_ARMED;
unsigned long dropStarted=0, countdownStarted=0, alarmStarted=0;
bool uprightTiming = false, lyingTiming = false;
unsigned long uprightStarted = 0, lyingStarted = 0, lastStandingMs = 0, lastUprightMs = 0;
bool held=false, touchCandidate=false;
long touchRaw = 0;
unsigned long touchChanged=0, gripChanged=0;
unsigned long dropCount=0;

void sampleTouch(unsigned long now) {
  if (TOUCH_MODE == 0) return;
  if (now - lastTouchMs < 20) return;
  lastTouchMs = now;
  bool reading;
#if TOUCH_MODE == 2
  touchRaw = touchSensor.capacitiveSensor(30);
  reading = touchRaw > TOUCH_THRESHOLD;
#else
  touchRaw = digitalRead(TOUCH_PIN);
  reading = touchRaw == TOUCH_ACTIVE_LEVEL;
#endif
  if (reading!=touchCandidate) { touchCandidate=reading; touchChanged=now; }
  if (held!=touchCandidate && now-touchChanged>=TOUCH_DEBOUNCE_MS) {
    held=touchCandidate; gripChanged=now;
  }
}

bool writeMPU(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg); Wire.write(value);
  return Wire.endTransmission() == 0;
}
int16_t read16() {
  uint8_t hi=Wire.read(), lo=Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}
bool readMPU() {
  Wire.beginTransmission(MPU_ADDR); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)6) != 6) return false;
  ax=read16()/4096.0f; ay=read16()/4096.0f; az=read16()/4096.0f; // +/-8g
  return true;
}

// ----- upright direction -----
// The sensor can be mounted any way. Stand the cane straight up, keep it still,
// and send "u" from Serial Monitor. It saves that direction as upright (kept after power off).
// Send "r" to forget it and go back to UP_AXIS.
void useUpAxis() {
  refX = (UP_AXIS==0) ? 1 : 0;
  refY = (UP_AXIS==1) ? 1 : 0;
  refZ = (UP_AXIS==2) ? 1 : 0;
  uprightSaved = false;
}

void loadUpright() {
  useUpAxis();
  if (EEPROM.read(0) != EEPROM_MAGIC) return;
  float x, y, z;
  EEPROM.get(1, x); EEPROM.get(5, y); EEPROM.get(9, z);
  float size = sqrt(x*x + y*y + z*z);
  if (size > 0.9f && size < 1.1f) { // only trust a sensible saved value
    refX = x; refY = y; refZ = z; uprightSaved = true;
  }
}

void saveUpright() {
  float size = sqrt(smoothX*smoothX + smoothY*smoothY + smoothZ*smoothZ);
  if (size < 0.8f || size > 1.2f) {
    Serial.println(F("upright NOT saved: hold the cane still and try again"));
    return;
  }
  refX = smoothX / size; refY = smoothY / size; refZ = smoothZ / size;
  EEPROM.write(0, EEPROM_MAGIC);
  EEPROM.put(1, refX); EEPROM.put(5, refY); EEPROM.put(9, refZ);
  uprightSaved = true;
  tiltDeg = 0;
  Serial.println(F("upright saved"));
}

void checkCommands() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 'u' || c == 'U') saveUpright();
    if (c == 'r' || c == 'R') {
      EEPROM.write(0, 0);
      useUpAxis();
      Serial.println(F("upright reset to UP_AXIS"));
    }
  }
}

// tilt straight from the accelerometer
void updateTilt() {
  if (!smoothReady) {
    smoothX=ax; smoothY=ay; smoothZ=az; smoothReady=true;
  }
  smoothX += (ax - smoothX) * TILT_SMOOTHING;
  smoothY += (ay - smoothY) * TILT_SMOOTHING;
  smoothZ += (az - smoothZ) * TILT_SMOOTHING;
  float total = sqrt(smoothX*smoothX + smoothY*smoothY + smoothZ*smoothZ);
  if (total < 0.2f) return; // free fall, keep the last tilt
  float alongShaft = smoothX*refX + smoothY*refY + smoothZ*refZ;
  float cosTilt = constrain(fabs(alongShaft) / total, 0.0f, 1.0f);
  tiltDeg = acos(cosTilt) * RAD_TO_DEG; // 0 = upright, 90 = flat
}

void checkDrop(unsigned long now) {
  // timers for standing up and lying down
  if (tiltDeg <= UPRIGHT_TILT_DEG) {
    if (!uprightTiming) { uprightStarted=now; uprightTiming=true; }
    lastUprightMs=now;
  } else uprightTiming=false;
  bool justLaidDown = false;
  if (tiltDeg >= LYING_TILT_DEG) {
    if (!lyingTiming) { lyingStarted=now; lyingTiming=true; justLaidDown=true; }
  } else { lyingTiming=false; lastStandingMs=now; }

  if (imuStatus!=2) { if (dropState==DROP_CHECKING) dropState=DROP_ARMED; return; }
  bool pickedUp = uprightTiming && now-uprightStarted>=PICKUP_CONFIRM_MS;
  bool lyingSteady = lyingTiming && now-lyingStarted>=LYING_CONFIRM_MS;

  // step 1: a hard hit while standing, OR tipping from upright to flat really fast
  // (and it was held recently, if touch works)
  if (dropState==DROP_ARMED) {
    bool heldRecently = true;
    if (TOUCH_MODE!=0 && FALLS_NEED_GRIP) heldRecently = held || now-gripChanged<=GRIP_RECENT_MS;
    bool hardHit = accelG>=IMPACT_G && now-lastStandingMs<=STANDING_RECENT_MS;
    bool tippedOver = justLaidDown && lyingStarted-lastUprightMs<=FAST_TIP_MS;
    if ((hardHit || tippedOver) && heldRecently) { dropState=DROP_CHECKING; dropStarted=now; }
  }
  // step 2: did it end up lying down and stay there?
  if (dropState==DROP_CHECKING) {
    if (lyingSteady) { dropState=DROP_COUNTDOWN; countdownStarted=now; }
    else if (now-dropStarted>DROP_WINDOW_MS) dropState=DROP_ARMED; // just a bump
  }
  // step 3+: standing it back up cancels the countdown, the alarm, or the fallen state
  if (dropState>=DROP_COUNTDOWN && pickedUp) dropState=DROP_ARMED;
}

void sampleIMU(unsigned long now) {
  if (!imuPresent || now-lastImuMs<IMU_PERIOD_MS) return;
  lastImuMs=now;
  if (!readMPU()) { imuStatus=3; checkDrop(now); return; }
  accelG=sqrt(ax*ax+ay*ay+az*az);
  if (accelG>peakG) peakG=accelG;
  updateTilt();
  imuStatus=2;
  checkDrop(now);
}

void sampleToF(unsigned long now) {
  if (!tofPresent || now-lastTofPollMs<10) return;
  lastTofPollMs=now;
  if (tof.isRangeComplete()) {
    if (tof.Status==VL53L0X_ERROR_NONE) {
      // Continuous mode: do NOT use readRange(), which starts a single measurement.
      uint16_t mm=tof.readRangeResult();
      if (tof.Status==VL53L0X_ERROR_NONE) {
        lastTofMs=now;
        bool valid=tof.readRangeStatus()==0 && mm>0 && mm<=2000;
        tofStatus=valid?1:2; distanceMm=valid?(int)mm:-1;
      } else { tofStatus=3; distanceMm=-1; }
    } else { tofStatus=3; distanceMm=-1; }
  }
  if (now-lastTofMs>TOF_STALE_MS) { tofStatus=3; distanceMm=-1; }
}

void setBuzzer(bool on) {
  if (on==buzzerOutput) return;
  buzzerOutput=on;
  if (PASSIVE_PIEZO) {
    if (on) tone(BUZZER_PIN,BUZZER_HZ); else noTone(BUZZER_PIN);
  } else digitalWrite(BUZZER_PIN,on?ACTIVE_BUZZER_ON:!ACTIVE_BUZZER_ON);
}
void updateOutputs(unsigned long now) {
  // These timers keep going even if the IMU fails during the countdown or alarm.
  if (dropState==DROP_COUNTDOWN && now-countdownStarted>=PICKUP_GRACE_MS) {
    dropState=DROP_ALARM; alarmStarted=now; dropCount++;
  }
  if (dropState==DROP_ALARM && now-alarmStarted>=BUZZER_DURATION_MS) {
    dropState=DROP_WAITING;
  }
  // countdown = short chirp every second, alarm = steady tone
  bool chirp = dropState==DROP_COUNTDOWN && (now-countdownStarted)%1000<100;
  setBuzzer(dropState==DROP_ALARM || chirp);
  if (tofStatus!=1) obstacle=false;
  else if (!obstacle && distanceMm<=OBSTACLE_DISTANCE_CM*10) obstacle=true;
  else if (obstacle && distanceMm>(OBSTACLE_DISTANCE_CM+DISTANCE_HYSTERESIS_CM)*10) obstacle=false;
  // clear = a far reading OR nothing in range (open space). A sensor fault is not clear.
  bool farReading = tofStatus==1 && distanceMm>(OBSTACLE_DISTANCE_CM+DISTANCE_HYSTERESIS_CM)*10;
  bool nothingInRange = tofStatus==2;
  bool clear = farReading || nothingInRange;
  if (clear) {
    if (!clearTiming) { clearStarted=now; clearTiming=true; }
    if (now-clearStarted>=OBSTACLE_CLEAR_MS) obstacleArmed=true;
  } else clearTiming=false;
  // no obstacle buzz while the cane is lying down (it just sees the floor)
  bool caneDown = dropState>=DROP_COUNTDOWN || tiltDeg>=LYING_TILT_DEG;
  // Stop early if the object leaves or the sensor faults.
  if (!obstacle || caneDown || now-obstacleStarted>=OBSTACLE_ALERT_MS) obstaclePulse=false;
  if (obstacle && !caneDown && obstacleArmed) {
    obstacleArmed=false; obstaclePulse=true; obstacleStarted=now;
  }
  uint8_t target=obstaclePulse?MOTOR_STRENGTH:0;
  if (target!=motorOutput) { motorOutput=target; analogWrite(MOTOR_PIN,target); }
}

void report(unsigned long now) {
  if (now-lastReportMs<REPORT_MS) return;
  lastReportMs=now;
  unsigned long remaining=dropState==DROP_ALARM?BUZZER_DURATION_MS-(now-alarmStarted):0;
  // fields for the senior dashboard: fall 0 none, 1 checking, 2 countdown, 3 fallen
  uint8_t fallState=0;
  unsigned long countdownLeft=0;
  // only show "checking" once it's actually lying down, so normal hard taps don't flash it
  if (dropState==DROP_CHECKING && lyingTiming) fallState=1;
  if (dropState==DROP_COUNTDOWN) {
    fallState=2;
    unsigned long elapsed=now-countdownStarted;
    if (elapsed<PICKUP_GRACE_MS) countdownLeft=(PICKUP_GRACE_MS-elapsed+999)/1000;
  }
  if (dropState>=DROP_ALARM) fallState=3;
  Serial.print(F("v:3,ms:")); Serial.print(now);
  Serial.print(F(",imu:")); Serial.print(imuStatus);
  Serial.print(F(",touch:")); Serial.print(held?1:0);
  Serial.print(F(",raw:")); Serial.print(touchRaw);
  Serial.print(F(",tofstatus:")); Serial.print(tofStatus);
  Serial.print(F(",tof:")); Serial.print(distanceMm<0?-1.0f:distanceMm/10.0f,1);
  Serial.print(F(",motor:")); Serial.print(motorOutput);
  Serial.print(F(",buzzer:")); Serial.print(buzzerOutput?1:0);
  Serial.print(F(",drop:")); Serial.print(dropState);
  Serial.print(F(",remaining:")); Serial.print(remaining);
  Serial.print(F(",drops:")); Serial.print(dropCount);
  Serial.print(F(",tilt:")); Serial.print(tiltDeg,1);
  Serial.print(F(",upsaved:")); Serial.print(uprightSaved?1:0);
  Serial.print(F(",ax:")); Serial.print(ax,2);
  Serial.print(F(",ay:")); Serial.print(ay,2);
  Serial.print(F(",az:")); Serial.print(az,2);
  Serial.print(F(",fall:")); Serial.print(fallState);
  Serial.print(F(",cap:")); Serial.print(touchRaw);
  Serial.print(F(",cd:")); Serial.print(countdownLeft);
  Serial.print(F(",accel:")); Serial.println(peakG,2); peakG=0;
}

void setup() {
#if TOUCH_MODE == 1
  pinMode(TOUCH_PIN,INPUT); // module drives HIGH/LOW
#endif
  pinMode(MOTOR_PIN,OUTPUT); analogWrite(MOTOR_PIN,0);
  digitalWrite(BUZZER_PIN,PASSIVE_PIEZO?LOW:!ACTIVE_BUZZER_ON);
  pinMode(BUZZER_PIN,OUTPUT);
  Serial.begin(115200); Wire.begin(); Wire.setClock(100000);
  loadUpright();
  if (!uprightSaved) Serial.println(F("SETUP: stand the cane straight up, hold still, send u"));
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000,true); // avoid hanging forever on a damaged I2C bus
#endif
#if TOUCH_MODE == 2
  touchSensor.set_CS_Timeout_Millis(10); // don't freeze if the copper wire comes loose
#endif
  imuPresent=writeMPU(0x6B,0x01); // wake; gyro PLL
  delay(100); // startup only; no blocking waits during normal operation
  if (imuPresent) {
    // 0x1A=0x02: 94 Hz filter, so short impact spikes aren't smoothed away
    imuPresent=writeMPU(0x1A,0x02) && writeMPU(0x19,0x09) &&
               writeMPU(0x1B,0x10) && writeMPU(0x1C,0x10);
  }
  imuStatus=imuPresent?1:0;
  tofPresent=tof.begin();
  if (tofPresent) tofPresent=tof.startRangeContinuous(50);
  tofStatus=tofPresent?2:0; lastTofMs=millis();
}
void loop() {
  // Run outputs before and after I2C work so the timed buzzer stops promptly.
  updateOutputs(millis());
  checkCommands();
  sampleTouch(millis()); sampleIMU(millis()); sampleToF(millis());
  unsigned long now=millis(); updateOutputs(now); report(now);
}
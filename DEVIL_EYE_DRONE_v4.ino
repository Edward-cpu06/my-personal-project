/*
 * ============================================================
 * QUADCOPTER FIRMWARE — ESP32  (v3 — IR relay + Altitude Hold)
 * Refactored for Modular Readability
 * ============================================================
 */

// ── Libraries ────────────────────────────────────────────────
#include <Bluepad32.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_PN532.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>
#include <IRrecv.h>
#include <IRsend.h>
#include <IRutils.h>

// ── Pin Definitions ──────────────────────────────────────────
#define ESC1_PIN   25
#define ESC2_PIN   26
#define ESC3_PIN   27
#define ESC4_PIN   14

#define PN532_SCK  18
#define PN532_MISO 19
#define PN532_MOSI 23
#define PN532_SS   5

#define MPU_SDA    21
#define MPU_SCL    22

#define BAT_ADC_PIN   34
#define BAT_R_UPPER   47000.0f
#define BAT_R_LOWER   10000.0f
#define BAT_DIV_RATIO ((BAT_R_UPPER + BAT_R_LOWER) / BAT_R_LOWER)
#define BAT_MAX_V    12.6f
#define BAT_MIN_V     9.9f

#define IR_RX_PIN   35
#define IR_TX_PIN    4
#define LED_PIN      2

// ── Configuration Constants ──────────────────────────────────
#define ESC_MIN_US  1000
#define ESC_MAX_US  2000
#define ESC_ARM_US  1000
#define ESC_FREQ    50

#define ROLL_KP    1.2f
#define ROLL_KI    0.04f
#define ROLL_KD    0.8f
#define PITCH_KP   1.2f
#define PITCH_KI   0.04f
#define PITCH_KD   0.8f
#define YAW_KP     2.0f
#define YAW_KI     0.02f
#define YAW_KD     0.0f
#define PID_OUT_MAX  300.0f
#define PID_OUT_MIN -300.0f

#define BMP280_I2C_ADDR    0x77
#define HOVER_THROTTLE     500
#define ALT_KP             4.0f
#define ALT_KI             0.2f
#define ALT_KD             2.0f
#define ALT_PID_MAX        200.0f
#define ALT_PID_MIN       -200.0f
#define ALT_STEP_M         0.3f
#define SEA_LEVEL_HPA      1013.25f

#define LOOP_RATE_HZ    250
#define BAT_CHECK_MS    2000
#define NFC_SCAN_MS     500
#define ALT_READ_MS     40
#define RUMBLE_DURATION 1000
#define STICK_DEADZONE  30

#define IR_BUF_SIZE   1024
#define IR_TIMEOUT_US 5000
#define IR_DEFAULT_KHZ 38

const uint8_t AUTHORIZED_UID[]   = { 0xE1, 0xA6, 0x22, 0x07 };
const uint8_t AUTHORIZED_UID_LEN = 4;

// ── Objects ───────────────────────────────────────────────────
Servo esc1, esc2, esc3, esc4;
Adafruit_PN532 nfc(PN532_SS);
Adafruit_MPU6050 mpu;
Adafruit_BMP280 bmp;
ControllerPtr myControllers[BP32_MAX_GAMEPADS];

IRrecv irReceiver(IR_RX_PIN, IR_BUF_SIZE, IR_TIMEOUT_US, true);
IRsend irSender(IR_TX_PIN, false);
decode_results irResult;

// ── Global State Variables ────────────────────────────────────
bool  armed         = false;
bool  nfcUnlocked   = false;
bool  hoverMode     = false;

int   throttle      = 0;
float rollTarget = 0.0f, pitchTarget = 0.0f, yawTarget = 0.0f;
float angleRoll = 0.0f, anglePitch = 0.0f, angleYaw = 0.0f;

float rollIntegral = 0, rollPrevErr = 0;
float pitchIntegral = 0, pitchPrevErr = 0;
float yawIntegral = 0, yawPrevErr = 0;

float targetAltitude = 0.0f, currentAltitude = 0.0f;
float altIntegral = 0.0f, altPrevErr = 0.0f;

bool prevHoverBtn = false, prevUpBtn = false, prevDownBtn = false;

unsigned long lastLoopUs = 0, lastBatMs = 0, lastNfcMs = 0, lastAltMs = 0;
float current_dt = 0.0f;

float batteryVoltage = 12.6f, batteryPct = 100.0f;
bool  lowBatWarned = false, rumbleActive = false;
unsigned long rumbleStartMs = 0;


// ====================================================================
// 1. SETUP: Initialize all hardware
// ====================================================================
void setup() {
    Serial.begin(115200);
    Serial.println("\n[BOOT] Quadcopter v3 (IR + Altitude Hold) starting...");
    pinMode(LED_PIN, OUTPUT);
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    initMotors();
    initSensors();
    initNFC();
    initIR();
    initBluetooth();

    lastLoopUs = micros();
    lastBatMs = millis();
    lastNfcMs = millis();
    lastAltMs = millis();

    Serial.println("[BOOT] Ready.");
}

// ====================================================================
// 2. MAIN LOOP: The Control Cycle
// ====================================================================
void loop() {
    // 1. Fast Background Tasks
    handleIRRelay();
    stopRumbleIfExpired();
    
    // 2. Timed Tasks (Sensors, Battery, Security)
    readAltitude();
    checkBatterySafety();
    checkNFCAuthorization();

    // 3. The 250Hz Control Gate
    if (timeToRunControlLoop()) {
        readPilotInputs();
        updateIMU();
        
        if (armed) {
            computeFlightLogic();
        } else {
            cutEngines();
        }
    }
    // --- VERIFICATION CODE START ---
    Serial.print("Roll:");
    Serial.print(angleRoll);
    Serial.print(",");
    Serial.print("Pitch:");
    Serial.println(anglePitch);
    // --- VERIFICATION CODE END ---
}

// ====================================================================
// 3. LOGIC MODULES (The Details)
// ====================================================================

bool timeToRunControlLoop() {
    unsigned long nowUs = micros();
    float dt = (nowUs - lastLoopUs) / 1000000.0f;
    if (dt >= (1.0f / LOOP_RATE_HZ)) {
        current_dt = dt;
        lastLoopUs = nowUs;
        return true;
    }
    return false;
}

float pidCompute(float sp, float meas, float kp, float ki, float kd, float &intg, float &prev, float dt, float outMin = PID_OUT_MIN, float outMax = PID_OUT_MAX) {
    float e = sp - meas;
    intg += e * dt;
    if (ki != 0.0f) intg = constrain(intg, outMin / ki, outMax / ki);
    float d = (e - prev) / dt;
    prev = e;
    return constrain(kp * e + ki * intg + kd * d, outMin, outMax);
}

void computeFlightLogic() {
    int effectiveThrottle = throttle;

    if (hoverMode) {
        float altPID = pidCompute(targetAltitude, currentAltitude, ALT_KP, ALT_KI, ALT_KD, altIntegral, altPrevErr, current_dt, ALT_PID_MIN, ALT_PID_MAX);
        effectiveThrottle = constrain(HOVER_THROTTLE + (int)altPID, 0, 1000);
    } else {
        altIntegral = altPrevErr = 0.0f; // Prevent integral spike when switching modes
    }

    float rP = pidCompute(rollTarget, angleRoll, ROLL_KP, ROLL_KI, ROLL_KD, rollIntegral, rollPrevErr, current_dt);
    float pP = pidCompute(pitchTarget, anglePitch, PITCH_KP, PITCH_KI, PITCH_KD, pitchIntegral, pitchPrevErr, current_dt);
    float yP = pidCompute(yawTarget, 0.0f, YAW_KP, YAW_KI, YAW_KD, yawIntegral, yawPrevErr, current_dt);

    if (effectiveThrottle < 50) {
        cutEngines();
    } else {
        motorMix(effectiveThrottle, rP, pP, yP);
    }
}

/*float pidCompute(float sp, float meas, float kp, float ki, float kd, float &intg, float &prev, float dt, float outMin = PID_OUT_MIN, float outMax = PID_OUT_MAX) {
    float e = sp - meas;
    intg += e * dt;
    if (ki != 0.0f) intg = constrain(intg, outMin / ki, outMax / ki);
    float d = (e - prev) / dt;
    prev = e;
    return constrain(kp * e + ki * intg + kd * d, outMin, outMax);
}*/

void motorMix(int thr, float r, float p, float y) {
    int base = map(thr, 0, 1000, ESC_MIN_US, ESC_MAX_US - 100);
    esc1.writeMicroseconds(constrain(base + (int)(-r + p + y), ESC_MIN_US, ESC_MAX_US));
    esc2.writeMicroseconds(constrain(base + (int)( r + p - y), ESC_MIN_US, ESC_MAX_US));
    esc3.writeMicroseconds(constrain(base + (int)( r - p + y), ESC_MIN_US, ESC_MAX_US));
    esc4.writeMicroseconds(constrain(base + (int)(-r - p - y), ESC_MIN_US, ESC_MAX_US));
}

void cutEngines() {
    esc1.writeMicroseconds(ESC_MIN_US);
    esc2.writeMicroseconds(ESC_MIN_US);
    esc3.writeMicroseconds(ESC_MIN_US);
    esc4.writeMicroseconds(ESC_MIN_US);
    rollIntegral = pitchIntegral = yawIntegral = altIntegral = 0;
    rollPrevErr = pitchPrevErr = yawPrevErr = altPrevErr = 0;
}

// ====================================================================
// 4. SENSOR & HARDWARE HELPERS
// ====================================================================

void updateIMU() {
    sensors_event_t a, g, t;
    mpu.getEvent(&a, &g, &t);

    // ── RE-MAPPED MATH FOR 90-DEGREE ROTATION ──
    // If Sensor X = Right, then:
    // Drone Roll (side-to-side) comes from Sensor X
    // Drone Pitch (front-to-back) comes from Sensor Y
    
    float aR = atan2f(a.acceleration.x, a.acceleration.z) * RAD_TO_DEG;
    float aP = atan2f(a.acceleration.y, sqrtf(a.acceleration.x * a.acceleration.x + a.acceleration.z * a.acceleration.z)) * RAD_TO_DEG;

    const float A = 0.98f; // Complementary filter constant

    // We also must swap the Gyroscope inputs to match the new axes
    angleRoll  = A * (angleRoll  + g.gyro.y * RAD_TO_DEG * current_dt) + (1 - A) * aR;
    anglePitch = A * (anglePitch - g.gyro.x * RAD_TO_DEG * current_dt) + (1 - A) * aP;

    // Yaw is still around the Z axis, so it stays the same
    angleYaw  += g.gyro.z * RAD_TO_DEG * current_dt;
    if (angleYaw >  180) angleYaw -= 360;
    if (angleYaw < -180) angleYaw += 360;
}
void readAltitude() {
    unsigned long nowMs = millis();
    if (nowMs - lastAltMs >= ALT_READ_MS) {
        currentAltitude = bmp.readAltitude(SEA_LEVEL_HPA);
        lastAltMs = nowMs;
    }
}

void checkBatterySafety() {
    unsigned long nowMs = millis();
    if (nowMs - lastBatMs >= BAT_CHECK_MS) {
        long s = 0;
        for (int i = 0; i < 16; i++) s += analogRead(BAT_ADC_PIN);
        batteryVoltage = (s / 16.0f) * (3.3f / 4095.0f) * BAT_DIV_RATIO;
        batteryPct = (constrain(batteryVoltage, BAT_MIN_V, BAT_MAX_V) - BAT_MIN_V) / (BAT_MAX_V - BAT_MIN_V) * 100.0f;
        
        if (batteryPct <= 50.0f && !lowBatWarned) {
            lowBatWarned = true;
            triggerRumble();
        }
        if (batteryPct > 52.0f) lowBatWarned = false;

        if (batteryVoltage < BAT_MIN_V && armed) {
            Serial.println("[BAT] CRITICAL — force disarm");
            armed = hoverMode = false;
            cutEngines();
            digitalWrite(LED_PIN, LOW);
        }
        lastBatMs = nowMs;
    }
}

void checkNFCAuthorization() {
    unsigned long nowMs = millis();
    if (!armed && nowMs - lastNfcMs >= NFC_SCAN_MS) {
        irReceiver.disableIRIn(); // Pause IR to read NFC over SPI without conflict
        
        uint8_t uid[7], len = 0;
        if (nfc.readPassiveTargetID(PN532_MIFARE_ISO14443A, uid, &len, 50)) {
            bool ok = (len == AUTHORIZED_UID_LEN);
            if (ok) {
                for (int i = 0; i < AUTHORIZED_UID_LEN; i++) {
                    if (uid[i] != AUTHORIZED_UID[i]) { ok = false; break; }
                }
            }
            if (ok) {
                nfcUnlocked = true;
                Serial.println("[NFC] Authorised — drone unlocked.");
                for (int i = 0; i < 3; i++) {
                    digitalWrite(LED_PIN, HIGH); delay(100);
                    digitalWrite(LED_PIN, LOW); delay(100);
                }
            }
        }
        
        irReceiver.enableIRIn();
        lastNfcMs = nowMs;
    }
}

void handleIRRelay() {
    if (!irReceiver.decode(&irResult)) return;
    
    // Converted to if/else if sequence for flatter logic structure
    if (irResult.decode_type == NEC) irSender.sendNEC(irResult.value, irResult.bits);
    else if (irResult.decode_type == SONY) irSender.sendSony(irResult.value, irResult.bits, 3);
    else if (irResult.decode_type == RC5) irSender.sendRC5(irResult.value, irResult.bits);
    else if (irResult.decode_type == RC6) irSender.sendRC6(irResult.value, irResult.bits);
    else if (irResult.decode_type == SAMSUNG) irSender.sendSAMSUNG(irResult.value, irResult.bits);
    else if (irResult.decode_type == LG) irSender.sendLG(irResult.value, irResult.bits);
    else if (irResult.decode_type == PANASONIC) irSender.sendPanasonic(irResult.address, irResult.value);
    else if (irResult.decode_type == PIONEER) irSender.sendPioneer(irResult.value, irResult.bits);
    else if (irResult.decode_type == SHARP) irSender.sendSharpRaw(irResult.value, irResult.bits);
    else if (irResult.decode_type == DENON) irSender.sendDenon(irResult.value, irResult.bits);
    else if (irResult.decode_type == JVC) irSender.sendJVC(irResult.value, irResult.bits, 0);
    else if (irResult.decode_type == WHYNTER) irSender.sendWhynter(irResult.value, irResult.bits);
    else if (irResult.rawlen > 1) {
        irSender.sendRaw((const uint16_t *)(irResult.rawbuf + 1), irResult.rawlen - 1, IR_DEFAULT_KHZ);
    }
    
    irReceiver.resume();
}

// ====================================================================
// 5. BLUETOOTH & INPUT HELPERS
// ====================================================================

int applyDeadzone(int v) { return (abs(v) < STICK_DEADZONE) ? 0 : v; }

void readPilotInputs() {
    if (!BP32.update()) return;

    for (auto c : myControllers) {
        if (c && c->isConnected() && c->hasData() && c->isGamepad()) {
            
            // Sticks
            throttle    = map(-applyDeadzone(c->axisY()), -511, 512, 0, 1000);
            rollTarget  = map( applyDeadzone(c->axisRX()), -511, 512, -30.0f, 30.0f);
            pitchTarget = map(-applyDeadzone(c->axisRY()), -511, 512, -30.0f, 30.0f);
            yawTarget   = map( applyDeadzone(c->axisX()), -511, 512, -90.0f, 90.0f);

            // Arm / Disarm
            if (c->miscButtons() & 0x04) {
                if (!armed && nfcUnlocked) {
                    armed = true;
                    digitalWrite(LED_PIN, HIGH);
                } else if (!armed && !nfcUnlocked) {
                    c->setRumble(100, 100); delay(200); c->setRumble(0, 0);
                }
            }
            if (c->miscButtons() & 0x02) {
                armed = hoverMode = false;
                cutEngines();
                digitalWrite(LED_PIN, LOW);
            }

            // Hover Toggle
            bool hoverBtn = (c->buttons() & 0x0004) != 0;
            if (hoverBtn && !prevHoverBtn && armed) {
                hoverMode = !hoverMode;
                if (hoverMode) {
                    targetAltitude = currentAltitude;
                    altIntegral = altPrevErr = 0.0f;
                    triggerRumble();
                } else {
                    altIntegral = altPrevErr = 0.0f;
                }
            }
            prevHoverBtn = hoverBtn;

            // Hover Altitude Adjustments
            bool upBtn = (c->dpad() & 0x01) != 0;
            if (upBtn && !prevUpBtn && hoverMode) targetAltitude += ALT_STEP_M;
            prevUpBtn = upBtn;

            bool downBtn = (c->dpad() & 0x02) != 0;
            if (downBtn && !prevDownBtn && hoverMode) {
                targetAltitude -= ALT_STEP_M;
                if (targetAltitude < 0.0f) targetAltitude = 0.0f;
            }
            prevDownBtn = downBtn;

            // IR Test
            if (c->buttons() & 0x0002) {
                irSender.sendNEC(0x00FF02FD, 32);
            }
        }
    }
}

void onConnectedController(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == nullptr) {
            myControllers[i] = ctl;
            digitalWrite(LED_PIN, HIGH); delay(200); digitalWrite(LED_PIN, LOW);
            return;
        }
    }
}

void onDisconnectedController(ControllerPtr ctl) {
    for (int i = 0; i < BP32_MAX_GAMEPADS; i++) {
        if (myControllers[i] == ctl) {
            myControllers[i] = nullptr;
            armed = hoverMode = false;
            cutEngines();
            return;
        }
    }
}

void triggerRumble() {
    for (auto c : myControllers) {
        if (c && c->isConnected()) {
            c->setRumble(200, 200);
            rumbleActive = true;
            rumbleStartMs = millis();
        }
    }
}

void stopRumbleIfExpired() {
    if (rumbleActive && millis() - rumbleStartMs >= RUMBLE_DURATION) {
        for (auto c : myControllers) {
            if (c && c->isConnected()) c->setRumble(0, 0);
        }
        rumbleActive = false;
    }
}

// ====================================================================
// 6. INITIALIZATION ROUTINES
// ====================================================================

void initMotors() {
    for (auto* e : {&esc1, &esc2, &esc3, &esc4}) e->setPeriodHertz(ESC_FREQ);
    esc1.attach(ESC1_PIN, ESC_MIN_US, ESC_MAX_US);
    esc2.attach(ESC2_PIN, ESC_MIN_US, ESC_MAX_US);
    esc3.attach(ESC3_PIN, ESC_MIN_US, ESC_MAX_US);
    esc4.attach(ESC4_PIN, ESC_MIN_US, ESC_MAX_US);
    cutEngines();
    delay(2000);
}

void initSensors() {
    Wire.begin(MPU_SDA, MPU_SCL);
    
    if (!mpu.begin()) while (1) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(200); }
    mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    if (!bmp.begin(BMP280_I2C_ADDR)) while (1) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(400); }
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X1, Adafruit_BMP280::SAMPLING_X4, Adafruit_BMP280::FILTER_X16, Adafruit_BMP280::STANDBY_MS_1);
    
    currentAltitude = bmp.readAltitude(SEA_LEVEL_HPA);
}

void initNFC() {
    SPI.begin(PN532_SCK, PN532_MISO, PN532_MOSI, PN532_SS);
    nfc.begin();
    if (!nfc.getFirmwareVersion()) while (1) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(300); }
    nfc.SAMConfig();
}

void initIR() {
    irReceiver.setUnknownThreshold(12);
    irReceiver.enableIRIn();
    irSender.begin();
}

void initBluetooth() {
    BP32.setup(&onConnectedController, &onDisconnectedController);
    BP32.enableVirtualDevice(false);
}

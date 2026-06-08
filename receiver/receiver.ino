// ================================================================
//  BLUETOOTH ROBOT CONTROLLER — RECEIVER
//  Board  : Arduino Mega 2560
//  Module : HM-10 BLE (Hardware Serial1 — TX1=D18, RX1=D19)
//  Outputs: L298N dual motor driver + 6x SG90 servo motors
// ================================================================
//
//  PACKET FORMAT  (8 bytes, 50 Hz — see transmitter for full spec)
//  ┌──────┬───────┬───────┬───────┬───────┬──────────┬──────────┬─────┐
//  │ 0xAA │ J1_X  │ J1_Y  │ J2_X  │ J2_Y  │ SERVOSEL │ CHECKSUM │0x55 │
//  └──────┴───────┴───────┴───────┴───────┴──────────┴──────────┴─────┘
//
//  MOTOR WIRING NOTE:
//  ENB (D13) is NOT listed in the original pin-map but is required
//  for independent PWM speed control of Motor B (right wheel).
//  Connect L298N ENB pin → Arduino D13.
//
//  POWER NOTE:
//  Power all 6 servos from an external 5 V / 2 A+ supply, NOT from
//  the Arduino 5 V rail. Share a common GND with the Arduino.
//
//  DIFFERENTIAL STEERING ALGORITHM:
//  forwardSpeed = 127 - joy1Y   → positive = forward, negative = backward
//  turnSpeed    = joy1X - 127   → positive = right,   negative = left
//  leftMotor    = forwardSpeed + turnSpeed   (clamped ±255)
//  rightMotor   = forwardSpeed - turnSpeed   (clamped ±255)
//  Both values pass through a 1st-order IIR low-pass filter for
//  smooth acceleration / deceleration (ACCEL_FACTOR controls rate).
//
//  SERVO SELECTION ALGORITHM:
//  Only the servo identified by servoSel (1–6) responds to joy2Y.
//  Each servo's position is stored in servoPos[6] (float, 0–180°).
//  Position persists across servo selections; the inactive servos
//  are never written to — they hold the last commanded position.
//  Movement rate scales proportionally with joystick deflection:
//    delta = (joy2Y - 127) × (SERVO_RATE / 127)  [degrees/packet]
//
//  CONNECTION WATCHDOG:
//  If no valid packet arrives within CONN_TIMEOUT_MS (500 ms),
//  both DC motors are stopped immediately and servos freeze.
// ================================================================

#include <Servo.h>

// ─── EASY CONFIGURATION ─────────────────────────────────────────────────────
#define BT_BAUD          9600

// L298N pins
#define ENA_PIN          8        // PWM — Motor A speed  (Left wheel)
#define IN1_PIN          9        // Motor A direction
#define IN2_PIN          10       // Motor A direction
#define IN3_PIN          11       // Motor B direction
#define IN4_PIN          12       // Motor B direction
#define ENB_PIN          13       // PWM — Motor B speed  (Right wheel) ← WIRE THIS

// Servo signal pins (one per servo, in order 1–6)
const uint8_t SERVO_PINS[6] = {2, 3, 4, 5, 6, 7};

// Driving tuning
#define DEAD_ZONE        10       // Receiver-side dead zone guard (0–127 half-scale)
#define MAX_SPEED        255      // Maximum motor PWM value
#define ACCEL_FACTOR     0.18f    // IIR smoothing factor (0.0 sluggish … 1.0 instant)

// Servo tuning
#define SERVO_MIN_DEG    0        // Minimum servo angle
#define SERVO_MAX_DEG    180      // Maximum servo angle
#define SERVO_RATE       2.5f     // Max degrees per packet at full joystick deflection
                                  // (at 50 Hz → max 125 °/s travel speed)

// Connection watchdog
#define CONN_TIMEOUT_MS  500      // ms with no valid packet → emergency stop

#define DEBUG_MODE       true     // Set false in production to free up Serial
// ────────────────────────────────────────────────────────────────────────────

#define PKT_START        0xAA
#define PKT_END          0x55
#define PKT_LEN          8

// ─── RUNTIME STATE ───────────────────────────────────────────────────────────
Servo         servos[6];
float         servoPos[6]    = {90.0f, 90.0f, 90.0f, 90.0f, 90.0f, 90.0f};

float         leftSpeedF     = 0.0f;
float         rightSpeedF    = 0.0f;

unsigned long lastPktTime    = 0;
bool          connected      = false;

uint8_t       rxBuf[PKT_LEN];
uint8_t       rxIdx          = 0;

// ─── LOW-LEVEL MOTOR HELPERS ─────────────────────────────────────────────────

// Drive one H-bridge half: ena=PWM pin, in1/in2=direction pins, speed=−255…+255
static void motorWrite(uint8_t ena, uint8_t in1, uint8_t in2, int speed) {
    if (speed > 0) {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);
    } else if (speed < 0) {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);
    } else {
        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
    }
    analogWrite(ena, (uint8_t)abs(speed));
}

// Set both wheels independently
static void setMotors(int leftSpeed, int rightSpeed) {
    motorWrite(ENA_PIN, IN1_PIN, IN2_PIN, leftSpeed);
    motorWrite(ENB_PIN, IN3_PIN, IN4_PIN, rightSpeed);
}

// Full stop + reset smoothing state
static void stopMotors() {
    setMotors(0, 0);
    leftSpeedF  = 0.0f;
    rightSpeedF = 0.0f;
}

// ─── DIFFERENTIAL DRIVE CONTROL ──────────────────────────────────────────────
// Called every incoming packet (~50 Hz).
// joy1X: 0=full-left,    127=center, 255=full-right
// joy1Y: 0=full-forward, 127=center, 255=full-backward
void processDrive(uint8_t joy1X, uint8_t joy1Y) {
    int16_t joyFwd  = (int16_t)127 - (int16_t)joy1Y;   // +127=fwd, −128=back
    int16_t joyTurn = (int16_t)joy1X - (int16_t)127;   // +128=right, −127=left

    // Clamp center jitter to zero
    if (joyFwd  > -DEAD_ZONE && joyFwd  < DEAD_ZONE) joyFwd  = 0;
    if (joyTurn > -DEAD_ZONE && joyTurn < DEAD_ZONE) joyTurn = 0;

    // Differential mix — scale to ±MAX_SPEED
    const float scale = (float)MAX_SPEED / 127.0f;
    int targetLeft  = constrain((int)((float)(joyFwd + joyTurn) * scale),
                                -MAX_SPEED, MAX_SPEED);
    int targetRight = constrain((int)((float)(joyFwd - joyTurn) * scale),
                                -MAX_SPEED, MAX_SPEED);

    // 1st-order IIR low-pass — smooth acceleration & deceleration
    leftSpeedF  += ((float)targetLeft  - leftSpeedF)  * ACCEL_FACTOR;
    rightSpeedF += ((float)targetRight - rightSpeedF) * ACCEL_FACTOR;

    setMotors((int)leftSpeedF, (int)rightSpeedF);
}

// ─── SERVO SELECTION & CONTROL ───────────────────────────────────────────────
// Only the servo numbered servoSel (1–6) responds to joy2Y.
// All other servos hold their last commanded position.
// joy2Y: 0=angle decreases, 127=stationary, 255=angle increases
void processServo(uint8_t joy2Y, uint8_t servoSel) {
    if (servoSel < 1 || servoSel > 6) return;
    const uint8_t idx = servoSel - 1;

    float centered = (float)joy2Y - 127.0f;   // −127 … +128

    // Dead zone: no movement when joystick is near center
    if (centered > -(float)DEAD_ZONE && centered < (float)DEAD_ZONE) return;

    // Proportional rate: ±SERVO_RATE degrees at full deflection
    float delta = centered * (SERVO_RATE / 127.0f);

    servoPos[idx] = constrain(servoPos[idx] + delta,
                              (float)SERVO_MIN_DEG, (float)SERVO_MAX_DEG);
    servos[idx].write((int)(servoPos[idx] + 0.5f));   // round to nearest degree
}

// ─── PACKET PARSER ───────────────────────────────────────────────────────────
// Returns true if the 8-byte buffer passes framing + checksum validation.
bool validateAndDispatch(const uint8_t* buf) {
    // Framing checks
    if (buf[0] != PKT_START) return false;
    if (buf[7] != PKT_END)   return false;

    // Checksum: XOR of the 5 payload bytes
    uint8_t expected = buf[1] ^ buf[2] ^ buf[3] ^ buf[4] ^ buf[5];
    if (buf[6] != expected) {
        if (DEBUG_MODE) Serial.println(F("[RX] Checksum mismatch — packet dropped."));
        return false;
    }

    // Dispatch to controllers
    processDrive(buf[1], buf[2]);        // joy1X, joy1Y
    processServo(buf[4], buf[5]);        // joy2Y, servoSel

    if (DEBUG_MODE) {
        const uint8_t srv = buf[5];
        Serial.print(F("[RX] J1X=")); Serial.print(buf[1]);
        Serial.print(F(" J1Y="));    Serial.print(buf[2]);
        Serial.print(F(" J2Y="));    Serial.print(buf[4]);
        Serial.print(F(" SRV="));    Serial.print(srv);
        if (srv >= 1 && srv <= 6) {
            Serial.print(F(" POS="));
            Serial.print(servoPos[srv - 1], 1);
        }
        Serial.print(F(" L="));  Serial.print((int)leftSpeedF);
        Serial.print(F(" R="));  Serial.println((int)rightSpeedF);
    }
    return true;
}

// ─── BLUETOOTH READER (non-blocking, streaming) ──────────────────────────────
// Reads all available bytes from Serial1.
// Re-syncs to 0xAA start byte on any framing error.
void readBluetooth() {
    while (Serial1.available()) {
        uint8_t b = (uint8_t)Serial1.read();

        // Discard bytes until we see the start marker
        if (rxIdx == 0 && b != PKT_START) continue;

        rxBuf[rxIdx++] = b;

        if (rxIdx == PKT_LEN) {
            rxIdx = 0;
            if (validateAndDispatch(rxBuf)) {
                lastPktTime = millis();
                if (!connected) {
                    connected = true;
                    if (DEBUG_MODE) Serial.println(F("[RX] Connection established."));
                }
            }
        }
    }
}

// ─── CONNECTION WATCHDOG ─────────────────────────────────────────────────────
// Triggers an emergency stop if no valid packet arrives within CONN_TIMEOUT_MS.
void checkConnection() {
    if (!connected) return;
    if (millis() - lastPktTime > CONN_TIMEOUT_MS) {
        connected = false;
        stopMotors();
        if (DEBUG_MODE) {
            Serial.print(F("[RX] TIMEOUT (>"));
            Serial.print(CONN_TIMEOUT_MS);
            Serial.println(F(" ms) — motors stopped, servos frozen."));
        }
    }
}

// ─── SETUP ───────────────────────────────────────────────────────────────────
void setup() {
    if (DEBUG_MODE) Serial.begin(115200);
    Serial1.begin(BT_BAUD);    // HM-10 on TX1(D18) / RX1(D19)

    // Motor driver — all outputs LOW initially
    const uint8_t motorPins[] = {ENA_PIN, IN1_PIN, IN2_PIN,
                                  IN3_PIN, IN4_PIN, ENB_PIN};
    for (uint8_t i = 0; i < 6; i++) {
        pinMode(motorPins[i], OUTPUT);
    }
    stopMotors();

    // Servos — attach and move to home position (90°)
    for (uint8_t i = 0; i < 6; i++) {
        servos[i].attach(SERVO_PINS[i]);
        servos[i].write((int)(servoPos[i] + 0.5f));
        delay(20);    // brief stagger to avoid simultaneous inrush current
    }

    if (DEBUG_MODE) {
        Serial.println(F("==================================="));
        Serial.println(F("  BT Robot Receiver — READY"));
        Serial.println(F("  Waiting for BLE connection..."));
        Serial.println(F("==================================="));
    }
}

// ─── MAIN LOOP ───────────────────────────────────────────────────────────────
void loop() {
    readBluetooth();
    checkConnection();
}

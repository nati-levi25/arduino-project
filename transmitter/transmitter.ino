// ================================================================
//  BLUETOOTH ROBOT CONTROLLER — TRANSMITTER
//  Board  : Arduino Uno
//  Module : HM-10 BLE (SoftwareSerial D10/D11)
//  Inputs : 2x Analog Joysticks (A0-A3), 6x Push Buttons (D2-D7)
// ================================================================
//
//  PACKET FORMAT  (8 bytes, 50 Hz)
//  ┌──────┬───────┬───────┬───────┬───────┬──────────┬──────────┬─────┐
//  │ 0xAA │ J1_X  │ J1_Y  │ J2_X  │ J2_Y  │ SERVOSEL │ CHECKSUM │0x55 │
//  │  [0] │  [1]  │  [2]  │  [3]  │  [4]  │   [5]    │   [6]    │ [7] │
//  └──────┴───────┴───────┴───────┴───────┴──────────┴──────────┴─────┘
//  All joystick bytes: 0–255, center = 127
//  CHECKSUM = [1]^[2]^[3]^[4]^[5]
//
//  HM-10 WIRING NOTE:
//  HM-10 operates at 3.3 V logic. Use a voltage divider on the
//  Arduino D11 → HM-10 RX line (e.g. 1kΩ + 2kΩ to GND).
//  The HM-10 TX → Arduino D10 line is safe direct-connected.
//
//  HM-10 PAIRING:
//  One module must be set as Master (AT+ROLE1) and configured to
//  auto-connect to the Slave's MAC address (AT+CON<addr>).
//  Use AT+BAUD0 on both modules if running at 9600 baud (default).
// ================================================================

#include <SoftwareSerial.h>

// ─── EASY CONFIGURATION ─────────────────────────────────────────────────────
#define BT_RX_PIN        10       // Arduino D10 ← HM-10 TX
#define BT_TX_PIN        11       // Arduino D11 → HM-10 RX  (use voltage divider!)
#define BT_BAUD          9600

#define JOY1_X_PIN       A0       // Drive joystick: left / right
#define JOY1_Y_PIN       A1       // Drive joystick: forward / backward
#define JOY2_X_PIN       A2       // Servo joystick: secondary axis (reserved)
#define JOY2_Y_PIN       A3       // Servo joystick: primary axis (up/down)

#define TX_INTERVAL_MS   20       // Packet transmit period — 50 Hz
#define DEAD_ZONE        20       // Joystick dead zone (0–127 half-scale)
#define DEBOUNCE_MS      50       // Button debounce window

#define DEBUG_MODE       true     // Set false to suppress Serial Monitor output
// ────────────────────────────────────────────────────────────────────────────

#define PKT_START        0xAA
#define PKT_END          0x55
#define PKT_LEN          8

// Button → servo index mapping: BTN_PINS[i] selects servo (i+1)
const uint8_t BTN_PINS[6] = {2, 3, 4, 5, 6, 7};

// ─── RUNTIME STATE ───────────────────────────────────────────────────────────
SoftwareSerial btSerial(BT_RX_PIN, BT_TX_PIN);

uint8_t       selectedServo       = 1;
bool          lastBtnState[6]     = {true, true, true, true, true, true};
unsigned long lastDebounceTime[6] = {0, 0, 0, 0, 0, 0};
unsigned long lastTxTime          = 0;

// ─── PACKET STRUCTURE ────────────────────────────────────────────────────────
struct ControlPacket {
    uint8_t start;
    uint8_t joy1X;      // Drive X  — 0=full-left,  127=center, 255=full-right
    uint8_t joy1Y;      // Drive Y  — 0=full-fwd,   127=center, 255=full-back
    uint8_t joy2X;      // Servo X  — (reserved for future use)
    uint8_t joy2Y;      // Servo Y  — 0=angle-down, 127=center, 255=angle-up
    uint8_t servoSel;   // Active servo number 1–6
    uint8_t checksum;   // XOR of bytes joy1X..servoSel
    uint8_t end;
};

// ─── HELPER FUNCTIONS ────────────────────────────────────────────────────────

// Read a 10-bit ADC pin and compress to 8 bits (0–255)
static inline uint8_t readAxis(uint8_t pin) {
    return (uint8_t)(analogRead(pin) >> 2);
}

// Force values within ±DEAD_ZONE of center (127) to exactly 127
static inline uint8_t applyDeadZone(uint8_t raw) {
    int16_t centered = (int16_t)raw - 127;
    if (centered > -DEAD_ZONE && centered < DEAD_ZONE) return 127;
    return raw;
}

// XOR checksum over the 5 payload bytes
static inline uint8_t calcChecksum(const ControlPacket& p) {
    return p.joy1X ^ p.joy1Y ^ p.joy2X ^ p.joy2Y ^ p.servoSel;
}

// ─── BUTTON READING (non-blocking debounce) ──────────────────────────────────
void readButtons() {
    for (uint8_t i = 0; i < 6; i++) {
        bool state = (bool)digitalRead(BTN_PINS[i]);   // HIGH when idle (pullup)

        // Detect falling edge after debounce window expires
        bool risingEdge = (state == LOW && lastBtnState[i] == true);
        if (risingEdge && (millis() - lastDebounceTime[i] > DEBOUNCE_MS)) {
            selectedServo        = i + 1;
            lastDebounceTime[i]  = millis();
#ifdef DEBUG_MODE
            if (DEBUG_MODE) {
                Serial.print(F("[TX] Active servo → "));
                Serial.println(selectedServo);
            }
#endif
        }
        lastBtnState[i] = state;
    }
}

// ─── PACKET TRANSMISSION ─────────────────────────────────────────────────────
void sendPacket() {
    ControlPacket pkt;
    pkt.start    = PKT_START;
    pkt.joy1X    = applyDeadZone(readAxis(JOY1_X_PIN));
    pkt.joy1Y    = applyDeadZone(readAxis(JOY1_Y_PIN));
    pkt.joy2X    = applyDeadZone(readAxis(JOY2_X_PIN));
    pkt.joy2Y    = applyDeadZone(readAxis(JOY2_Y_PIN));
    pkt.servoSel = selectedServo;
    pkt.checksum = calcChecksum(pkt);
    pkt.end      = PKT_END;

    const uint8_t buf[PKT_LEN] = {
        pkt.start,    pkt.joy1X,  pkt.joy1Y,
        pkt.joy2X,    pkt.joy2Y,  pkt.servoSel,
        pkt.checksum, pkt.end
    };
    btSerial.write(buf, PKT_LEN);

    if (DEBUG_MODE) {
        Serial.print(F("[TX] J1X="));  Serial.print(pkt.joy1X);
        Serial.print(F(" J1Y="));      Serial.print(pkt.joy1Y);
        Serial.print(F(" J2Y="));      Serial.print(pkt.joy2Y);
        Serial.print(F(" SRV="));      Serial.print(pkt.servoSel);
        Serial.print(F(" CHK=0x"));    Serial.println(pkt.checksum, HEX);
    }
}

// ─── SETUP ───────────────────────────────────────────────────────────────────
void setup() {
    if (DEBUG_MODE) Serial.begin(115200);
    btSerial.begin(BT_BAUD);

    for (uint8_t i = 0; i < 6; i++) {
        pinMode(BTN_PINS[i], INPUT_PULLUP);
    }

    if (DEBUG_MODE) {
        Serial.println(F("==================================="));
        Serial.println(F("  BT Robot Transmitter — READY"));
        Serial.println(F("  Press a button to select servo."));
        Serial.println(F("==================================="));
    }
}

// ─── MAIN LOOP ───────────────────────────────────────────────────────────────
void loop() {
    readButtons();

    if (millis() - lastTxTime >= TX_INTERVAL_MS) {
        lastTxTime = millis();
        sendPacket();
    }
}

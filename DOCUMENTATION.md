# Bluetooth Robot Controller — Project Documentation

## File Structure

```
arduino project/
├── transmitter/
│   └── transmitter.ino   ← Upload to Arduino Uno
├── receiver/
│   └── receiver.ino      ← Upload to Arduino Mega 2560
└── DOCUMENTATION.md
```

---

## 1. Wiring Summary Tables

### Receiver — Arduino Mega 2560

| Component    | Component Pin | Arduino Mega Pin | Notes                                         |
|--------------|---------------|------------------|-----------------------------------------------|
| Servo 1      | Signal        | D2               | PWM signal                                    |
| Servo 2      | Signal        | D3               | PWM signal                                    |
| Servo 3      | Signal        | D4               | PWM signal                                    |
| Servo 4      | Signal        | D5               | PWM signal                                    |
| Servo 5      | Signal        | D6               | PWM signal                                    |
| Servo 6      | Signal        | D7               | PWM signal                                    |
| All Servos   | VCC           | External 5V      | ⚠ Do NOT power 6 servos from Arduino 5V rail |
| All Servos   | GND           | GND (common)     | Share GND with Arduino                        |
| L298N        | ENA           | D8               | PWM — Motor A speed (Left wheel)              |
| L298N        | IN1           | D9               | Motor A direction                             |
| L298N        | IN2           | D10              | Motor A direction                             |
| L298N        | IN3           | D11              | Motor B direction                             |
| L298N        | IN4           | D12              | Motor B direction                             |
| L298N        | **ENB**       | **D13**          | ⚠ ADD THIS WIRE — Motor B speed (Right wheel)|
| HM-10        | TX            | D19 (RX1)        | Direct connection                             |
| HM-10        | RX            | D18 (TX1)        | Direct connection                             |
| HM-10        | VCC           | 3.3V             | 3.3V only — not 5V                            |
| HM-10        | GND           | GND              |                                               |

> **ENB on D13 is required.** Without it, Motor B (right wheel) has no speed
> control and differential steering will not work. Connect L298N ENB → Mega D13.

### Transmitter — Arduino Uno

| Component    | Component Pin | Arduino Uno Pin | Notes                                            |
|--------------|---------------|-----------------|--------------------------------------------------|
| Joystick 1   | VRx           | A0              | Drive: left / right                              |
| Joystick 1   | VRy           | A1              | Drive: forward / backward                        |
| Joystick 2   | VRx           | A2              | Servo: secondary axis (reserved)                 |
| Joystick 2   | VRy           | A3              | Servo: primary control axis                      |
| All Joysticks| VCC           | 5V              |                                                  |
| All Joysticks| GND           | GND             |                                                  |
| Button 1     | Signal        | D2              | Select Servo 1 — other pin to GND                |
| Button 2     | Signal        | D3              | Select Servo 2                                   |
| Button 3     | Signal        | D4              | Select Servo 3                                   |
| Button 4     | Signal        | D5              | Select Servo 4                                   |
| Button 5     | Signal        | D6              | Select Servo 5                                   |
| Button 6     | Signal        | D7              | Select Servo 6                                   |
| HM-10        | TX            | D10             | SoftwareSerial RX — direct connection OK         |
| HM-10        | RX            | D11             | ⚠ Voltage divider required (5V→3.3V) — see below|
| HM-10        | VCC           | 3.3V            | 3.3V only                                        |
| HM-10        | GND           | GND             |                                                  |

> **Voltage divider on D11 → HM-10 RX:**
> Arduino D11 outputs 5V logic; HM-10 RX is 3.3V tolerant maximum.
> Divider: D11 → 1 kΩ → junction → HM-10 RX ; junction → 2 kΩ → GND.
> This divides 5V to ≈3.33V, safe for the HM-10.

---

## 2. Communication Protocol

### Overview

- Transport: HM-10 BLE transparent serial bridge (UART pass-through)
- Baud rate: 9600 bps (default HM-10 factory setting)
- Packet rate: 50 Hz (one packet every 20 ms)
- Direction: Transmitter → Receiver (unidirectional)

### Packet Format

```
Byte  Field        Size   Value / Range
────  ───────────  ─────  ──────────────────────────────────────────────────
[0]   START        1 B    0xAA  — fixed frame start marker
[1]   JOY1_X       1 B    0–255 (center = 127) — drive left/right
[2]   JOY1_Y       1 B    0–255 (center = 127) — drive forward/backward
[3]   JOY2_X       1 B    0–255 (center = 127) — servo secondary axis
[4]   JOY2_Y       1 B    0–255 (center = 127) — servo primary axis
[5]   SERVO_SEL    1 B    1–6  — currently active servo number
[6]   CHECKSUM     1 B    [1]⊕[2]⊕[3]⊕[4]⊕[5] — XOR of payload bytes
[7]   END          1 B    0x55  — fixed frame end marker
────  ───────────  ─────  ──────────────────────────────────────────────────
Total: 8 bytes per packet
```

### Joystick Encoding

All analog axes are sampled at 10 bits (0–1023) and compressed to 8 bits by
right-shifting 2 places (`analogRead(pin) >> 2`). A dead zone of ±20 units
around center (127) is applied; any reading within the dead zone is clamped
to exactly 127 before transmission.

### Error Handling

The receiver performs three validation checks before acting on any packet:

1. **Start byte** — `buf[0] == 0xAA`
2. **End byte**   — `buf[7] == 0x55`
3. **Checksum**   — `buf[6] == buf[1]^buf[2]^buf[3]^buf[4]^buf[5]`

A failure at any stage silently discards the packet. The stream re-synchronises
automatically on the next `0xAA` start byte, so a single corrupted packet does
not desynchronise subsequent frames.

---

## 3. Steering Algorithm

### Inputs

```
joy1Y → forwardSpeed =  127 - joy1Y   range: +127 (full fwd) … -128 (full back)
joy1X → turnSpeed    =  joy1X - 127   range: -127 (full left) … +128 (full right)
```

A dead zone of ±10 is applied on the receiver side as a second guard against
residual noise.

### Differential Mix

```
targetLeft  = (forwardSpeed + turnSpeed) × (255 / 127)   clamped ±255
targetRight = (forwardSpeed - turnSpeed) × (255 / 127)   clamped ±255
```

| Joystick position     | Left motor | Right motor | Result              |
|-----------------------|-----------|-------------|---------------------|
| Full forward          | +255       | +255        | Straight forward    |
| Full backward         | −255       | −255        | Straight backward   |
| Center + full right   | +255       | −255        | Spin right (in place)|
| Full fwd + half right | +255       | +127        | Arc right           |
| Stopped               |   0        |   0         | Brake               |

### Smooth Acceleration (IIR Low-Pass Filter)

Rather than applying target speeds directly, a 1st-order filter is applied
each cycle:

```
leftSpeedF  += (targetLeft  − leftSpeedF)  × ACCEL_FACTOR
rightSpeedF += (targetRight − rightSpeedF) × ACCEL_FACTOR
```

`ACCEL_FACTOR = 0.18` (configurable). At 50 Hz, reaching 95% of a new target
speed takes approximately 7 packets ≈ 140 ms. Increase the factor for snappier
response; decrease for more gradual ramp-up.

### Motor Direction Logic

| Speed value | IN1  | IN2  | Effect          |
|-------------|------|------|-----------------|
| > 0         | HIGH | LOW  | Forward         |
| < 0         | LOW  | HIGH | Backward        |
| = 0         | LOW  | LOW  | Coast / brake   |

PWM value applied to ENA/ENB equals `abs(speed)`.

---

## 4. Servo Selection Mechanism

### State

```cpp
float servoPos[6] = {90, 90, 90, 90, 90, 90};   // degrees, 0–180
uint8_t selectedServo = 1;                        // 1-indexed
```

`servoPos[]` is persistent for the lifetime of the receiver. Each servo
retains its last commanded angle regardless of which servo is currently
selected.

### Selection (Transmitter)

Each of the 6 push buttons is connected between a digital pin (D2–D7) and
GND. The pins use `INPUT_PULLUP`, so they read HIGH at rest and LOW when
pressed. A non-blocking falling-edge detector with a 50 ms debounce window
updates `selectedServo`. The new selection is encoded in every subsequent
packet as `SERVO_SEL`.

### Movement (Receiver)

```
centered = joy2Y − 127               range: −127 … +128
delta    = centered × (2.5 / 127)    degrees per packet
servoPos[sel−1] += delta             clamped to [0, 180]
```

At 50 Hz with `SERVO_RATE = 2.5`:
- Full joystick deflection → 125°/s maximum travel speed
- Half deflection → 62.5°/s
- Center (dead zone) → servo holds position

All other servo indices are not written; the SG90 hardware holds the last
commanded position.

### Example Scenario

```
Button 3 pressed   → selectedServo = 3  (transmitted in every packet)
Joystick 2 pushed  → servoPos[2] increases from 90° toward 180°
Button 5 pressed   → selectedServo = 5
Joystick 2 pushed  → servoPos[4] increases; servoPos[2] stays at 142°
Joystick 2 center  → no servo moves (dead zone)
```

---

## 5. Connection Watchdog

The receiver timestamps every successfully validated packet:

```cpp
lastPktTime = millis();
```

`checkConnection()` runs in every loop iteration. If
`millis() − lastPktTime > 500 ms`:

1. Both DC motors are stopped immediately (`setMotors(0, 0)`)
2. The speed smoothing accumulators are reset to 0
3. All servos freeze (no further writes — hardware holds last angle)
4. The `connected` flag is cleared; a reconnect message is printed when
   valid packets resume

This protects against: BLE range loss, transmitter power failure, cable
disconnect, or any scenario where packets stop arriving.

---

## 6. HM-10 Configuration Notes

Both HM-10 modules ship as **Slave** devices. For auto-connect operation:

1. **Slave (Receiver side)** — leave at factory default (Slave, 9600 baud).
   Note its MAC address with `AT+ADDR?`.

2. **Master (Transmitter side)** — configure via USB serial:
   ```
   AT+ROLE1          → set as Master
   AT+IMME1          → connect immediately on power-up
   AT+CON<ADDR>      → connect to slave MAC (e.g. AT+CON001122334455)
   ```

3. Both modules must use the same baud rate. Default is 9600; if you change
   it use `AT+BAUD<n>` on both (AT+BAUD0 = 9600, AT+BAUD4 = 115200).

Once configured, the modules reconnect automatically on power-up with no
application-level handshake required.

---

## 7. Configuration Quick Reference

### Transmitter (`transmitter.ino`)

| Constant         | Default | Description                              |
|------------------|---------|------------------------------------------|
| `BT_BAUD`        | 9600    | HM-10 serial baud rate                   |
| `TX_INTERVAL_MS` | 20      | Packet period in ms (50 Hz)              |
| `DEAD_ZONE`      | 20      | Joystick center dead zone (0–127 scale)  |
| `DEBOUNCE_MS`    | 50      | Button debounce window in ms             |
| `DEBUG_MODE`     | true    | Enable/disable Serial Monitor output     |

### Receiver (`receiver.ino`)

| Constant           | Default | Description                                   |
|--------------------|---------|-----------------------------------------------|
| `BT_BAUD`          | 9600    | HM-10 serial baud rate                        |
| `DEAD_ZONE`        | 10      | Receiver-side dead zone guard                 |
| `MAX_SPEED`        | 255     | Maximum motor PWM (0–255)                     |
| `ACCEL_FACTOR`     | 0.18    | Acceleration smoothing (0=sluggish, 1=instant)|
| `SERVO_RATE`       | 2.5     | Max degrees/packet at full joystick deflection|
| `CONN_TIMEOUT_MS`  | 500     | Watchdog timeout in ms                        |
| `DEBUG_MODE`       | true    | Enable/disable Serial Monitor output          |

---

## 8. Tuning Tips

- **Jerky movement** → decrease `ACCEL_FACTOR` (try 0.08–0.12)
- **Sluggish response** → increase `ACCEL_FACTOR` (try 0.25–0.35)
- **Servo moves too fast** → decrease `SERVO_RATE` (try 1.0–1.5)
- **Servo too slow for fine control** → increase `SERVO_RATE` (try 3.0–4.0)
- **Motors creep at rest** → increase `DEAD_ZONE` on receiver (try 15–20)
- **Joystick feels unresponsive** → decrease `DEAD_ZONE` on transmitter (try 10)
- **Frequent packet drops** → ensure common GND between Mega and HM-10;
  check 3.3V supply quality; reduce `TX_INTERVAL_MS` to 25 or 30

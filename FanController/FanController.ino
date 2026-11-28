// Fan controller for the FRC battery tester (Arduino Uno R4 Minima).
//
// Drives the three Orion OD1238 4-wire fans with 25 kHz PWM, measures their speed from the tach wires by
// polling, and talks to the main tester (Uno R4 WiFi) as an I2C target at 0x10. The WiFi's Qwiic port
// (Wire1, 3.3 V) reaches this board's SDA/SCL (5 V) through the BSS138 level shifter.
//
// I2C protocol (all multi-byte values little-endian):
//   Main writes 3 bytes:  duty % for fan 1, fan 2, fan 3 (0-100). Writing 1 byte sets all three.
//   Main reads 7 bytes:   fan 1 RPM (uint16), fan 2 RPM (uint16), fan 3 RPM (uint16), status (uint8)
//     status bit 0-2: fan 1-3 stalled (commanded on but no tach pulses for STALL_MS)
//     status bit 7:   failsafe active (no command for COMMAND_TIMEOUT_MS, so all fans forced to 100%)
//
// Failsafes, so the fans only ever fail toward full speed:
//   - No command from the main board for COMMAND_TIMEOUT_MS (or none yet since power-up): all fans 100%.
//   - This sketch hangs: the watchdog resets the board. While it resets the PWM pins float, and each fan's
//     internal pull-up on its PWM wire runs it at 100%.

#include <Wire.h>
#include <WDT.h>
#include <pwm.h>

const uint8_t I2C_ADDRESS = 0x10;

const byte FAN_COUNT = 3;
const int FAN_PWM_PINS[FAN_COUNT] = {3, 5, 6};   // Fan 1-3 PWM (schematic nets "Fan n PWM")
const int FAN_TACH_PINS[FAN_COUNT] = {8, 9, 10}; // Fan 1-3 Tach, 10k pull-ups to this board's 5 V

const float FAN_PWM_FREQ_HZ = 25000.0; // 4-wire fan standard
const unsigned long COMMAND_TIMEOUT_MS = 2000; // Main sends every 250 ms; this allows several misses
const unsigned long WATCHDOG_TIMEOUT_MS = 2000;

// Tach: most fans give 2 open-collector pulses per revolution. Polling sees every edge easily: even at
// 6,000 RPM that's 200 Hz, a 5 ms period, and loop() runs in microseconds.
const byte TACH_PULSES_PER_REV = 2;
const unsigned long TACH_MIN_EDGE_US = 500; // Ignore edges closer than this (glitch filter, ~60,000 RPM)
const unsigned long RPM_WINDOW_MS = 1000; // RPM is recomputed once per window (30 RPM resolution)
const unsigned long STALL_MS = 2000; // Commanded on with no pulses this long = stalled

PwmOut fan_pwm[FAN_COUNT] = {PwmOut(FAN_PWM_PINS[0]), PwmOut(FAN_PWM_PINS[1]), PwmOut(FAN_PWM_PINS[2])};

// Written by the I2C receive handler, read by loop()
volatile uint8_t commanded_duty[FAN_COUNT] = {100, 100, 100};
volatile unsigned long last_command_ms = 0;
volatile bool command_received = false;

// Written by loop(), read by the I2C request handler
volatile uint16_t fan_rpm[FAN_COUNT] = {0, 0, 0};
volatile uint8_t fan_status = 0;

float applied_duty[FAN_COUNT] = {-1.0, -1.0, -1.0}; // What the PWM is set to now (-1 = not set yet)
int last_tach_state[FAN_COUNT];
unsigned long last_edge_us[FAN_COUNT];
unsigned long last_pulse_ms[FAN_COUNT];
unsigned int edge_count[FAN_COUNT];
unsigned long window_start_ms = 0;

void setup() {
  for (byte i = 0; i < FAN_COUNT; i++) {
    fan_pwm[i].begin(FAN_PWM_FREQ_HZ, 100.0); // Full speed until the main board says otherwise
    applied_duty[i] = 100.0;
    pinMode(FAN_TACH_PINS[i], INPUT); // External 10k pull-ups
    last_tach_state[i] = digitalRead(FAN_TACH_PINS[i]);
    last_edge_us[i] = micros();
    last_pulse_ms[i] = millis();
    edge_count[i] = 0;
  }
  window_start_ms = millis();

  Wire.begin(I2C_ADDRESS);
  Wire.onReceive(on_receive);
  Wire.onRequest(on_request);

  WDT.begin(WATCHDOG_TIMEOUT_MS);
}

void loop() {
  WDT.refresh();
  poll_tachs();

  unsigned long now = millis();
  if (now - window_start_ms >= RPM_WINDOW_MS) {
    update_rpm_and_stall(now - window_start_ms, now);
    window_start_ms = now;
  }

  apply_duty(now);
}

// Count falling edges on each tach wire.
void poll_tachs() {
  unsigned long now_us = micros();
  for (byte i = 0; i < FAN_COUNT; i++) {
    int state = digitalRead(FAN_TACH_PINS[i]);
    if (last_tach_state[i] == HIGH && state == LOW && now_us - last_edge_us[i] >= TACH_MIN_EDGE_US) {
      edge_count[i]++;
      last_edge_us[i] = now_us;
      last_pulse_ms[i] = millis();
    }
    last_tach_state[i] = state;
  }
}

void update_rpm_and_stall(unsigned long window_ms, unsigned long now) {
  uint8_t status = fan_status & 0x80; // Keep the failsafe bit; apply_duty() owns it
  for (byte i = 0; i < FAN_COUNT; i++) {
    unsigned long rpm = (unsigned long) edge_count[i] * 60000UL / (TACH_PULSES_PER_REV * window_ms);
    edge_count[i] = 0;
    fan_rpm[i] = rpm > 65535UL ? 65535 : (uint16_t) rpm;

    // A fan is only expected to turn when it's commanded on. Many fans still spin at 0% duty, but some
    // stop, so 0% is never called a stall.
    if (applied_duty[i] > 0.0 && now - last_pulse_ms[i] >= STALL_MS) {
      status |= (1 << i);
    }
  }
  fan_status = status;
}

void apply_duty(unsigned long now) {
  noInterrupts();
  bool received = command_received;
  unsigned long command_ms = last_command_ms;
  uint8_t duty[FAN_COUNT] = {commanded_duty[0], commanded_duty[1], commanded_duty[2]};
  interrupts();

  bool failsafe = !received || now - command_ms > COMMAND_TIMEOUT_MS;
  if (failsafe) {
    fan_status |= 0x80;
  } else {
    fan_status &= ~0x80;
  }

  for (byte i = 0; i < FAN_COUNT; i++) {
    float target = failsafe ? 100.0 : (float) duty[i];
    if (target != applied_duty[i]) {
      // Fan just switched on (or up from 0%): give it STALL_MS from now before calling it stalled
      if (applied_duty[i] <= 0.0 && target > 0.0) {
        last_pulse_ms[i] = now;
      }
      fan_pwm[i].pulse_perc(target);
      applied_duty[i] = target;
    }
  }
}

// I2C write from the main board: 3 bytes (one duty per fan) or 1 byte (all fans).
void on_receive(int count) {
  uint8_t bytes[FAN_COUNT];
  int n = 0;
  while (Wire.available() > 0) {
    uint8_t b = Wire.read();
    if (n < FAN_COUNT) {
      bytes[n] = b;
    }
    n++;
  }
  if (n == 1) {
    bytes[1] = bytes[0];
    bytes[2] = bytes[0];
  } else if (n != FAN_COUNT) {
    return; // Not a valid command; ignore it (the failsafe timer keeps running)
  }
  for (byte i = 0; i < FAN_COUNT; i++) {
    commanded_duty[i] = bytes[i] > 100 ? 100 : bytes[i];
  }
  last_command_ms = millis();
  command_received = true;
}

// I2C read from the main board: 3 RPMs and the status byte.
void on_request() {
  uint8_t reply[7];
  for (byte i = 0; i < FAN_COUNT; i++) {
    uint16_t rpm = fan_rpm[i];
    reply[i * 2] = rpm & 0xFF;
    reply[i * 2 + 1] = rpm >> 8;
  }
  reply[6] = fan_status;
  Wire.write(reply, sizeof(reply));
}

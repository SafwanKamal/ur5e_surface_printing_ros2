// Included once in the V6 controller namespace. Signed motor coordinates:
// + retracts toward top, - pushes toward bottom. Display depth increases downward.
constexpr int TOP = 1, BOTTOM = -1;
constexpr uint8_t TOP_PIN = 12, BOTTOM_PIN = 11;
constexpr long DEFAULT_SEEK_HZ = 100;
constexpr long MIN_SEEK_HZ = 15;
constexpr unsigned long SEEK_TIMEOUT_MS = 1000000UL;
constexpr float FORCE_LIMIT = 40.0f; // provisional FX29 limit, verify for the actual fixture
struct Stored {
  uint32_t magic;
  int32_t span, inverted;
  float gain, inverse_gain;
};
long span = 0, top_pos = 0, bottom_pos = 0;
bool have_top = false, have_bottom = false;
int seeking = 0;
long origin = 0;
unsigned long started_ms = 0, contact_ms = 0, last_sample = 0, last_tx = 0;
bool confirming = false, sensor_ok = false, tared = false, pressure = false;
float counts = 0, baseline = 0, gain = 222.411f / 819.2f, force_n = 0;
float sum_zero = 0, cal_load = 0, setpoint = 0, integral = 0;
unsigned int averaging = 0;
unsigned long duration_ms = 0;
bool pressed(int dir) { return digitalRead(dir == TOP ? TOP_PIN : BOTTOM_PIN) == LOW; }
bool referenced() { return span > 0 && (have_top || have_bottom); }
void saveSettings() {
  Stored s = {0x37584632UL, (int32_t)span, (int32_t)~span, gain, -gain};
  EEPROM.put(64, s);
}
void initSensors() {
  pinMode(TOP_PIN, INPUT_PULLUP);
  pinMode(BOTTOM_PIN, INPUT_PULLUP);
  Stored s = {};
  EEPROM.get(64, s);
  if (s.magic == 0x37584632UL && s.span > 0 && s.span <= 0x7fffffL &&
      s.span == ~s.inverted) span = s.span;
  if (s.magic == 0x37584632UL && s.gain == -s.inverse_gain &&
      s.gain >= 0.1f && s.gain <= 0.6f) gain = s.gain;
#ifdef __AVR__
  ADMUX = _BV(REFS0);
  ADCSRB = 0;
  DIDR0 |= _BV(ADC0D);
  ADCSRA = _BV(ADEN)|_BV(ADATE)|_BV(ADIE)|_BV(ADPS2)|_BV(ADPS1)|_BV(ADPS0);
  ADCSRA |= _BV(ADSC);
#endif
}
void trip(const __FlashStringHelper* why) {
  const int target = seeking;
  stopMotion(false);
  disableDriver();
  Serial.print(F("FAULT "));
  Serial.print(why);
  if (target) {
    Serial.print(target == TOP ? F(" TOP") : F(" BOTTOM"));
    Serial.print(F(" STEPS ")); Serial.print(labs(position_steps-origin));
    Serial.print(F(" D12 ")); Serial.print(pressed(TOP) ? 1 : 0);
    Serial.print(F(" D11 ")); Serial.print(pressed(BOTTOM) ? 1 : 0);
  }
  Serial.println(F(""));
}
void recordEnd(int end) {
  stopMotion(false);
  disableDriver();
  if (end == TOP) { top_pos = position_steps; have_top = true; }
  else { bottom_pos = position_steps; have_bottom = true; }
  if (span && !have_top) top_pos = bottom_pos + span;
  if (span && !have_bottom) bottom_pos = top_pos - span;
  if (have_top && have_bottom) {
    long measured = top_pos - bottom_pos;
    if (measured <= 0) {
      have_top = have_bottom = false;
      trip(F("INVALID_SPAN")); return;
    }
    span = measured;
    saveSettings();
  }
  Serial.print(end == TOP ? F("MARK TOP ") : F("MARK BOTTOM "));
  Serial.print(position_steps);
  Serial.print(F(" SPAN "));
  Serial.println(referenced() ? span : 0);
  Serial.println(F("DONE 0"));
}
bool allowEdge() {
  int dir = direction_sign;
  if (pressed(TOP) && pressed(BOTTOM)) { trip(F("BOTH_LIMITS")); return false; }
  if (dir == BOTTOM && (!sensor_ok || !tared || force_n >= FORCE_LIMIT)) {
    trip(F("FORCE_OR_TARE")); return false;
  }
  if (pressed(dir)) {
    if (!seeking) { trip(dir == TOP ? F("TOP_LIMIT") : F("BOTTOM_LIMIT")); return false; }
    // No step during debounce. Require 25 ms of uninterrupted contact.
    if (!confirming) { confirming = true; contact_ms = millis(); }
    else if (millis() - contact_ms >= 25) recordEnd(dir);
    return false;
  }
  confirming = false;
  // A seek measures the physical stop, even beyond a previously saved mark.
  // Opposite switch alone is telemetry only, including departure from a mark.
  if (seeking) return true;
  if ((dir == TOP && (have_top || referenced()) && position_steps >= top_pos) ||
      (dir == BOTTOM && (have_bottom || referenced()) && position_steps <= bottom_pos)) {
    trip(F("SOFT_LIMIT")); return false;
  }
  return true;
}
bool blocked(int dir) {
  if (pressed(dir) || (dir == TOP ? position_steps >= top_pos : position_steps <= bottom_pos)
      || (dir == BOTTOM && force_n >= FORCE_LIMIT)) {
    Serial.println(F("REJECT LIMIT_OR_FORCE")); return true;
  }
  return false;
}
bool specialCommand(const char* name) {
  if (!strcmp(name, "CLEARTRAVEL")) {
    if (motion_mode != MotionMode::IDLE || averaging || strtok(nullptr," ")) {
      Serial.println(F("REJECT BUSY_OR_ARGS")); return true;
    }
    span = 0; have_top = have_bottom = false; saveSettings();
    Serial.println(F("ACK CLEARTRAVEL")); return true;
  }
  bool top = !strcmp(name,"TOP"), bottom = !strcmp(name,"BOTTOM");
  bool tare = !strcmp(name,"TARE"), cal = !strcmp(name,"CAL"), pi = !strcmp(name,"PRESS");
  if (!top && !bottom && !tare && !cal && !pi) return false;
  if (motion_mode != MotionMode::IDLE || averaging) { Serial.println(F("REJECT BUSY")); return true; }
  long mn = 0, hz = 0, ms = 0;
  if (top || bottom) {
    hz = DEFAULT_SEEK_HZ;
    const char* token = strtok(nullptr, " \t");
    if (token && (!parseLong(token, hz) || hz < MIN_SEEK_HZ || !validRate(hz))) {
      Serial.println(F("REJECT SEEK_RATE")); return true;
    }
  }
  if (((cal || pi) && (!parseLong(strtok(nullptr," "),mn) || mn <= 0 || mn >= 40000)) ||
      (pi && (!parseLong(strtok(nullptr," "),hz) || !validRate(hz) ||
              !parseLong(strtok(nullptr," "),ms) || ms < 1 || ms > 1000000)) ||
      strtok(nullptr," \t")) { Serial.println(F("REJECT ARGUMENT")); return true; }
  if (tare || cal) {
    if (!sensor_ok || (cal && !tared)) { Serial.println(F("REJECT SENSOR_OR_TARE")); return true; }
    averaging = 100; sum_zero = 0; cal_load = mn / 1000.0f;
    if (tare) tared = false;
    return true;
  }
  if (pressed(TOP) && pressed(BOTTOM)) { Serial.println(F("REJECT BOTH_LIMITS")); return true; }
  if (!top && (!sensor_ok || !tared || force_n >= FORCE_LIMIT)) {
    Serial.println(F("REJECT FORCE_OR_TARE")); return true;
  }
  if (pi && (!referenced() || pressed(BOTTOM) || position_steps <= bottom_pos)) {
    Serial.println(F("REJECT NEED_FREE_TRAVEL")); return true;
  }
  origin = position_steps;
  started_ms = millis();
  if (pi) {
    pressure = true; setpoint = mn / 1000.0f; integral = 0; duration_ms = ms;
    beginMotion(MotionMode::CONTINUOUS, BOTTOM, hz, 0, 0);
    actual_rate_hz = 0;
  } else {
    seeking = top ? TOP : BOTTOM;
    beginMotion(MotionMode::CONTINUOUS, seeking, hz, 0, 0);
  }
  Serial.print(F("ACK ")); Serial.println(name);
  return true;
}
void serviceForce() {
  unsigned long now = micros(), dt = now - last_sample;
  if (dt < 5000) return;
  last_sample = now;
#ifdef __AVR__
  noInterrupts();
  uint32_t sum = adc_sum;
  uint16_t n = adc_count;
  adc_sum = 0; adc_count = 0;
  interrupts();
  counts = n ? (float)sum/n : -1;
#else
  counts = analogRead(0);
#endif
  sensor_ok = counts >= 10 && counts <= 1013;
  if (!sensor_ok) tared = false;
  if (averaging) {
    sum_zero += counts;
    if (!sensor_ok) { averaging = 0; Serial.println(F("REJECT SENSOR")); }
    else if (!--averaging) {
      float avg = sum_zero/100;
      if (cal_load > 0) {
        float g = cal_load / (avg-baseline);
        if (avg-baseline >= 20 && g >= 0.1f && g <= 0.6f) {
          gain = g; saveSettings(); Serial.println(F("ACK CAL"));
        } else Serial.println(F("REJECT CAL_RANGE"));
      } else if (avg >= 61.44f && avg <= 143.36f) {
        baseline = avg; tared = true; Serial.println(F("ACK TARE"));
      } else Serial.println(F("REJECT UNLOADED_ZERO_RANGE"));
    }
  }
  force_n = (counts-baseline)*gain;
  if (motion_mode == MotionMode::IDLE) return;
  if (direction_sign == BOTTOM && (!sensor_ok || !tared || force_n >= FORCE_LIMIT)) {
    trip(F("FORCE_OR_TARE")); return;
  }
  if (pressure) {
    if (millis()-started_ms >= duration_ms) {
      stopMotion(false); Serial.println(F("DONE 0")); return;
    }
    float error = setpoint-force_n;
    integral = min((float)target_rate_hz,max(0.0f,integral + 10.0f*error*dt*1e-6f));
    actual_rate_hz = min((float)target_rate_hz,max(0.0f,20.0f*error + integral));
    if (!pulse_is_high && actual_rate_hz >= 1) updateHalfPeriod();
  }
}
// Compact frames stay within the Mega TX ring. Never block a step on telemetry.
void telemetry() {
  static int old_flags = -1;
  int flags = pressed(TOP) | (pressed(BOTTOM)<<1) | (have_top<<2) | (have_bottom<<3)
              | (tared<<4) | (sensor_ok<<5);
  if (millis()-last_tx < 50 && flags == old_flags) return;
  if (Serial.availableForWrite() < 62) return;
  // U + fixed-width hex. 58 bytes including CRLF. Avoid printf/division jitter.
  const uint32_t us = micros();
  long depth = have_top ? top_pos-position_steps :
               have_bottom && span ? span+bottom_pos-position_steps : -1;
  char buf[61] = {'U'};
  char* cursor = buf+1;
  auto hexField = [&cursor](uint32_t value, uint8_t digits) {
    while (digits) {
      uint8_t nibble = (value >> (4 * --digits)) & 15;
      *cursor++ = nibble < 10 ? '0'+nibble : 'A'+nibble-10;
    }
  };
  hexField(us,8);
  hexField(emitted_pulses,8);
  hexField(position_steps,8);
  hexField(depth,4);
  hexField(span,4);
  hexField(lround(counts*10),4);
  hexField(lround(force_n*1000),8);
  hexField(flags,2);
  hexField(seeking ? (seeking == TOP ? 5 : 6) : pressure ? 7 : (int)motion_mode,1);
  hexField(last_rise_us,8);
  // Preserve ordinary V7.1 packets. Extend both counts by one byte only
  // when necessary. Even at 5000 Hz a full 1000 s seek fits in 24 bits.
  if (depth > 32767L || depth < -32768L || span > 65535L) {
    hexField((uint32_t)depth >> 16,2);
    hexField((uint32_t)span >> 16,2);
  }
  *cursor = 0;
  Serial.println(buf);
  last_tx = millis(); old_flags = flags;
}

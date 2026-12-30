#include "firmware_stub/Arduino.h"
#include <cassert>
#include <cstring>
#include <iostream>
uint8_t MCUSR=0; uint32_t fake_us=0; int pins[64]={}; SerialMock Serial;
int adc=100;
int analogRead(int) { return adc; }
#include "../firmware/syringe_v7/syringe_v7.ino"
void send(const char* cmd) { char line[96]; strcpy(line,cmd); handleCommand(line); }
void tick(int count=1, unsigned long step=5000) {
  while(count--) { fake_us+=step; loop(); }
}
bool seen(const char* s) { return Serial.output.find(s)!=std::string::npos; }
int main() {
  pins[12]=pins[11]=HIGH;
  setup(); tick();
  assert(seen("ENABLE_V7_1"));
  send("MOVE -1 100"); assert(seen("REJECT REFERENCE"));
  send("BOTTOM"); assert(seen("REJECT FORCE"));
  adc=200; send("TARE");tick(100);assert(!tared);
  adc=100; send("TARE");tick(100);assert(tared && baseline==100);
  for (const char* bad : {"TOP 0", "BOTTOM 14", "TOP 5001", "BOTTOM -4",
                          "TOP 30.5", "TOP 25 50", "BOTTOM junk"}) {
    send(bad); assert(!seeking && !driver_enabled);
  }
  send("BOTTOM 15");
  assert(seeking==BOTTOM && direction_sign==-1 && target_rate_hz==15 && actual_rate_hz==15);
  assert(seek_timeout_ms>855334UL && seek_timeout_ms<1000000UL);
  fake_us+=140000000;send("PING");serviceWatchdog();assert(seeking==BOTTOM);
  send("ESTOP");assert(!seeking && !driver_enabled);
  send("TOP 250");assert(seeking==TOP && direction_sign==1 && target_rate_hz==250);
  fake_us+=160000;serviceRamp();assert(actual_rate_hz==250);
  send("ESTOP");
  send("TOP");assert(target_rate_hz==100 && seek_timeout_ms==135000UL);
  tick(8);assert(position_steps==4);
  pins[12]=LOW;tick(3);assert(!have_top && position_steps==4);
  pins[12]=HIGH;tick(2);assert(position_steps==5);
  pins[12]=LOW;tick(7);assert(have_top && top_pos==5 && !driver_enabled);
  send("BOTTOM 50");tick(8);pins[12]=HIGH;tick(72);
  pins[11]=LOW;tick(9);
  assert(referenced() && span==20 && bottom_pos==-15 && seen("MARK BOTTOM -15 SPAN 20"));
  send("MOVE 12 100");tick(2);pins[11]=HIGH;tick(22);assert(position_steps==-3);
  send("CYCLE -3 1 2 100");tick(16);assert(position_steps==-7 && seen("DONE 8 POS -7"));
  send("CYCLE_RUN -1 1 6000 100");tick(3);
  pins[12]=LOW;tick(4);assert(seen("FAULT TOP_LIMIT") && !driver_enabled);
  pins[12]=HIGH;
  send("MOVE -40 100");tick(100);assert(position_steps==-15 && seen("FAULT SOFT_LIMIT"));
  send("MOVE 5 100");tick(10);
  send("START -1 100");adc=300;tick();assert(seen("FAULT FORCE_OR_TARE") && !driver_enabled);
  adc=100;tick();send("PRESS 1000 100 200");adc=110;
  long hold=position_steps;tick(42);
  assert(position_steps==hold && motion_mode==MotionMode::IDLE);
  send("TOP");fake_us+=1600000;loop();assert(seen("FAULT WATCHDOG") && !seeking);
  send("TOP");send("ESTOP");assert(!seeking && !driver_enabled);
  pins[12]=pins[11]=LOW;send("TOP");assert(seen("REJECT BOTH_LIMITS"));
  pins[12]=pins[11]=HIGH;adc=0;tick();assert(!sensor_ok && !tared);
  span=0;have_top=have_bottom=false;initSensors();assert(span==20 && !referenced());
  pins[12]=LOW;send("TOP");tick(8);assert(referenced() && top_pos-bottom_pos==20);
  send("CLEARTRAVEL");assert(!referenced() && !span);
  pins[12]=HIGH;
  pins[11]=LOW;send("TOP");tick(230);send("PING");tick(210);
  assert(seen("FAULT SEEK_TRAVEL_OR_STUCK"));
  // Emit a real packed frame for the Python transport test.
  Serial.output.clear(); fake_us+=60000; emitted_pulses=0xfffffff0UL;
  position_steps=-123; force_n=-1.25f; counts=100.5f; telemetry();
  assert(Serial.output.size()==57); std::cout<<Serial.output;
  std::cout<<"V7 hardware shim passed\n";
}

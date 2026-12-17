#include "firmware_stub/Arduino.h"
#include <cassert>
#include <iostream>
#include <cstring>
uint8_t MCUSR=0; uint32_t fake_us=0; int pins[64]={}; SerialMock Serial;
#include "../firmware/syringe_stepper_ramped_enable/syringe_stepper_ramped_enable.ino"
void send(const char* text) {char line[100];strcpy(line,text);handleCommand(line);}
void reset() {fake_us=0;motion_mode=MotionMode::IDLE;position_steps=0;
  driver_enabled=false;Serial.output.clear();setup();}
int main() {
  reset();assert(Serial.output.find("READY SYRINGE_STEPPER_RAMP_ENABLE_V6")!=std::string::npos);
  for(long steps : {-2000L,4000L}) {
    reset();std::string cmd="MOVE "+std::to_string(steps)+" 200";send(cmd.c_str());
    assert(actual_rate_hz==100 && driver_enabled && pins[ENABLE_PIN]==LOW);
    unsigned long heartbeat=millis();
    while(motion_mode!=MotionMode::IDLE && fake_us<60000000) {
      fake_us+=100;loop();
      if(millis()-heartbeat>=1000) {send("PING");heartbeat=millis();}
    }
    assert(motion_mode==MotionMode::IDLE);
    assert(completed_move_steps==(unsigned long)labs(steps) && position_steps==steps);
    assert(Serial.output.find("DONE "+std::to_string(steps)+" POS ")!=std::string::npos);
    fake_us+=300000;loop();assert(!driver_enabled);
  }
  reset();send("START -1 200");fake_us+=100000;serviceRamp();
  assert(actual_rate_hz==200);
  send("STOP");assert(motion_mode==MotionMode::STOPPING);
  assert(Serial.output.find("ACK STOPPING")!=std::string::npos);
  send("ESTOP");assert(motion_mode==MotionMode::IDLE && !driver_enabled);
  assert(Serial.output.find("ACK ESTOP")!=std::string::npos);
  reset();send("START -1 200");fake_us+=21000000;loop();
  assert(motion_mode==MotionMode::IDLE && !driver_enabled);
  assert(Serial.output.find("FAULT WATCHDOG")!=std::string::npos);
  reset();send("MOVE 2000001 200");assert(motion_mode==MotionMode::FINITE);send("ESTOP");
  reset();send("MOVE 2147483648 200");assert(motion_mode==MotionMode::IDLE);
  for (const char *bad : {"CYCLE 0 2 3 100", "CYCLE 1 -1 3 100", "CYCLE 1 1 0 100",
        "CYCLE 1 2 3 5001", "CYCLE 1 2 3 0", "CYCLE -2147483648 1 1 1",
        "CYCLE 2147483647 2147483647 2147483647 5000", "CYCLE 1000 1 1 1",
        "CYCLE 1 2 3", "CYCLE -2 3 4 100 junk"}) {
    reset(); send(bad);
    assert(motion_mode==MotionMode::IDLE && !driver_enabled);
    assert(Serial.output.find("ERROR")!=std::string::npos);
  }
  for (int sign : {-1, 1}) for (int a : {1,3}) for (int b : {1,2,4}) {
    reset();
    std::string cmd="CYCLE "+std::to_string(sign*a)+" "+std::to_string(b)+" 10 375";
    send(cmd.c_str());
    assert(Serial.output.find("ACK CYCLE")!=std::string::npos);
    assert(half_period_us==1334);
    int total=10*(a+b);
    for (int i=0; i<total; ++i) {
      int dir=i%(a+b)<a ? sign : -sign;
      assert(!pulse_is_high && pins[DIRECTION_PIN]==(dir>0?HIGH:LOW));
      fake_us+=half_period_us-1;loop();assert(!pulse_is_high);
      fake_us++;loop();assert(pulse_is_high && actual_rate_hz==375);
      assert(pins[DIRECTION_PIN]==(dir>0?HIGH:LOW));
      fake_us+=half_period_us;loop();
    }
    assert(!pulse_is_high && motion_mode==MotionMode::IDLE);
    assert(position_steps==sign*10*(a-b) && completed_move_steps==(unsigned long)total);
    assert(Serial.output.find("DONE "+std::to_string(total)+" POS ")!=std::string::npos);
    send("MOVE -10 375"); assert(actual_rate_hz==100);send("ESTOP");
  }
  for (const char *stop : {"STOP","ESTOP"}) {
    reset();send("CYCLE -1 2 3 500");fake_us+=1000;loop();assert(pulse_is_high);
    send(stop);fake_us+=100000;loop();
    assert(!pulse_is_high && !driver_enabled && position_steps==-1 && motion_mode==MotionMode::IDLE);
  }
  reset();send("CYCLE -2 1 100 100");fake_us+=1600000;loop();
  assert(!driver_enabled && Serial.output.find("FAULT WATCHDOG")!=std::string::npos);
  reset();send("CYCLE -2 1 100 100");fake_us+=1010000000UL;send("PING");loop();
  assert(!driver_enabled && Serial.output.find("FAULT CYCLE_TIMEOUT")!=std::string::npos);
  reset();send("CYCLE -1 1 500 1");
  for (int i=0;i<2000;i++) {fake_us+=500000;send("PING");loop();}
  assert(motion_mode==MotionMode::IDLE && completed_move_steps==1000 && position_steps==0);
  assert(Serial.output.find("DONE 1000")!=std::string::npos);
  // A leased print can end in either leg.
  reset();send("CYCLE_RUN -3 2 125000 200");
  assert(Serial.output.find("ACK CYCLE_RUN")!=std::string::npos);
  for(int i=0;i<24004;++i) {
    if(i%100==0) send("PING");
    assert(motion_mode==MotionMode::CYCLE && direction_sign==(i%5<3?-1:1));
    fake_us+=2500;loop();assert(pulse_is_high);
    fake_us+=2500;loop();assert(!pulse_is_high);
  }
  assert(position_steps==-4802 && Serial.output.find("DONE ")==std::string::npos);
  send("ESTOP");fake_us+=100000;loop();
  assert(!driver_enabled && motion_mode==MotionMode::IDLE && position_steps==-4802);
  reset();send("CYCLE_RUN 5 3 180000 200");fake_us+=1600000;loop();
  assert(!driver_enabled && Serial.output.find("FAULT WATCHDOG")!=std::string::npos);
  reset();send("CYCLE_RUN 5 3 3000 200");fake_us+=3000000;send("PING");loop();
  assert(!driver_enabled && Serial.output.find("FAULT CYCLE_TIMEOUT")!=std::string::npos);
  reset();send("CYCLE_RUN 1 1 3600001 100");assert(!driver_enabled);
  std::cout<<"V6 cycles and legacy counts, ramp, enable, STOP/ESTOP and watchdog checks passed (host shim)\n";
}

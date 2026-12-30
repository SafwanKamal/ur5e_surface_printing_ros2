#pragma once
#include <cstring>
struct Memory {
  unsigned char bytes[256] = {};
  template<class T> void put(int pos, const T& value) { memcpy(bytes+pos,&value,sizeof(T)); }
  template<class T> void get(int pos, T& value) { memcpy(&value,bytes+pos,sizeof(T)); }
};
static Memory EEPROM;

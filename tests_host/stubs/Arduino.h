#pragma once
#include <stdint.h>
#include <stddef.h>
#include <deque>
#include <string>
#include <sstream>
#include <vector>
#include <cstdio>
#include <cstdarg>

constexpr int LOW=0, HIGH=1, INPUT=0, OUTPUT=1, ADC_11db=3;
constexpr uint32_t SERIAL_8N1=0x800001c, SERIAL_8N2=0x800003c;
extern uint32_t mockMillis;
extern int mockModes[40], mockLevels[40], mockAnalog[40];
extern std::vector<int> mockPinWrites, mockPinModes, mockAnalogReads;
inline uint32_t millis() { return mockMillis; }
inline void delay(unsigned long ms) { mockMillis += ms; }
inline void delayMicroseconds(unsigned long) {}
inline void pinMode(int pin,int mode) { mockModes[pin]=mode; mockPinModes.push_back(pin); }
inline void digitalWrite(int pin,int value) { mockLevels[pin]=value; mockPinWrites.push_back(pin); }
inline int analogRead(int pin) { mockAnalogReads.push_back(pin); return mockAnalog[pin]; }
inline void analogReadResolution(int) {}
inline void analogSetPinAttenuation(int,int) {}

struct HardwareSerial {
  int id;
  uint32_t baud=0, configuration=0;
  int rx=-1,tx=-1;
  size_t rxBuffer=0;
  std::deque<uint8_t> incoming;
  std::vector<uint8_t> outgoing;
  std::string output;
  explicit HardwareSerial(int port=0):id(port) {}
  void begin(unsigned long value) { baud=value; }
  void begin(unsigned long value,uint32_t config,int rxPin,int txPin) {
    baud=value;configuration=config;rx=rxPin;tx=txPin;
  }
  size_t setRxBufferSize(size_t size) { rxBuffer=size;return size; }
  void setRxFIFOFull(int) {}
  void setRxTimeout(int) {}
  int available() { return static_cast<int>(incoming.size()); }
  int read() { if(incoming.empty())return -1;int b=incoming.front();incoming.pop_front();return b; }
  size_t write(const uint8_t* bytes,size_t size) { outgoing.insert(outgoing.end(),bytes,bytes+size);return size; }
  void flush(bool txOnly=true) { if(!txOnly)incoming.clear(); }
  template<class T> void print(const T& value) { std::ostringstream ss;ss<<value;output+=ss.str(); }
  template<class T> void println(const T& value) { print(value);output+='\n'; }
  void println() { output+='\n'; }
  size_t printf(const char* format,...) {
    char buffer[2048];va_list args;va_start(args,format);
    int n=vsnprintf(buffer,sizeof buffer,format,args);va_end(args);
    if(n>0)output.append(buffer,static_cast<size_t>(n)<sizeof buffer ? n:sizeof buffer-1);
    return n>0 ? n:0;
  }
};
extern HardwareSerial Serial,Serial1;

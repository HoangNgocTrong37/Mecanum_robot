#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <deque>
#include <cmath>
#include <cstdio>
using std::abs;
#define HIGH 1
#define LOW 0
#define OUTPUT 1
extern uint32_t g_ms; extern int g_pin[64]; extern int g_pwm[64]; extern bool g_ledc_ok;
extern uint32_t g_us; inline uint32_t millis(){ return g_ms; } inline uint32_t micros(){ return g_us; }
inline void pinMode(int,int){}
inline void digitalWrite(int p,int v){ g_pin[p]=v; }
inline bool ledcAttach(int,int,int){ return g_ledc_ok; }
inline void ledcWrite(int p,int v){ g_pwm[p]=v; }
struct FakeSerial {
  std::deque<char> in; std::string out;
  void begin(long){}
  int available(){ return (int)in.size(); }
  int read(){ if(in.empty()) return -1; char c=in.front(); in.pop_front(); return (unsigned char)c; }
  void println(const char*s){ out+=s; out+="\n"; }
  int availableForWrite(){ return 256; }
  size_t write(const uint8_t*b,size_t n){ out.append((const char*)b,n); return n; }
  void feed(const std::string&s){ for(char c:s) in.push_back(c); }
};
extern FakeSerial Serial;

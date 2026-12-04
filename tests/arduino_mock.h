#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1

typedef uint8_t byte;

template <typename T>
T constrain(T x, T a, T b) {
  return std::min(b, std::max(a, x));
}

struct MockArduinoState {
  unsigned long now_ms = 0;
  unsigned long mock_pulse_us = 5000;  // ~85 cm default
  int pin_digital[32] = {0};
  int pin_pwm[32] = {0};
  std::deque<char> rx_buf;
  std::string tx_log;
};

inline MockArduinoState& mock_state() {
  static MockArduinoState s;
  return s;
}

inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int val) { mock_state().pin_digital[pin] = val; }
inline void analogWrite(int pin, int val) { mock_state().pin_pwm[pin] = val; }
inline void delayMicroseconds(unsigned int) {}
inline unsigned long millis() { return mock_state().now_ms; }
inline unsigned long pulseIn(int, int, unsigned long) { return mock_state().mock_pulse_us; }

struct MockSerial {
  void begin(long) {}
  int available() { return (int)mock_state().rx_buf.size(); }
  int read() {
    if (mock_state().rx_buf.empty()) return -1;
    char c = mock_state().rx_buf.front();
    mock_state().rx_buf.pop_front();
    return (unsigned char)c;
  }
  void print(const char* s) { mock_state().tx_log += s; }
  void print(int v) { mock_state().tx_log += std::to_string(v); }
  void print(long v) { mock_state().tx_log += std::to_string(v); }
  void println(const char* s) { mock_state().tx_log += s; mock_state().tx_log += "\n"; }
  void println(int v) { mock_state().tx_log += std::to_string(v); mock_state().tx_log += "\n"; }
  void println(long v) { mock_state().tx_log += std::to_string(v); mock_state().tx_log += "\n"; }
};

inline MockSerial Serial;

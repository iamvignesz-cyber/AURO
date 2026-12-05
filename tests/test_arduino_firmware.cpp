#define UNIT_TEST
#include "arduino_mock.h"
#include "../arduino/robot_slave/robot_slave.ino"

#include <cassert>
#include <iostream>
#include <string>

static void reset_env(unsigned long pulse_us = 5000) {
  auto& st = mock_state();
  st = MockArduinoState();
  st.mock_pulse_us = pulse_us;
  moving = false;
  rxOverflow = false;
  fault = FAULT_NONE;
  dist = -1;
  obstacleHits = 0;
  sensorFaultHits = 0;
  lastPing = 0;
  stopAt = 0;
  n = 0;
  setup();
}

static std::string send_cmd(const std::string& cmd, unsigned long advance_ms = 0) {
  auto& st = mock_state();
  st.tx_log.clear();
  for (char c : cmd) st.rx_buf.push_back(c);
  st.rx_buf.push_back('\n');
  st.now_ms += advance_ms;
  loop();
  return st.tx_log;
}

int main() {
  // 1. Handshake & initial distance query
  reset_env(5000);  // ~85 cm
  assert(send_cmd("P", 60) == "PONG\n");
  std::string d_resp = send_cmd("D", 0);
  assert(d_resp.find("D,85,OK") == 0);

  // 2. Valid motor command & PWM safety cap (220 clamped to MAX_PWM_ABS=175)
  std::string m_resp = send_cmd("M,150,220,300", 10);
  assert(m_resp == "OK,M,150,175,300\n");
  assert(mock_state().pin_pwm[ENA] == 150);
  assert(mock_state().pin_pwm[ENB] == 175);

  // 3. Watchdog halts motors after duration expires
  mock_state().now_ms += 310;
  loop();
  assert(mock_state().pin_pwm[ENA] == 0);
  assert(mock_state().pin_pwm[ENB] == 0);
  assert(!moving);

  // 4. Reject malformed, out-of-range PWM, and >500ms duration commands
  assert(send_cmd("M,150,150,900", 10) == "ERR,BAD_DUR\n");
  assert(send_cmd("M,300,150,200", 10) == "ERR,BAD_PWM\n");
  assert(send_cmd("M,abc,150,200", 10) == "ERR,BAD_ARGS\n");
  assert(send_cmd("M,150,150,200,99", 10) == "ERR,BAD_ARGS\n");
  assert(send_cmd("XYZ", 10) == "ERR,UNKNOWN\n");

  // 5. Ultrasonic sensor failure (pulseIn == 0) must FAIL SAFE (never return 200cm clear)
  reset_env(5000);
  send_cmd("M,150,150,400", 60);
  assert(mock_state().pin_pwm[ENA] == 150);
  mock_state().mock_pulse_us = 0;  // unplugged / missing echo
  for (int k = 0; k < 3; k++) {
    mock_state().now_ms += 60;
    loop();
  }
  assert(fault == FAULT_SENSOR);
  assert(mock_state().pin_pwm[ENA] == 0);
  assert(mock_state().pin_pwm[ENB] == 0);
  assert(send_cmd("D", 0) == "D,-1,FAULT_SENSOR\n");
  // Latched fault must reject motion commands even if sensor starts reading clear again
  mock_state().mock_pulse_us = 5000;
  assert(send_cmd("M,150,150,200", 60) == "ERR,LATCHED,FAULT_SENSOR\n");
  assert(mock_state().pin_pwm[ENA] == 0);
  // Explicit reset succeeds only when sensor is healthy & clear
  assert(send_cmd("R", 0) == "OK,RESET\n");
  assert(send_cmd("M,150,150,200", 0) == "OK,M,150,150,200\n");

  // 6. Obstacle < 20cm (2 consecutive hits) latches FAULT_OBSTACLE and NEVER auto-resumes
  reset_env(700);  // ~12 cm
  mock_state().now_ms += 60; loop();
  mock_state().now_ms += 60; loop();
  assert(fault == FAULT_OBSTACLE);
  assert(mock_state().pin_pwm[ENA] == 0);
  // Obstacle moves away -> still latched!
  mock_state().mock_pulse_us = 5000;
  mock_state().now_ms += 60; loop();
  assert(fault == FAULT_OBSTACLE);
  assert(send_cmd("M,150,150,200", 0) == "ERR,LATCHED,FAULT_OBSTACLE\n");
  // Reset while blocked fails; reset while clear succeeds
  mock_state().mock_pulse_us = 700;
  assert(send_cmd("R", 0) == "ERR,RESET_BLOCKED\n");
  mock_state().mock_pulse_us = 5000;
  assert(send_cmd("R", 0) == "OK,RESET\n");

  // 7. Explicit E-Stop (E) latches FAULT_ESTOP until R
  assert(send_cmd("M,150,150,400", 0) == "OK,M,150,150,400\n");
  assert(send_cmd("E", 10) == "OK,ESTOP\n");
  assert(mock_state().pin_pwm[ENA] == 0);
  assert(send_cmd("M,150,150,200", 0) == "ERR,LATCHED,FAULT_ESTOP\n");
  assert(send_cmd("R", 0) == "OK,RESET\n");

  // 8. Empty-field & whitespace strict parsing + overflow tail-injection guard
  assert(send_cmd("M,,150,200", 0) == "ERR,BAD_ARGS\n");
  assert(send_cmd("M,150,,200", 0) == "ERR,BAD_ARGS\n");
  assert(send_cmd("M, 150,150,200", 0) == "ERR,BAD_ARGS\n");
  assert(send_cmd("M,+150,150,200", 0) == "ERR,BAD_ARGS\n");

  // Simulate split UART overflow followed by trailing ",M,150,150,200\n" in next loop()
  mock_state().tx_log.clear();
  for (int k = 0; k < 55; k++) mock_state().rx_buf.push_back('A');
  loop();
  assert(mock_state().tx_log == "ERR,OVERFLOW\n");
  assert(send_cmd("M,150,150,200", 0) == "");
  assert(mock_state().pin_pwm[ENA] == 0);
  assert(send_cmd("P", 0) == "PONG\n");

  // 9. Startup with blocked/unplugged sensor fails closed on immediate M command
  reset_env(0);
  assert(send_cmd("M,150,150,200", 0) == "ERR,BLOCKED\n");
  assert(mock_state().pin_pwm[ENA] == 0);

  std::cout << "ARDUINO_FIRMWARE_CPP_TESTS_PASS (9/9 scenarios)\n";
  return 0;
}

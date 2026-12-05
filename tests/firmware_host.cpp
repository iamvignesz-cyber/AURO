// Runs the real firmware on the host: one stdin request per line, firmware output then "<END>".
// "!pulse <us>" sets the simulated echo; "!pwm" prints both enable pins.
#define UNIT_TEST
#include "arduino_mock.h"
#include "../arduino/robot_slave/robot_slave.ino"

#include <iostream>
#include <string>

int main() {
  setup();
  std::string line;
  while (std::getline(std::cin, line)) {
    auto& st = mock_state();
    st.tx_log.clear();
    st.now_ms += 20;
    if (line.rfind("!pulse ", 0) == 0) {
      st.mock_pulse_us = std::stoul(line.substr(7));
      for (int k = 0; k < 4; k++) { st.now_ms += 60; loop(); }
    } else if (line == "!pwm") {
      st.tx_log = std::to_string(st.pin_pwm[ENA]) + "," + std::to_string(st.pin_pwm[ENB]) + "\n";
    } else {
      for (char c : line) st.rx_buf.push_back(c);
      st.rx_buf.push_back('\n');
      loop();
    }
    std::cout << st.tx_log << "<END>" << std::endl;
  }
  return 0;
}

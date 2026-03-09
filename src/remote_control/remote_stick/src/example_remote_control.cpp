/**
 * @file example_remote_control.cpp
 * @brief Example: use RemoteControl class (no ROS2)
 */

#include "remote_stick/remote_control.h"

#include <cmath>
#include <csignal>
#include <iostream>
#include <thread>

static volatile bool g_running = true;

void signalHandler(int) {
  g_running = false;
}

int main(int argc, char* argv[]) {
  const char* dev = (argc > 1) ? argv[1] : "/dev/input/js0";

  remote_stick::RemoteControl rc;

  rc.register_callback([](const remote_stick::RemoterValue& rv) {
    std::cout << "RemoterValue @ " << rv.timestamp << " ns\n";
    for (size_t i = 0; i < rv.switch_names.size(); ++i) {
      if (rv.switch_values[i] != 0) {
        std::cout << "  " << rv.switch_names[i] << "=" << rv.switch_values[i] << "\n";
      }
    }
    for (size_t i = 0; i < rv.joystick_names.size(); ++i) {
      const auto& j = rv.joystick_values[i];
      if (std::fabs(j.x) > 0.01f || std::fabs(j.y) > 0.01f) {
        std::cout << "  " << rv.joystick_names[i] << " x=" << j.x << " y=" << j.y << "\n";
      }
    }
  });

  rc.start(dev);
  std::cout << "RemoteControl started on " << dev << ". Press Ctrl+C to exit.\n";

  signal(SIGINT, signalHandler);
  while (g_running) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  rc.stop();
  std::cout << "Stopped.\n";
  return 0;
}

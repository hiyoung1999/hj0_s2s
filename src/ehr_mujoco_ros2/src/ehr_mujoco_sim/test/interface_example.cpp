#include <atomic>
#include <cmath>
#include <csignal>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <thread>

#include "ehr_mujoco_interface.h"

namespace {

std::atomic<bool> g_running{true};

void signal_handler(int) {
  g_running.store(false);
}

void print_usage(const std::string& executable_name) {
  std::cout << "Usage: " << executable_name << " <xml_path> [--no-run]" << std::endl;
  std::cout << "  <xml_path>  Absolute or relative path to the MuJoCo XML model." << std::endl;
  std::cout << "  --no-run    Skip launching the MuJoCo simulation thread (dry run)." << std::endl;
  std::cout << std::endl;
  std::cout << "Example:" << std::endl;
  std::cout << "  " << executable_name << " ./models/robot.xml" << std::endl;
}

}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, signal_handler);

  if (argc < 2) {
    print_usage(argv[0]);
    return 0;
  }

  const std::string xml_path = argv[1];
  bool dry_run = false;
  if (argc >= 3) {
    const std::string option = argv[2];
    if (option == "--no-run") {
      dry_run = true;
    } else {
      std::cerr << "[example] Unknown option: " << option << std::endl;
      print_usage(argv[0]);
      return 1;
    }
  }

  EHR_Mujoco_Interface mujoco_interface(xml_path);

  std::cout << "[example] XML path : " << mujoco_interface.xml_path() << std::endl;

  std::atomic<bool> first_state_received{false};
  std::atomic<std::size_t> joint_count{0};
  std::atomic<std::size_t> actuator_count{0};
  std::atomic<int64_t> last_state_timestamp{0};
  std::atomic<int> bms_state_count{0};
  std::atomic<int> ee_state_count{0};
  std::atomic<int> joystick_state_count{0};
  std::atomic<int> diagnostic_state_count{0};

  mujoco_interface.SubscribeRobotState([
    &first_state_received,
    &joint_count,
    &actuator_count,
    &last_state_timestamp
  ](const RobotStatePtr& state) {
    if (!state) return;
    if (!first_state_received.load()) {
      const auto joints = state->motor_states.q.size();
      const auto actuators = state->motor_states.tau.size();
      std::cout << "[example] Received initial robot state with "
                << joints << " joints and " << actuators << " actuators." << std::endl;
      joint_count.store(joints);
      actuator_count.store(actuators);
      first_state_received.store(true);
    } else {
      joint_count.store(state->motor_states.q.size());
      actuator_count.store(state->motor_states.tau.size());
    }
    last_state_timestamp.store(state->timestamp);
  });

  mujoco_interface.SubscribeBMSState([&bms_state_count](const BmsStatePtr& state) {
    (void)state;
    bms_state_count.fetch_add(1, std::memory_order_relaxed);
  });

  mujoco_interface.SubscriberEndEffectorState([&ee_state_count](const EEStatePtr& state) {
    (void)state;
    ee_state_count.fetch_add(1, std::memory_order_relaxed);
  });

  mujoco_interface.SubscriberJoystickState([&joystick_state_count](const JoystickStatePtr& state) {
    (void)state;
    joystick_state_count.fetch_add(1, std::memory_order_relaxed);
  });

  mujoco_interface.SubscriberDiagnosticStatus([&diagnostic_state_count](const DiagnosticStatusPtr& status) {
    (void)status;
    diagnostic_state_count.fetch_add(1, std::memory_order_relaxed);
  });

  if (dry_run) {
    std::cout << "[example] Dry run requested. Not launching simulation." << std::endl;
    mujoco_interface.stop_sim();
    return 0;
  }

  if (!EHR_Mujoco_Interface::file_exists(xml_path)) {
    std::cerr << "[example] Provided XML path does not exist. Aborting run." << std::endl;
    std::cerr << "           You can re-run with --no-run to validate parameters only." << std::endl;
    mujoco_interface.stop_sim();
    return 1;
  }

  std::cout << "[example] Launching MuJoCo simulation..." << std::endl;
  if (!mujoco_interface.Init()) {
    std::cerr << "[example] Simulation did not start successfully." << std::endl;
    mujoco_interface.stop_sim();
    return 2;
  }

  std::cout << "[example] Simulation is running. Press Ctrl+C to stop." << std::endl;

  std::atomic<bool> publish_commands{true};
  std::thread command_thread([&]() {
    double phase = 0.0;
    constexpr double amplitude = 0.1;
    constexpr double phase_increment = 0.1;
    while (publish_commands.load()) {
      const auto dof = actuator_count.load();
      if (dof > 0) {
        RobotCmd cmd{};
        cmd.timestamp = last_state_timestamp.load();
        cmd.motor_cmds.q.assign(dof, 0.0);
        cmd.motor_cmds.dq.assign(dof, 0.0);
        cmd.motor_cmds.tau.assign(dof, 0.0);
        cmd.motor_cmds.Kp.assign(dof, 25.0);
        cmd.motor_cmds.Kd.assign(dof, 0.5);
        cmd.motor_cmds.Ki.assign(dof, 0.0);
        cmd.motor_cmds.control_mode.assign(dof, 1);

        for (std::size_t i = 0; i < dof; ++i) {
          cmd.motor_cmds.q[i] = amplitude * std::sin(phase + static_cast<double>(i) * 0.25);
        }

        if (!mujoco_interface.PublishRobotCmd(cmd)) {
          std::cerr << "[example] Failed to publish robot command (bridge not ready)." << std::endl;
        }
      }

      phase += phase_increment;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  std::thread low_level_demo_thread([&]() {
    using namespace std::chrono_literals;
    int wait_cycles = 0;
    while (!first_state_received.load() && publish_commands.load() && g_running.load() && mujoco_interface.is_running()) {
      std::this_thread::sleep_for(50ms);
      ++wait_cycles;
      if (wait_cycles >= 200) break;
    }

    std::cout << "[example] ===== LowLevel SDK demo =====" << std::endl;

    BmsCmd bms_cmd{};
    bms_cmd.switch_cmds = {1};
    const bool bms_publish_ok = mujoco_interface.PublishBMSCmd(bms_cmd);
    std::cout << "[example][BMS] PublishBMSCmd returned "
              << (bms_publish_ok ? "true" : "false (expected in simulation)") << std::endl;

    EECmd ee_cmd{};
    ee_cmd.q = {0.0};
    ee_cmd.dq = {0.0};
    ee_cmd.tau = {0.0};
    ee_cmd.Kp = {0.0};
    ee_cmd.Kd = {0.0};
    ee_cmd.Ki = {0.0};
    ee_cmd.mode = {0};
    const bool ee_publish_ok = mujoco_interface.PublishEndEffectorCmd(ee_cmd);
    std::cout << "[example][EE ] PublishEndEffectorCmd returned "
              << (ee_publish_ok ? "true" : "false (expected in simulation)") << std::endl;

    std::cout << "[example][JS ] Joystick callbacks registered; received count: "
              << joystick_state_count.load() << std::endl;
    std::cout << "[example][DIAG] Diagnostic callbacks registered; received count: "
              << diagnostic_state_count.load() << std::endl;

    std::cout << "[example] ----- LowLevel SDK demo summary -----" << std::endl;
    std::cout << "[example] Robot state callbacks received: "
              << (first_state_received.load() ? "yes" : "no") << std::endl;
    std::cout << "[example] BMS state callbacks received: " << bms_state_count.load() << std::endl;
    std::cout << "[example] End-effector state callbacks received: " << ee_state_count.load() << std::endl;
    std::cout << "[example] Joystick state callbacks received: " << joystick_state_count.load() << std::endl;
    std::cout << "[example] Diagnostic status callbacks received: " << diagnostic_state_count.load() << std::endl;
    std::cout << "[example] ====================================" << std::endl;
  });

  while (g_running.load() && mujoco_interface.is_running()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  std::cout << "[example] Stopping simulation." << std::endl;
  publish_commands.store(false);
  if (command_thread.joinable()) {
    command_thread.join();
  }
  if (low_level_demo_thread.joinable()) {
    low_level_demo_thread.join();
  }

  std::cout << "[example] Callback summary -> BMS:" << bms_state_count.load()
            << " EE:" << ee_state_count.load()
            << " Joystick:" << joystick_state_count.load()
            << " Diagnostic:" << diagnostic_state_count.load() << std::endl;

  mujoco_interface.Estop();
  mujoco_interface.stop_sim();

  return 0;
}

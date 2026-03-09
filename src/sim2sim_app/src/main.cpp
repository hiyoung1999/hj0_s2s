/**
 * sim2sim_app: Standalone MuJoCo + RL controller main.
 * Connects EHR_Mujoco_Interface, SimStateProvider, QuadRLWalk, optionally RemoteControl.
 *
 * Control modes:
 *   Startup: Still mode - output 0, Kp/Kd 0, desired q = current q (no control effort)
 *   START+B: Init mode - interpolate from current joint angles to default over 3s
 *   START+A: Policy mode - use network output for control (only after history filled)
 */
#include <atomic>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <Eigen/Core>

#include "ehr_mujoco_interface.h"
#include "sim2sim_hj0/sim_state_provider.h"
#include "sim2sim_hj0/quad_rl_config.h"
#include "quad_rl_loco.h"
#include "remote_stick/remote_control.h"

#ifndef _WIN32
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif

namespace {
std::atomic<bool> g_running{true};
#ifdef _WIN32
void signal_handler(int) { g_running.store(false); }
void install_signal_handler() {
  std::signal(SIGINT, signal_handler);
}
#else
static int g_sigpipe[2] = {-1, -1};
void signal_handler(int) {
  g_running.store(false);
  if (g_sigpipe[1] >= 0) {
    char c = 1;
    (void)write(g_sigpipe[1], &c, 1);
  }
}
void install_signal_handler() {
  struct sigaction sa {};
  sa.sa_handler = signal_handler;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;
  sigaction(SIGINT, &sa, nullptr);
}
bool interruptible_sleep_ms(int ms) {
  if (g_sigpipe[0] < 0) return false;
  struct pollfd pfd = {g_sigpipe[0], POLLIN, 0};
  int ret = poll(&pfd, 1, ms);
  if (ret > 0 && (pfd.revents & POLLIN)) {
    char buf[64];
    while (read(g_sigpipe[0], buf, sizeof(buf)) > 0) {}
    return true;  // signal received, break main loop
  }
  if (ret < 0 && errno == EINTR) {
    return g_running.load() ? false : true;  // EINTR: break if already requested stop
  }
  return false;
}
#endif
}  // namespace

// Control mode: STILL = no control (output 0, Kp/Kd 0, q=current), INIT = interpolate to default, POLICY = RL network
enum class ControlMode { STILL, INIT, POLICY };

// switch_values indices: UP(0), DOWN(1), LEFT(2), RIGHT(3), A(4), B(5), X(6), Y(7), LB(8), RB(9), LT(10), RT(11), BACK(12), START(13)
static constexpr size_t SW_IDX_START = 13;
static constexpr size_t SW_IDX_A = 4;
static constexpr size_t SW_IDX_B = 5;

int main(int argc, char** argv) {
  install_signal_handler();

  if (argc < 2) {
    std::cerr << "Usage: " << argv[0] << " <xml_path> [config.yaml]\n"
              << "  xml_path    MuJoCo model XML\n"
              << "  config.yaml RL config (default: sim2sim_hj0/config/rl_controller.yaml)\n";
    return 1;
  }

  const std::string xml_path = argv[1];
  std::string config_path = "src/sim2sim_hj0/config/rl_controller.yaml";
  if (argc >= 3) config_path = argv[2];

  if (!EHR_Mujoco_Interface::file_exists(xml_path)) {
    std::cerr << "[sim2sim_app] XML not found: " << xml_path << "\n";
    return 1;
  }

  QuadRLConfig config;
  try {
    config = QuadRLConfig::load_from_yaml(config_path);
  } catch (const std::exception& e) {
    std::cerr << "[sim2sim_app] Failed to load config: " << e.what() << "\n";
    return 1;
  }

  auto state_provider = std::make_shared<SimStateProvider>();
  EHR_Mujoco_Interface mujoco_interface(xml_path);

  mujoco_interface.SubscribeRobotState([state_provider](const RobotStatePtr& s) {
    if (s) state_provider->update_state(s);
  });

  RL::QuadRLWalk controller(state_provider.get(), config);
  controller.ctl_init();

  // Joint order must match interface/bridge: FL(hip,thigh,calf), FR, RL, RR (default_hj0_joint_names)
  const int n_joints = config.action_dim;
  if (static_cast<int>(config.default_jit_pos.size()) != n_joints) {
    std::cerr << "[sim2sim_app] Config default_jit_pos size " << config.default_jit_pos.size()
              << " != action_dim " << n_joints << "\n";
    return 1;
  }
  Eigen::VectorXd default_pos(n_joints);
  for (int i = 0; i < n_joints; ++i) {
    default_pos(i) = config.default_jit_pos[i];
  }

  // Control mode state: STILL at startup, INIT or POLICY via joystick
  std::atomic<int> control_mode{static_cast<int>(ControlMode::STILL)};
  std::mutex init_mutex;
  std::chrono::steady_clock::time_point init_start_time;
  Eigen::VectorXd init_start_q;

  // vel_cmd_scale from config (match training command ranges)
  const double scale_vx = (config.vel_cmd_scale.size() >= 1) ? config.vel_cmd_scale[0] : 4.0;
  const double scale_vy = (config.vel_cmd_scale.size() >= 2) ? config.vel_cmd_scale[1] : 0.6;
  const double scale_wz = (config.vel_cmd_scale.size() >= 3) ? config.vel_cmd_scale[2] : 1.57;

  std::unique_ptr<remote_stick::RemoteControl> remote;
  try {
    remote = std::make_unique<remote_stick::RemoteControl>();
    remote->register_callback([state_provider, &mujoco_interface, &control_mode, &init_mutex,
                               &init_start_time, &init_start_q, &default_pos,
                               scale_vx, scale_vy, scale_wz](
        const remote_stick::RemoterValue& rv) {
      if (rv.joystick_values.size() >= 2) {
        // Joystick: y->vx, x->vy, right_stick_x->wz (scales from config)
        double vx = static_cast<double>(rv.joystick_values[0].y) * scale_vx;
        double vy = static_cast<double>(rv.joystick_values[0].x) * scale_vy;
        double wz = static_cast<double>(rv.joystick_values[1].x) * scale_wz;
        state_provider->update_vel_cmd(vx, vy, wz);
      }
      auto js = std::make_shared<JoystickState>();
      js->timestamp = rv.timestamp;
      for (const auto& jv : rv.joystick_values) {
        js->axes.push_back(jv.x);
        js->axes.push_back(jv.y);
      }
      for (int32_t v : rv.switch_values) js->buttons.push_back(v);
      mujoco_interface.InjectJoystickState(js);
    });
    remote->start();
  } catch (const std::exception& e) {
    std::cerr << "[sim2sim_app] RemoteControl not started (no joystick?): " << e.what() << "\n";
  }

  if (!mujoco_interface.Init()) {
    std::cerr << "[sim2sim_app] MuJoCo init failed\n";
    return 1;
  }

  install_signal_handler();  // Re-register after Init (GLFW may overwrite)

#ifndef _WIN32
  if (pipe(g_sigpipe) == 0) {
    fcntl(g_sigpipe[0], F_SETFL, O_NONBLOCK);
    fcntl(g_sigpipe[1], F_SETFL, O_NONBLOCK);
  }
#endif

  std::cout << "[sim2sim_app] Running. Ctrl+C to stop.\n";
  if (remote && remote->isRunning()) {
    std::cout << "[sim2sim_app] Remote: ready. START+B=Init, START+A=Policy\n";
  } else {
    std::cout << "[sim2sim_app] Remote: not available (no joystick)\n";
  }

  constexpr double dt = 0.02;
  const int sleep_ms = static_cast<int>(dt * 1000);
  while (g_running.load() && mujoco_interface.is_running()) {
    // Poll joystick for mode switch (START+B -> Init, START+A -> Policy)
    if (remote && remote->isRunning()) {
      auto rv = remote->getLatest();
      const bool start_pressed = (rv.switch_values.size() > SW_IDX_START && rv.switch_values[SW_IDX_START] != 0);
      const bool a_pressed = (rv.switch_values.size() > SW_IDX_A && rv.switch_values[SW_IDX_A] != 0);
      const bool b_pressed = (rv.switch_values.size() > SW_IDX_B && rv.switch_values[SW_IDX_B] != 0);
      if (start_pressed && b_pressed) {
        if (control_mode.load() != static_cast<int>(ControlMode::INIT)) {
          control_mode.store(static_cast<int>(ControlMode::INIT));
          Eigen::VectorXd q2 = state_provider->get_q2();
          if (q2.size() >= 6 + static_cast<int>(default_pos.size())) {
            std::lock_guard<std::mutex> lock(init_mutex);
            init_start_time = std::chrono::steady_clock::now();
            init_start_q = q2.tail(default_pos.size());
          }
          std::cout << "[sim2sim_app] Mode: INIT (START+B)\n";
        }
      } else if (start_pressed && a_pressed) {
        if (control_mode.load() != static_cast<int>(ControlMode::POLICY)) {
          control_mode.store(static_cast<int>(ControlMode::POLICY));
          std::cout << "[sim2sim_app] Mode: POLICY (START+A)\n";
        }
      }
    }

    controller.ctl_ahead_refresh(dt);
    controller.ctl_loop(dt);

    RobotCmd cmd;
    cmd.timestamp = static_cast<int64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());

    cmd.motor_cmds.q.resize(n_joints);
    cmd.motor_cmds.dq.resize(n_joints);
    cmd.motor_cmds.tau.resize(n_joints);
    cmd.motor_cmds.Kp.resize(n_joints);
    cmd.motor_cmds.Kd.resize(n_joints);
    cmd.motor_cmds.Ki.resize(n_joints, 0.0);
    cmd.motor_cmds.control_mode.resize(n_joints, 1);

    if (control_mode.load() == static_cast<int>(ControlMode::STILL)) {
      // Still mode: output 0, Kp/Kd 0, desired q = current q (no control effort)
      Eigen::VectorXd q2 = state_provider->get_q2();
      for (int i = 0; i < n_joints; ++i) {
        cmd.motor_cmds.q[i] = (q2.size() >= 6 + n_joints) ? q2(6 + i) : default_pos(i);
        cmd.motor_cmds.dq[i] = 0.0;
        cmd.motor_cmds.tau[i] = 0.0;
        cmd.motor_cmds.Kp[i] = 0.0;
        cmd.motor_cmds.Kd[i] = 0.0;
      }
    } else if (control_mode.load() == static_cast<int>(ControlMode::INIT)) {
      // Init mode: interpolate from start to default over 3 seconds, all joints
      Eigen::VectorXd q_interp(n_joints);
      {
        std::lock_guard<std::mutex> lock(init_mutex);
        auto elapsed = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - init_start_time).count();
        double alpha = std::min(1.0, elapsed / 3.0);
        if (init_start_q.size() >= n_joints) {
          for (int i = 0; i < n_joints; ++i) {
            q_interp(i) = (1.0 - alpha) * init_start_q(i) + alpha * default_pos(i);
          }
        } else {
          q_interp = default_pos;
        }
      }
      for (int i = 0; i < n_joints; ++i) {
        cmd.motor_cmds.q[i] = q_interp(i);
        cmd.motor_cmds.dq[i] = 0.0;
        cmd.motor_cmds.tau[i] = 0.0;
        cmd.motor_cmds.Kp[i] = (static_cast<int>(config.default_jit_kp.size()) > i)
                                   ? config.default_jit_kp[i] : 200.0;
        cmd.motor_cmds.Kd[i] = (static_cast<int>(config.default_jit_kd.size()) > i)
                                   ? config.default_jit_kd[i] : 5.0;
      }
    } else {
      // Policy mode: use controller output (network used only when history filled)
      // controller.q_out: [base(6), joints(n_joints)], index 6+i = joint i
      for (int i = 0; i < n_joints && 6 + i < controller.q_out.size(); ++i) {
        cmd.motor_cmds.q[i] = controller.q_out(6 + i);
        cmd.motor_cmds.dq[i] = controller.v_out(6 + i);
        cmd.motor_cmds.tau[i] = controller.tau_out(6 + i);
        cmd.motor_cmds.Kp[i] = controller.kp(6 + i);
        cmd.motor_cmds.Kd[i] = controller.kd(6 + i);
      }
    }

    mujoco_interface.PublishRobotCmd(cmd);

#ifdef _WIN32
    std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
#else
    if (interruptible_sleep_ms(sleep_ms)) break;
#endif
  }

#ifndef _WIN32
  if (g_sigpipe[0] >= 0) { close(g_sigpipe[0]); g_sigpipe[0] = -1; }
  if (g_sigpipe[1] >= 0) { close(g_sigpipe[1]); g_sigpipe[1] = -1; }
#endif

  // IMPORTANT: Estop/stop_sim first! remote->stop() joins the joy reader thread
  // which blocks in read() until joystick input - would prevent reaching stop_sim.
  mujoco_interface.Estop();  // calls stop_sim internally
  if (remote && remote->isRunning()) remote->stop();

  std::cout << "[sim2sim_app] Stopped.\n";
  return 0;
}

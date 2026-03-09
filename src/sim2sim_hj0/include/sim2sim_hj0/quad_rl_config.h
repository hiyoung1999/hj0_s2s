/**
 * @file quad_rl_config.h
 * @brief Configuration for QuadRLWalk controller, loadable from YAML.
 */
#pragma once

#include <map>
#include <string>
#include <vector>

#define ROBO_NV 18
#define ALLJIT_NUM 12
#define ALLEJIT_NUM 12

struct QuadRLConfig {
  std::string model_path;
  int obs_dim = 0;
  int action_dim = 0;
  int obs_his_length = 0;
  int action_his_length = 0;
  bool flatten_obs = true;

  std::vector<double> default_jit_pos;
  std::vector<double> default_jit_kp;
  std::vector<double> default_jit_kd;

  std::vector<std::string> obs_terms;
  std::map<std::string, std::vector<double>> obs_clip;
  std::map<std::string, std::vector<double>> obs_fil_gain;

  std::vector<std::string> action_terms;
  std::map<std::string, std::vector<double>> action_clip;
  std::map<std::string, std::vector<double>> action_fil_gain;
  std::map<std::string, double> action_scale;

  /// Velocity command scale [vx, vy, wz] from joystick (match training command ranges)
  std::vector<double> vel_cmd_scale;

  static QuadRLConfig load_from_yaml(const std::string& path);
};

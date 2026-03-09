/**
 * @file quad_rl_config.cpp
 * @brief Implementation of QuadRLConfig::load_from_yaml.
 */
#include "sim2sim_hj0/quad_rl_config.h"

#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <stdexcept>

// Helper: try RL_* key first, then fallback to plain key
static YAML::Node get_node(const YAML::Node& root, const std::string& rl_key, const std::string& plain_key) {
  if (root[rl_key]) return root[rl_key];
  return root[plain_key];
}

QuadRLConfig QuadRLConfig::load_from_yaml(const std::string& path) {
  QuadRLConfig cfg;

  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    throw std::runtime_error(std::string("QuadRLConfig: failed to load YAML: ") + e.what());
  }

  cfg.model_path = get_node(root, "RL_policy_path", "model_path").as<std::string>("");
  // Resolve relative model_path against config file directory
  if (!cfg.model_path.empty()) {
    std::filesystem::path model_p(cfg.model_path);
    if (!model_p.is_absolute()) {
      std::filesystem::path config_dir = std::filesystem::path(path).parent_path();
      cfg.model_path = (config_dir / model_p).lexically_normal().string();
    }
  }
  cfg.obs_dim = get_node(root, "RL_obs_dim", "obs_dim").as<int>(0);
  cfg.action_dim = get_node(root, "RL_action_dim", "action_dim").as<int>(0);
  cfg.obs_his_length = get_node(root, "RL_obs_his_length", "obs_his_length").as<int>(0);
  cfg.action_his_length = get_node(root, "RL_action_his_length", "action_his_length").as<int>(0);
  cfg.flatten_obs = get_node(root, "RL_obs_flatten", "flatten_obs").as<bool>(true);

  if (root["RL_default_jit_pos"] || root["default_jit_pos"]) {
    cfg.default_jit_pos = (root["RL_default_jit_pos"] ? root["RL_default_jit_pos"] : root["default_jit_pos"]).as<std::vector<double>>();
  }
  if (root["RL_jit_kp"] || root["default_jit_kp"]) {
    cfg.default_jit_kp = (root["RL_jit_kp"] ? root["RL_jit_kp"] : root["default_jit_kp"]).as<std::vector<double>>();
  }
  if (root["RL_jit_kd"] || root["default_jit_kd"]) {
    cfg.default_jit_kd = (root["RL_jit_kd"] ? root["RL_jit_kd"] : root["default_jit_kd"]).as<std::vector<double>>();
  }

  if (root["RL_obs_terms"] || root["obs_terms"]) {
    cfg.obs_terms = (root["RL_obs_terms"] ? root["RL_obs_terms"] : root["obs_terms"]).as<std::vector<std::string>>();
  } else {
    cfg.obs_terms = {"omega", "projected_g", "vel_cmd", "jit_pos", "jit_vel", "last_action"};
  }

  const YAML::Node& obs_cfg = root["RL_obs_cfg"] ? root["RL_obs_cfg"] : root["obs_cfg"];
  if (obs_cfg) {
    for (const auto& term : cfg.obs_terms) {
      if (obs_cfg[term]) {
        if (obs_cfg[term]["clip_range"]) {
          cfg.obs_clip[term] = obs_cfg[term]["clip_range"].as<std::vector<double>>();
        }
        if (obs_cfg[term]["fil_gain"]) {
          cfg.obs_fil_gain[term] = obs_cfg[term]["fil_gain"].as<std::vector<double>>();
        }
      }
    }
  }

  if (root["RL_action_terms"] || root["action_terms"]) {
    cfg.action_terms = (root["RL_action_terms"] ? root["RL_action_terms"] : root["action_terms"]).as<std::vector<std::string>>();
  }

  const YAML::Node& action_cfg = root["RL_action_cfg"] ? root["RL_action_cfg"] : root["action_cfg"];
  if (action_cfg) {
    for (YAML::const_iterator it = action_cfg.begin(); it != action_cfg.end(); ++it) {
      std::string key = it->first.as<std::string>();
      if (it->second["clip_range"]) {
        cfg.action_clip[key] = it->second["clip_range"].as<std::vector<double>>();
      }
      if (it->second["fil_gain"]) {
        cfg.action_fil_gain[key] = it->second["fil_gain"].as<std::vector<double>>();
      }
      if (it->second["action_scale"]) {
        cfg.action_scale[key] = it->second["action_scale"].as<double>();
      }
    }
    if (cfg.action_terms.empty()) {
      for (YAML::const_iterator it = action_cfg.begin(); it != action_cfg.end(); ++it) {
        cfg.action_terms.push_back(it->first.as<std::string>());
      }
    }
  } else if (cfg.action_terms.empty()) {
    cfg.action_terms = {"jit_pos"};
  }

  if (root["vel_cmd_scale"]) {
    cfg.vel_cmd_scale = root["vel_cmd_scale"].as<std::vector<double>>();
  }
  if (cfg.vel_cmd_scale.size() < 3) {
    cfg.vel_cmd_scale = {4.0, 0.6, 1.57};  // default: match training lin_vel_x/y, ang_vel_z
  }

  return cfg;
}

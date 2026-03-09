/**
 * @file sim_state_provider.h
 * @brief Provides unified state views (q, v, v_world) from RobotState for sim2sim.
 */
#pragma once

#include <Eigen/Core>
#include <mutex>

#include "DataTypes.h"

struct VelCmd {
  double aim_vx = 0.0;
  double aim_vy = 0.0;
  double aim_wz = 0.0;
};

class SimStateProvider {
 public:
  void update_state(RobotStatePtr s);
  void update_vel_cmd(double vx, double vy, double wz);

  /// [vx, vy, vz, wx, wy, wz] - base linear vel (zeros), omega from IMU gyro
  Eigen::VectorXd get_v_world() const;

  /// [0, 0, 0, roll, pitch, yaw, j0..j11] - euler from IMU quat, joint pos from motor_states.q
  Eigen::VectorXd get_q2() const;

  /// [0, 0, 0, 0, 0, 0, dq0..dq11] - zeros for base 6, joint vel from motor_states.dq
  Eigen::VectorXd get_v() const;

  VelCmd get_vel_cmd() const;

 private:
  RobotStatePtr state_;
  VelCmd vel_cmd_;
  mutable std::mutex mtx_;
};

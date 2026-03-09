#include "sim2sim_hj0/sim_state_provider.h"

#include <Eigen/Geometry>

void SimStateProvider::update_state(RobotStatePtr s) {
  std::lock_guard<std::mutex> lock(mtx_);
  state_ = std::move(s);
}

void SimStateProvider::update_vel_cmd(double vx, double vy, double wz) {
  std::lock_guard<std::mutex> lock(mtx_);
  vel_cmd_.aim_vx = vx;
  vel_cmd_.aim_vy = vy;
  vel_cmd_.aim_wz = wz;
}

Eigen::VectorXd SimStateProvider::get_v_world() const {
  std::lock_guard<std::mutex> lock(mtx_);
  Eigen::VectorXd v_world(6);
  v_world.setZero();
  if (state_ && !state_->imu_state.empty()) {
    const auto& gyro = state_->imu_state[0].gyro;
    v_world(3) = gyro[0];
    v_world(4) = gyro[1];
    v_world(5) = gyro[2];
  }
  return v_world;
}

Eigen::VectorXd SimStateProvider::get_q2() const {
  std::lock_guard<std::mutex> lock(mtx_);
  const int nq = 6 + (state_ ? static_cast<int>(state_->motor_states.q.size()) : 0);
  Eigen::VectorXd q2(nq);
  q2.setZero();
  if (!state_) return q2;

  if (!state_->imu_state.empty()) {
    const auto& quat = state_->imu_state[0].quat;
    const Eigen::Quaterniond q(quat[0], quat[1], quat[2], quat[3]);
    const Eigen::Vector3d euler = q.normalized().toRotationMatrix().eulerAngles(0, 1, 2);
    q2(3) = euler(0);
    q2(4) = euler(1);
    q2(5) = euler(2);
  }
  const auto& qj = state_->motor_states.q;
  for (size_t i = 0; i < qj.size(); ++i) {
    q2(6 + static_cast<int>(i)) = qj[i];
  }
  return q2;
}

Eigen::VectorXd SimStateProvider::get_v() const {
  std::lock_guard<std::mutex> lock(mtx_);
  const int nv = 6 + (state_ ? static_cast<int>(state_->motor_states.dq.size()) : 0);
  Eigen::VectorXd v(nv);
  v.setZero();
  if (!state_) return v;

  const auto& dq = state_->motor_states.dq;
  for (size_t i = 0; i < dq.size(); ++i) {
    v(6 + static_cast<int>(i)) = dq[i];
  }
  return v;
}

VelCmd SimStateProvider::get_vel_cmd() const {
  std::lock_guard<std::mutex> lock(mtx_);
  return vel_cmd_;
}

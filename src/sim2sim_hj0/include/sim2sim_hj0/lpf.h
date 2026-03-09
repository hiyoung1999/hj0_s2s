/**
 * @file lpf.h
 * @brief First-order low-pass filter for Eigen vectors.
 *
 * y[n] = alpha * x[n] + (1 - alpha) * y[n-1]
 * alpha = 1 / (1 + fs / (2*pi*fc))
 */
#pragma once

#include <Eigen/Core>
#include <cmath>

namespace filter {

class Vec_LowPassFilter {
 public:
  Vec_LowPassFilter(double fc, double fs)
      : fc_(fc), fs_(fs),
        alpha_(1.0 / (1.0 + fs / (2.0 * M_PI * fc))) {}

  Eigen::VectorXd filter(const Eigen::VectorXd& x) {
    if (y_prev_.size() != x.size()) {
      y_prev_ = x;
      return x;
    }
    Eigen::VectorXd y = alpha_ * x + (1.0 - alpha_) * y_prev_;
    y_prev_ = y;
    return y;
  }

 private:
  double fc_;
  double fs_;
  double alpha_;
  Eigen::VectorXd y_prev_;
};

}  // namespace filter

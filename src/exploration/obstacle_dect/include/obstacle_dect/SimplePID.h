#include <algorithm>

class SimplePID {
public:
  SimplePID(double kp, double ki, double kd, double dt, double output_limit)
      : kp_(kp), ki_(ki), kd_(kd), dt_(dt), max_output_(output_limit) {}

  double compute(double error) {
    integral_ += error * dt_;
    double derivative = (error - last_error_) / dt_;
    last_error_ = error;

    double output = kp_ * error + ki_ * integral_ + kd_ * derivative;
    output = std::clamp(output, -max_output_, max_output_);
    return output;
  }

  void reset() {
    integral_ = 0.0;
    last_error_ = 0.0;
  }

private:
  double kp_, ki_, kd_, dt_;
  double integral_ = 0.0;
  double last_error_ = 0.0;
  double max_output_;
};
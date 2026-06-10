class YawKalmanFilter {
public:
  YawKalmanFilter(double init_angle, double p, double q, 
    double R_imu = 0.05, double R_odom = 0.08, double R_pose = 0.1)
    : angle_(init_angle), p_(p), q_(q){
      r_ = { R_imu, R_odom, R_pose };
    }

  void predict() {
    // Angle prediction: no control input, so remains unchanged
    // Covariance prediction:
    p_ += q_;
  }

  void update(double imu, double odom, double pose) {
    std::array<double, 3> z = { imu, odom, pose };
    std::array<double, 3> residuals;
    std::array<double, 3> gains;
    double sum_gain = 0.0;

    for (int i = 0; i < 3; ++i) {
      residuals[i] = normalize(z[i] - angle_);
      gains[i] = p_ / (p_ + r_[i]);
      sum_gain += gains[i];
    }

    for (int i = 0; i < 3; ++i) {
      angle_ += gains[i] * residuals[i] / sum_gain;
    }

    p_ *= (1.0 - gains[0]); // Approximate update
    angle_ = normalize(angle_);
  }

  double getAngle() const {
    return angle_;
  }

  void reset() {
    angle_ = 0.0;
    p_ = q_;
  }

private:
  double angle_=0.;
  double p_=0., q_=0.;
  std::array<double, 3> r_={0.,0.,0.};

  double normalize(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
  }
};

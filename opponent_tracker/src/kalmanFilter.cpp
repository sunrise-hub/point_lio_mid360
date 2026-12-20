#include "kalmanFIlter.hpp"
#include <cmath>
#include <stdexcept>
#include <string>


KalmanFilter::KalmanFilter() : process_acceleration_std_(1.0) {
    H_.setZero();
    H_(0, 0) = 1.0;
    H_(1, 1) = 1.0;
    reset();
}

void KalmanFilter::initialize(double px,
                              double py,
                              double timestamp_s,
                              double position_variance,
                              double velocity_variance,
                              double process_acceleration_std,
                              double vx,
                              double vy) {
    validateFinite(px, "px");
    validateFinite(py, "py");
    validateFinite(timestamp_s, "timestamp_s");
    validatePositive(position_variance, "position_variance");
    validatePositive(velocity_variance, "velocity_variance");
    validatePositive(process_acceleration_std, "process_acceleration_std");
    validateFinite(vx, "vx");
    validateFinite(vy, "vy");

    x_.setZero();
    x_(0) = px;
    x_(1) = py;
    x_(2) = vx;
    x_(3) = vy;

    P_.setZero();
    P_(0, 0) = position_variance;
    P_(1, 1) = position_variance;
    P_(2, 2) = velocity_variance;
    P_(3, 3) = velocity_variance;

    F_.setIdentity();
    Q_.setZero();
    R_.setIdentity();

    process_acceleration_std_=process_acceleration_std;
    timestamp_s_ = timestamp_s;
    initialized_ = true;

    last_innovation_.setZero();
    last_innovation_covariance_.setZero();
    last_nis_ = 0.0;
}

void KalmanFilter::reset() {
    x_.setZero();
    P_.setZero();
    F_.setIdentity();
    Q_.setZero();
    R_.setZero();
    timestamp_s_ = std::numeric_limits<double>::quiet_NaN();
    initialized_ = false;
    last_innovation_.setZero();
    last_innovation_covariance_.setZero();
    last_nis_ = 0.0;
}

bool KalmanFilter::predictTo(double timestamp_s) {
    if (!initialized_ || !std::isfinite(timestamp_s)) {
        return false;
    }
    const double dt = timestamp_s - timestamp_s_;
    if (dt < 0.0) {
        return false;
    }
    if (dt > 0.0) {
        buildTransitionAndProcessNoise(dt, process_acceleration_std_, F_, Q_);
        x_ = F_ * x_;
        P_ = F_ * P_ * F_.transpose() + Q_;
        symmetrize(P_);
    }
    timestamp_s_ = timestamp_s;
    return true;
}

std::optional<KalmanFilter::Estimate> KalmanFilter::propagatedTo(
    double timestamp_s) const {
    if (!initialized_ || !std::isfinite(timestamp_s)) {
        return std::nullopt;
    }
    const double dt = timestamp_s - timestamp_s_;
    if (dt < 0.0) {
        return std::nullopt;
    }
    Estimate estimate;
    estimate.state = x_;
    estimate.covariance = P_;
    estimate.timestamp_s = timestamp_s;

    if (dt > 0.0) {
        Eigen::Matrix<double, 4, 4> F;
        Eigen::Matrix<double, 4, 4> Q;
        buildTransitionAndProcessNoise(dt, process_acceleration_std_, F, Q);
        estimate.state = F * x_;
        estimate.covariance = F * P_ * F.transpose() + Q;
        symmetrize(estimate.covariance);
    }

    return estimate;
}

bool KalmanFilter::update(double px,
                          double py,
                          double timestamp_s,
                          double position_variance_x,
                          double position_variance_y) {
    if (!std::isfinite(px) || !std::isfinite(py) ||
        !std::isfinite(timestamp_s) ||
        !std::isfinite(position_variance_x) ||
        !std::isfinite(position_variance_y) ||
        position_variance_x <= 0.0 ||
        position_variance_y <= 0.0) {
        return false;
    }

    if (!predictTo(timestamp_s)) {
        return false;
    }

    R_.setZero();
    R_(0, 0) = position_variance_x;
    R_(1, 1) = position_variance_y;

    const Eigen::Matrix<double, 2, 1> measurement(px, py);
    const Eigen::Matrix<double, 2, 1> innovation = measurement - H_ * x_;
    const Eigen::Matrix<double, 2, 2> S = H_ * P_ * H_.transpose() + R_;

    // 使用 LDLT 求解，而不是显式计算 S 的逆矩阵。
    // 这样通常更稳定，也能减少不必要的数值误差。
    const Eigen::LDLT<Eigen::Matrix<double, 2, 2>> solver(S);
    if (solver.info() != Eigen::Success) {
        return false;
    }

    const Eigen::Matrix<double, 4, 2> K = P_ * H_.transpose() * solver.solve(Eigen::Matrix<double, 2, 2>::Identity());

    x_ += K * innovation;

    // Joseph 形式比简化的 (I-KH)P 更能保持协方差矩阵对称半正定。
    const Eigen::Matrix<double, 4, 4> IKH =
        Eigen::Matrix<double, 4, 4>::Identity() - K * H_;
    P_ = IKH * P_ * IKH.transpose() + K * R_ * K.transpose();
    symmetrize(P_);

    last_innovation_ = innovation;
    last_innovation_covariance_ = S;

    // NIS（Normalized Innovation Squared）可以作为关联门限和调参指标。
    // 关联逻辑本身不放在滤波器内部，这里只保存最近一次的值供上层使用。
    const Eigen::Matrix<double, 2, 1> solved_innovation = solver.solve(innovation);
    last_nis_ = innovation.dot(solved_innovation);

    if (!std::isfinite(last_nis_)) {
        last_nis_ = std::numeric_limits<double>::infinity();
    }

    return true;
}

void KalmanFilter::setProcessAccelerationStd(double value) {
    validatePositive(value, "process_acceleration_std");
    process_acceleration_std_ = value;
}

Eigen::Matrix<double, 2, 2> KalmanFilter::predictedMeasurementCovariance(double position_variance_x, double position_variance_y) const {
    validatePositive(position_variance_x, "position_variance_x");
    validatePositive(position_variance_y, "position_variance_y");

    Eigen::Matrix<double, 2, 2> R;
    R.setZero();
    R(0, 0) = position_variance_x;
    R(1, 1) = position_variance_y;

    return H_ * P_ * H_.transpose() + R;
}

//================================================================================================

double KalmanFilter::processAccelerationStd() const {
    return process_acceleration_std_;
}

const Eigen::Matrix<double, 4, 1>& KalmanFilter::state() const {
    return x_;
}

Eigen::Matrix<double, 2, 1> KalmanFilter::position() const {
    return x_.template head<2>();
}

Eigen::Matrix<double, 2, 1> KalmanFilter::velocity() const {
    return x_.template tail<2>();
}

const Eigen::Matrix<double, 4, 4>& KalmanFilter::covariance() const {
    return P_;
}

double KalmanFilter::timestamp_s() const {
    return timestamp_s_;
}

Eigen::Matrix<double, 2, 4> KalmanFilter::get_H() const {
    return H_;
}

const Eigen::Matrix<double, 2, 1>& KalmanFilter::lastInnovation() const {
    return last_innovation_;
}

const Eigen::Matrix<double, 2, 2>& KalmanFilter::lastInnovationCovariance() const {
    return last_innovation_covariance_;
}

double KalmanFilter::lastNormalizedInnovationSquared() const {
    return last_nis_;
}

bool KalmanFilter::isInitialized() const {
    return initialized_;
}

//================================================================================================

void KalmanFilter::buildTransitionAndProcessNoise(
    double dt,
    double process_acceleration_std,
    Eigen::Matrix<double, 4, 4>& F,
    Eigen::Matrix<double, 4, 4>& Q) {
  
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    const double q_a2 =  process_acceleration_std * process_acceleration_std;

    F.setIdentity();
    F(0, 2) = dt;
    F(1, 3) = dt;

    Q.setZero();
    Q(0, 0) = q_a2 * dt4 / 4.0;
    Q(0, 2) = q_a2 * dt3 / 2.0;
    Q(1, 1) = q_a2 * dt4 / 4.0;
    Q(1, 3) = q_a2 * dt3 / 2.0;
    Q(2, 0) = q_a2 * dt3 / 2.0;
    Q(2, 2) = q_a2 * dt2;
    Q(3, 1) = q_a2 * dt3 / 2.0;
    Q(3, 3) = q_a2 * dt2;
}

void KalmanFilter::symmetrize(Eigen::Matrix<double, 4, 4>& matrix) {
    matrix = (0.5 * (matrix + matrix.transpose())).eval();
}

void KalmanFilter::validateFinite(double value, const char* name) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument(std::string(name) + " must be finite");
    }
}

void KalmanFilter::validatePositive(double value, const char* name) {
    validateFinite(value, name);
    if (value <= 0.0) {
        throw std::invalid_argument(std::string(name) + " must be positive");
    }
}

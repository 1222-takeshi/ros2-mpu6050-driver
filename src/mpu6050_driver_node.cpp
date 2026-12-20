// Copyright 2021 Takeshi Miura
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/timer.hpp>

#include "imu_driver/detail/publisher_qos.hpp"
#include "imu_driver/detail/sample_validation.hpp"
#include "imu_driver/mpu6050_driver.hpp"
#include "imu_driver/wiringpi_i2c.hpp"

static constexpr unsigned int ACCEL_X_OUT = 0x3b;
static constexpr unsigned int ACCEL_Y_OUT = 0x3d;
static constexpr unsigned int ACCEL_Z_OUT = 0x3f;
static constexpr unsigned int TEMP_OUT = 0x41;  // Built-in temperature sensor for diagnostics.
static constexpr unsigned int GYRO_X_OUT = 0x43;
static constexpr unsigned int GYRO_Y_OUT = 0x45;
static constexpr unsigned int GYRO_Z_OUT = 0x47;

static constexpr int PWR_MGMT_1 = 0x6B;
// Axis standby flags: bits[5:3]=gyro XYZ, bits[2:0]=accel XYZ.
static constexpr unsigned int PWR_MGMT_2 = 0x6C;
static constexpr int DEV_ADDR = 0x68;

// MPU6050 sensitivity: ±250°/s range → 131 LSB/(°/s)
static constexpr float GYRO_SENSITIVITY_LSB = 131.0f;
// MPU6050 sensitivity: ±2g range → 16384 LSB/g
static constexpr float ACCEL_SENSITIVITY_LSB = 16384.0f;
// Unit conversion factors
static constexpr float RAD_TO_DEG = 180.0f / M_PI;
static constexpr float DEG_TO_RAD = M_PI / 180.0f;
static constexpr float STANDARD_GRAVITY = 9.80665f;
static constexpr double DEFAULT_PUBLISH_RATE_HZ = 100.0;
static constexpr int64_t MIN_TIMER_PERIOD_MS = 1;
static constexpr float TEMP_WARN_C = 70.0f;
static constexpr float TEMP_ERROR_C = 85.0f;
static constexpr float MAX_ACCEL_MPS2 = 2.5f * STANDARD_GRAVITY;
static constexpr float MAX_GYRO_RADPS = 260.0f * DEG_TO_RAD;
static constexpr double STALE_SAMPLE_PERIOD_MULTIPLIER = 3.0;
static constexpr std::array<double, 9> ORIENTATION_NOT_ESTIMATED_COVARIANCE{
  -1.0, 0.0, 0.0,
  0.0, 0.0, 0.0,
  0.0, 0.0, 0.0,
};
static const std::vector<double> DEFAULT_BIAS(3, 0.0);
static const std::vector<double> DEFAULT_MEASUREMENT_COVARIANCE(9, 0.0);

static bool isValidCovarianceMatrix(const std::array<double, 9> & covariance)
{
  constexpr double kRelativeTolerance = 1e-12;
  double scale = 0.0;
  for (const double value : covariance) {
    scale = std::max(scale, std::fabs(value));
  }
  if (scale == 0.0) {
    return true;  // ROS uses the all-zero matrix for unknown covariance.
  }

  std::array<double, 9> normalized{};
  for (std::size_t i = 0; i < covariance.size(); ++i) {
    normalized[i] = covariance[i] / scale;
  }

  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = row + 1; column < 3; ++column) {
      if (std::fabs(normalized[row * 3 + column] - normalized[column * 3 + row]) >
        kRelativeTolerance)
      {
        return false;
      }
    }
  }

  // Shift eigenvalues by the tolerance before testing the symmetric part.
  // The parser has already rejected negative diagonal entries.
  constexpr long double shift = kRelativeTolerance;
  long double a = normalized[0] + shift;
  long double b = 0.5L * (normalized[1] + normalized[3]);
  long double c = 0.5L * (normalized[2] + normalized[6]);
  long double d = normalized[4] + shift;
  long double e = 0.5L * (normalized[5] + normalized[7]);
  long double f = normalized[8] + shift;

  // Pivot on the largest diagonal to limit cancellation, then check the
  // 2x2 Schur complement without expanding a near-zero 3x3 determinant.
  if (d > a) {
    std::swap(a, d);
    std::swap(c, e);
  }
  if (f > a) {
    std::swap(a, f);
    std::swap(b, e);
  }
  d -= b * b / a;
  e -= b * c / a;
  f -= c * c / a;
  return d >= 0 && f >= 0 && d * f >= e * e;
}

Mpu6050Driver::Mpu6050Driver(
  const std::string & node_name,
  const rclcpp::NodeOptions & node_options,
  II2CInterface * i2c)
: rclcpp::Node(node_name, node_options),
  diagnostic_updater_(this)
{
  if (i2c == nullptr) {
    owned_i2c_ = std::make_unique<WiringPiI2C>();
    i2c_ = owned_i2c_.get();
  } else {
    i2c_ = i2c;
  }

  rcl_interfaces::msg::ParameterDescriptor startup_only;
  startup_only.read_only = true;
  startup_only.description = "Applied at startup; restart the node to change this value.";
  declare_parameter<double>("publish_rate_hz", DEFAULT_PUBLISH_RATE_HZ, startup_only);
  frame_id_ = declare_parameter<std::string>("frame_id", "imu", startup_only);
  if (frame_id_.empty()) {
    RCLCPP_WARN(get_logger(), "frame_id must not be empty; falling back to 'imu'");
    frame_id_ = "imu";
  }
  const auto publisher_qos_name =
    declare_parameter<std::string>("publisher_qos", "reliable", startup_only);
  const auto publisher_qos = imu_driver::detail::resolvePublisherQoS(publisher_qos_name);
  if (publisher_qos_name != "reliable" && publisher_qos_name != "sensor_data") {
    RCLCPP_ERROR(
      get_logger(),
      "publisher_qos must be 'reliable' or 'sensor_data' (got '%s'); falling back to 'reliable'",
      publisher_qos_name.c_str());
  }
  const auto angular_velocity_bias = declare_parameter<std::vector<double>>(
    "angular_velocity_bias", DEFAULT_BIAS, startup_only);
  const auto linear_acceleration_bias = declare_parameter<std::vector<double>>(
    "linear_acceleration_bias", DEFAULT_BIAS, startup_only);
  const auto angular_velocity_covariance = declare_parameter<std::vector<double>>(
    "angular_velocity_covariance", DEFAULT_MEASUREMENT_COVARIANCE, startup_only);
  const auto linear_acceleration_covariance = declare_parameter<std::vector<double>>(
    "linear_acceleration_covariance", DEFAULT_MEASUREMENT_COVARIANCE, startup_only);

  angular_velocity_bias_ = parseBiasParameter("angular_velocity_bias", angular_velocity_bias);
  linear_acceleration_bias_ = parseBiasParameter(
    "linear_acceleration_bias", linear_acceleration_bias);
  angular_velocity_covariance_ = parseCovarianceParameter(
    "angular_velocity_covariance", angular_velocity_covariance);
  linear_acceleration_covariance_ = parseCovarianceParameter(
    "linear_acceleration_covariance", linear_acceleration_covariance);

  double rate_hz = get_parameter("publish_rate_hz").as_double();
  if (!std::isfinite(rate_hz) || rate_hz <= 0.0) {
    RCLCPP_ERROR(
      get_logger(), "Invalid publish_rate_hz %.3f; falling back to %.1f Hz", rate_hz,
      DEFAULT_PUBLISH_RATE_HZ);
    rate_hz = DEFAULT_PUBLISH_RATE_HZ;
  }

  long double timer_period_ms =
    1000.0L / static_cast<long double>(rate_hz);
  if (!std::isfinite(timer_period_ms) ||
    timer_period_ms >= static_cast<long double>(std::numeric_limits<int64_t>::max()))
  {
    RCLCPP_ERROR(
      get_logger(), "publish_rate_hz %.3e is too small for timer; falling back to %.1f Hz",
      rate_hz, DEFAULT_PUBLISH_RATE_HZ);
    rate_hz = DEFAULT_PUBLISH_RATE_HZ;
    timer_period_ms = 1000.0L / static_cast<long double>(rate_hz);
  }

  auto period_ms = static_cast<int64_t>(timer_period_ms);
  if (period_ms < MIN_TIMER_PERIOD_MS) {
    RCLCPP_WARN(
      get_logger(), "publish_rate_hz %.3f is above timer resolution; using 1 ms period", rate_hz);
    period_ms = MIN_TIMER_PERIOD_MS;
  }
  publish_rate_hz_ = rate_hz;
  expected_sample_interval_s_ = static_cast<double>(period_ms) / 1000.0;
  effective_publish_rate_hz_ = 1.0 / expected_sample_interval_s_;
  sample_interval_tolerance_s_ = expected_sample_interval_s_;

  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("output", publisher_qos);
  roll_pitch_pub_ =
    create_publisher<geometry_msgs::msg::Vector3Stamped>("roll_pitch", publisher_qos);
  auto on_timer_ = std::bind(&Mpu6050Driver::onTimer, this);
  timer_ = std::make_shared<rclcpp::GenericTimer<decltype(on_timer_)>>(
    this->get_clock(), std::chrono::milliseconds(period_ms), std::move(on_timer_),
    this->get_node_base_interface()->get_context());
  this->get_node_timers_interface()->add_timer(timer_, nullptr);

  diagnostic_updater_.setHardwareID("MPU6050");
  diagnostic_updater_.add("Hardware Status", this, &Mpu6050Driver::checkHardwareStatus);
  diagnostic_updater_.add("Data Status", this, &Mpu6050Driver::checkDataStatus);

  initializeI2C();
}

Mpu6050Driver::~Mpu6050Driver()
{
  if (timer_) {
    timer_->cancel();
  }
  timer_.reset();
  closeI2C();
}

void Mpu6050Driver::closeI2C()
{
  if (fd_ >= 0) {
    i2c_->close(fd_);
    fd_ = -1;
  }
}

void Mpu6050Driver::initializeI2C()
{
  fd_ = i2c_->setup(DEV_ADDR);
  if (fd_ < 0) {
    RCLCPP_ERROR(get_logger(), "I2C setup failed: no device found at address 0x%02X", DEV_ADDR);
    fd_ = -1;
    return;
  }
  // Wake the MPU6050 from sleep mode (SLEEP bit in PWR_MGMT_1 is set on power-on).
  const int wake_up_result = i2c_->writeReg8(fd_, PWR_MGMT_1, 0x00);
  if (wake_up_result != 0) {
    RCLCPP_ERROR(
      get_logger(), "I2C wake-up write failed with return code %d", wake_up_result);
    closeI2C();
  }
}

void Mpu6050Driver::onTimer()
{
  latest_sample_read_ok_ = false;
  latest_sample_valid_ = false;
  if (fd_ == -1) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "I2C not initialized, skipping update");
    return;
  }
  latest_sample_read_ok_ = updateCurrentGyroData() && updateCurrentAccelData();
  if (!latest_sample_read_ok_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(), 5000, "I2C register read failed, skipping update");
    return;
  }
  latest_sample_valid_ = isLatestSampleValid();
  if (!latest_sample_valid_) {
    ++rejected_invalid_sample_count_;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Invalid IMU sample rejected, skipping publication");
    return;
  }
  const auto sample_time = now();
  calcRollPitch(sample_time);
  imuDataPublish(sample_time);
}

bool Mpu6050Driver::readAndConvertAxes(
  unsigned int first_reg,
  float sensitivity_lsb,
  float scale,
  const std::array<double, 3> & bias,
  std::array<double, 3> & values)
{
  std::array<double, 3> converted_values{};
  for (std::size_t axis = 0; axis < converted_values.size(); ++axis) {
    float raw_value = 0.0f;
    const unsigned int axis_reg =
      first_reg + static_cast<unsigned int>(axis * 2);
    if (!read2data(fd_, axis_reg, &raw_value)) {
      return false;
    }
    converted_values[axis] = raw_value / sensitivity_lsb * scale - bias[axis];
  }
  values = converted_values;
  return true;
}

bool Mpu6050Driver::updateCurrentGyroData()
{
  return readAndConvertAxes(
    GYRO_X_OUT, GYRO_SENSITIVITY_LSB, DEG_TO_RAD, angular_velocity_bias_, gyro_);
}

bool Mpu6050Driver::updateCurrentAccelData()
{
  return readAndConvertAxes(
    ACCEL_X_OUT, ACCEL_SENSITIVITY_LSB, STANDARD_GRAVITY,
    linear_acceleration_bias_, accel_);
}

bool Mpu6050Driver::readReg8Checked(int fd, unsigned int reg, int * value)
{
  const int raw_value = i2c_->readReg8(fd, static_cast<int>(reg));
  if (raw_value < 0 || raw_value > 0xFF) {
    return false;
  }
  *value = raw_value;
  return true;
}

bool Mpu6050Driver::read2data(int fd, unsigned int reg, float * value)
{
  int h_value = 0;
  int l_value = 0;
  if (!readReg8Checked(fd, reg, &h_value) || !readReg8Checked(fd, reg + 1, &l_value)) {
    return false;
  }

  constexpr int kSigned16BitThreshold = 1 << 15;
  constexpr int kUnsigned16BitRange = 1 << 16;
  const int raw_value = (h_value << 8) | l_value;
  // Convert from unsigned 16-bit to signed using two's complement.
  // Keep the arithmetic in a wider signed type so the conversion is
  // well-defined on every supported platform.
  const int signed_value =
    raw_value >= kSigned16BitThreshold ? raw_value - kUnsigned16BitRange : raw_value;
  *value = static_cast<float>(signed_value);
  return true;
}

void Mpu6050Driver::imuDataPublish(const rclcpp::Time & sample_time)
{
  sensor_msgs::msg::Imu msg;
  if (sample_count_ > 0) {
    latest_sample_interval_s_ = (sample_time - last_sample_time_).seconds();
    latest_sample_interval_error_s_ =
      std::fabs(latest_sample_interval_s_ - expected_sample_interval_s_);
    if (latest_sample_interval_error_s_ > max_sample_interval_error_s_) {
      max_sample_interval_error_s_ = latest_sample_interval_error_s_;
    }
    sample_interval_available_ = true;
  }

  last_sample_time_ = sample_time;
  ++sample_count_;

  msg.header.stamp = last_sample_time_;
  msg.header.frame_id = frame_id_;
  msg.orientation_covariance = ORIENTATION_NOT_ESTIMATED_COVARIANCE;
  msg.angular_velocity.x = gyro_[0];
  msg.angular_velocity.y = gyro_[1];
  msg.angular_velocity.z = gyro_[2];
  msg.angular_velocity_covariance = angular_velocity_covariance_;
  msg.linear_acceleration.x = accel_[0];
  msg.linear_acceleration.y = accel_[1];
  msg.linear_acceleration.z = accel_[2];
  msg.linear_acceleration_covariance = linear_acceleration_covariance_;
  imu_pub_->publish(msg);
}

void Mpu6050Driver::calcRollPitch(const rclcpp::Time & sample_time)
{
  const float roll = std::atan2(accel_[1], accel_[2]) * RAD_TO_DEG;
  const float pitch = std::atan2(-accel_[0], std::hypot(accel_[1], accel_[2])) * RAD_TO_DEG;

  geometry_msgs::msg::Vector3Stamped msg;
  msg.header.stamp = sample_time;
  msg.header.frame_id = frame_id_;
  msg.vector.x = roll;
  msg.vector.y = pitch;
  msg.vector.z = 0.0f;
  roll_pitch_pub_->publish(msg);
}

void Mpu6050Driver::checkHardwareStatus(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;

  stat.add("Parameter lifecycle", "startup-only; restart required");
  stat.add("I2C connection", fd_ == -1 ? "not initialized" : "ok");
  stat.add("Gyro sensitivity", "131 LSB/(deg/s) [+-250 deg/s]");
  stat.add("Accel sensitivity", "16384 LSB/g [+-2g]");
  stat.add("IMU output angular velocity unit", "rad/s");
  stat.add("IMU output linear acceleration unit", "m/s^2");

  if (fd_ == -1) {
    stat.summary(DiagnosticStatus::ERROR, "I2C not initialized");
    return;
  }

  float temp_raw = 0.0f;
  int pwr_mgmt_2 = 0;
  if (!read2data(fd_, TEMP_OUT, &temp_raw) || !readReg8Checked(fd_, PWR_MGMT_2, &pwr_mgmt_2)) {
    stat.add("I2C register reads", "failed");
    stat.summary(DiagnosticStatus::ERROR, "I2C read failed");
    return;
  }

  const float temp_c = temp_raw / 340.0f + 36.53f;
  const bool all_axes_active = (pwr_mgmt_2 & 0x3F) == 0x00;

  stat.add("Chip temperature C", temp_c);
  stat.add("PWR_MGMT_2", pwr_mgmt_2);
  stat.add("Axis power state", all_axes_active ? "all active" : "some axes in standby");

  if (temp_c > TEMP_ERROR_C) {
    stat.summary(DiagnosticStatus::ERROR, "Chip overheating");
  } else if (temp_c > TEMP_WARN_C || !all_axes_active) {
    stat.summary(DiagnosticStatus::WARN, "Sensor degraded");
  } else {
    stat.summary(DiagnosticStatus::OK, "Hardware OK");
  }
}

void Mpu6050Driver::checkDataStatus(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  using diagnostic_msgs::msg::DiagnosticStatus;

  stat.add("Configured publish_rate_hz", publish_rate_hz_);
  stat.add("Effective publish_rate_hz", effective_publish_rate_hz_);
  stat.add("Published samples", sample_count_);
  stat.add("Rejected invalid samples", rejected_invalid_sample_count_);

  if (fd_ == -1) {
    stat.summary(DiagnosticStatus::ERROR, "I2C not initialized");
    return;
  }
  stat.add("Latest I2C read ok", latest_sample_read_ok_);
  if (!latest_sample_read_ok_) {
    stat.add("Latest sample valid", latest_sample_valid_);
    stat.summary(DiagnosticStatus::ERROR, "I2C read failed");
    return;
  }
  double sample_age_s = 0.0;
  if (sample_count_ > 0) {
    sample_age_s = (now() - last_sample_time_).seconds();
    stat.add("Latest sample age sec", sample_age_s);
  }
  stat.add("Latest sample valid", latest_sample_valid_);
  stat.add("Expected sample interval sec", expected_sample_interval_s_);
  stat.add("Sample interval tolerance sec", sample_interval_tolerance_s_);
  if (sample_interval_available_) {
    stat.add("Latest sample interval sec", latest_sample_interval_s_);
    stat.add("Latest sample interval error sec", latest_sample_interval_error_s_);
    stat.add("Max sample interval error sec", max_sample_interval_error_s_);
  }
  const bool interval_jitter_above_tolerance =
    sample_interval_available_ &&
    latest_sample_interval_error_s_ > sample_interval_tolerance_s_;

  if (!latest_sample_valid_ && rejected_invalid_sample_count_ > 0) {
    stat.summary(DiagnosticStatus::WARN, "Invalid IMU sample rejected");
  } else if (sample_count_ == 0) {
    stat.summary(DiagnosticStatus::WARN, "No IMU samples published yet");
  } else if (sample_age_s > expected_sample_interval_s_ * STALE_SAMPLE_PERIOD_MULTIPLIER) {
    stat.summary(DiagnosticStatus::WARN, "No recent IMU sample");
  } else if (interval_jitter_above_tolerance) {
    stat.summary(DiagnosticStatus::WARN, "IMU sample interval jitter above tolerance");
  } else {
    stat.summary(DiagnosticStatus::OK, "Data OK");
  }
}

bool Mpu6050Driver::isLatestSampleValid() const
{
  return imu_driver::detail::isImuSampleValid(accel_, gyro_, MAX_ACCEL_MPS2, MAX_GYRO_RADPS);
}

std::array<double, 3> Mpu6050Driver::parseBiasParameter(
  const std::string & parameter_name,
  const std::vector<double> & values) const
{
  std::array<double, 3> bias{};
  if (values.size() != bias.size()) {
    RCLCPP_ERROR(
      get_logger(), "Invalid %s size %zu; expected 3 values. Falling back to zero bias.",
      parameter_name.c_str(), values.size());
    return {};
  }

  for (std::size_t i = 0; i < values.size(); ++i) {
    if (!std::isfinite(values[i])) {
      RCLCPP_ERROR(
        get_logger(),
        "Invalid %s value at index %zu; bias values must be finite. "
        "Falling back to zero bias.",
        parameter_name.c_str(), i);
      return {};
    }
    bias[i] = values[i];
  }

  return bias;
}

std::array<double, 9> Mpu6050Driver::parseCovarianceParameter(
  const std::string & parameter_name,
  const std::vector<double> & values) const
{
  std::array<double, 9> covariance{};
  if (values.size() != covariance.size()) {
    RCLCPP_ERROR(
      get_logger(), "Invalid %s size %zu; expected 9 values. Falling back to unknown covariance.",
      parameter_name.c_str(), values.size());
    return {};
  }

  for (std::size_t i = 0; i < values.size(); ++i) {
    if (!std::isfinite(values[i])) {
      RCLCPP_ERROR(
        get_logger(),
        "Invalid %s value at index %zu; covariance values must be finite. "
        "Falling back to unknown covariance.",
        parameter_name.c_str(), i);
      return {};
    }
    covariance[i] = values[i];
  }

  for (const auto diagonal_index : {0u, 4u, 8u}) {
    if (covariance[diagonal_index] < 0.0) {
      RCLCPP_ERROR(
        get_logger(),
        "Invalid %s diagonal value at index %u; diagonal values must be non-negative. "
        "Falling back to unknown covariance.",
        parameter_name.c_str(), diagonal_index);
      return {};
    }
  }

  if (!isValidCovarianceMatrix(covariance)) {
    RCLCPP_ERROR(
      get_logger(),
      "Invalid %s covariance matrix; it must be symmetric and positive semidefinite. "
      "Falling back to unknown covariance.",
      parameter_name.c_str());
    return {};
  }

  return covariance;
}

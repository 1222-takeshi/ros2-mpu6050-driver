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

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "imu_driver/detail/publisher_qos.hpp"
#include "imu_driver/detail/sample_validation.hpp"
#include "imu_driver/i2c_interface.hpp"
#include "imu_driver/mpu6050_driver.hpp"

static constexpr float DEG_TO_RAD = M_PI / 180.0f;
static constexpr float STANDARD_GRAVITY = 9.80665f;

// ---------------------------------------------------------------------------
// Mock I2C implementation for testing without real hardware
// ---------------------------------------------------------------------------

class MockI2C : public II2CInterface
{
public:
  int setup_return_value = 5;      ///< Simulated valid file descriptor
  std::map<int, int> reg_values;   ///< Values returned by readReg8
  std::map<int, int> written_regs;  ///< Records of writeReg8 calls
  int write_return_value = 0;   ///< Simulated writeReg8 return code
  int sample_read_attempts = 0;
  int close_calls = 0;           ///< Number of close calls
  int closed_fd = -1;            ///< Last closed file descriptor

  int setup(int /*dev_addr*/) override {return setup_return_value;}

  int readReg8(int /*fd*/, int reg) override
  {
    if (reg == 0x43) {
      ++sample_read_attempts;
    }
    auto it = reg_values.find(reg);
    return (it != reg_values.end()) ? it->second : 0;
  }

  int writeReg8(int /*fd*/, int reg, int data) override
  {
    written_regs[reg] = data;
    return write_return_value;
  }

  void setReg16(int reg, std::uint16_t raw_value)
  {
    reg_values[reg] = static_cast<int>(raw_value >> 8);
    reg_values[reg + 1] = static_cast<int>(raw_value & 0xFF);
  }

  void close(int fd) override
  {
    ++close_calls;
    closed_fd = fd;
  }
};

// ---------------------------------------------------------------------------
// Helper: spin the node until a condition is met or timeout elapses.
// The driver timer fires at publish_rate_hz (default 100 Hz = 10 ms); we wait up to 1 s.
// ---------------------------------------------------------------------------

template<typename Predicate>
static void spinUntil(
  const std::shared_ptr<Mpu6050Driver> & node,
  Predicate predicate,
  std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!predicate() && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

static sensor_msgs::msg::Imu::SharedPtr spinAndCapture(
  std::shared_ptr<Mpu6050Driver> node,
  std::chrono::milliseconds timeout = std::chrono::milliseconds(1000),
  const rclcpp::QoS & qos = rclcpp::QoS{10})
{
  sensor_msgs::msg::Imu::SharedPtr received;
  auto sub = node->create_subscription<sensor_msgs::msg::Imu>(
    "output", qos,
    [&received](sensor_msgs::msg::Imu::SharedPtr msg) {
      received = msg;
    });

  spinUntil(node, [&received]() {return received != nullptr;}, timeout);
  return received;
}

static bool spinAndCaptureDiagnosticStatus(
  std::shared_ptr<Mpu6050Driver> node,
  const std::string & status_name,
  diagnostic_msgs::msg::DiagnosticStatus * received,
  std::chrono::milliseconds timeout = std::chrono::milliseconds(2500))
{
  bool found = false;
  auto sub = node->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS{10},
    [&found, &received, &status_name](diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
      for (const auto & status : msg->status) {
        if (status.name.find(status_name) != std::string::npos) {
          *received = status;
          found = true;
          return;
        }
      }
    });

  spinUntil(node, [&found]() {return found;}, timeout);
  return found;
}

static geometry_msgs::msg::Vector3Stamped::SharedPtr spinAndCaptureRollPitch(
  std::shared_ptr<Mpu6050Driver> node,
  std::chrono::milliseconds timeout = std::chrono::milliseconds(1000))
{
  geometry_msgs::msg::Vector3Stamped::SharedPtr received;
  auto sub = node->create_subscription<geometry_msgs::msg::Vector3Stamped>(
    "roll_pitch", rclcpp::QoS{10},
    [&received](geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
      received = msg;
    });

  spinUntil(node, [&received]() {return received != nullptr;}, timeout);
  return received;
}

struct CapturedImuAndRollPitch
{
  sensor_msgs::msg::Imu::SharedPtr imu;
  geometry_msgs::msg::Vector3Stamped::SharedPtr roll_pitch;
};

static CapturedImuAndRollPitch spinAndCaptureImuAndRollPitch(
  std::shared_ptr<Mpu6050Driver> node,
  std::chrono::milliseconds timeout = std::chrono::milliseconds(1000))
{
  CapturedImuAndRollPitch received;
  auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
    "output", rclcpp::QoS{10},
    [&received](sensor_msgs::msg::Imu::SharedPtr msg) {
      received.imu = msg;
    });
  auto roll_pitch_sub = node->create_subscription<geometry_msgs::msg::Vector3Stamped>(
    "roll_pitch", rclcpp::QoS{10},
    [&received](geometry_msgs::msg::Vector3Stamped::SharedPtr msg) {
      received.roll_pitch = msg;
    });

  spinUntil(
    node,
    [&received]() {return received.imu != nullptr && received.roll_pitch != nullptr;},
    timeout);
  return received;
}

// ---------------------------------------------------------------------------
// Test suite
// rclcpp::init / shutdown are handled once in main() below.
// ---------------------------------------------------------------------------

/// Returns a unique node name derived from the current test case name.
static std::string testNodeName()
{
  auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
  return std::string("test_") + info->test_suite_name() + "_" + info->name();
}

static rclcpp::NodeOptions optionsWithPublishRate(double rate_hz)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("publish_rate_hz", rate_hz)});
  return opts;
}

static rclcpp::NodeOptions optionsWithFrameId(const std::string & frame_id)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({rclcpp::Parameter("frame_id", frame_id)});
  return opts;
}

static rclcpp::NodeOptions optionsWithCovariances(
  const std::vector<double> & angular_velocity_covariance,
  const std::vector<double> & linear_acceleration_covariance)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(
  {
    rclcpp::Parameter("angular_velocity_covariance", angular_velocity_covariance),
    rclcpp::Parameter("linear_acceleration_covariance", linear_acceleration_covariance),
  });
  return opts;
}

static rclcpp::NodeOptions optionsWithBiases(
  const std::vector<double> & angular_velocity_bias,
  const std::vector<double> & linear_acceleration_bias)
{
  rclcpp::NodeOptions opts;
  opts.parameter_overrides(
  {
    rclcpp::Parameter("angular_velocity_bias", angular_velocity_bias),
    rclcpp::Parameter("linear_acceleration_bias", linear_acceleration_bias),
  });
  return opts;
}

template<typename Covariance>
static void expectCovarianceEquals(
  const Covariance & actual,
  const std::array<double, 9> & expected)
{
  for (std::size_t i = 0; i < expected.size(); ++i) {
    EXPECT_DOUBLE_EQ(actual[i], expected[i]) << "Covariance index " << i << " differs";
  }
}

static const diagnostic_msgs::msg::KeyValue * findDiagnosticValue(
  const diagnostic_msgs::msg::DiagnosticStatus & status,
  const std::string & key)
{
  for (const auto & value : status.values) {
    if (value.key == key) {
      return &value;
    }
  }
  return nullptr;
}

static double diagnosticValueAsDouble(
  const diagnostic_msgs::msg::DiagnosticStatus & status,
  const std::string & key)
{
  const auto * value = findDiagnosticValue(status, key);
  EXPECT_NE(value, nullptr) << "Expected diagnostic key: " << key;
  if (value == nullptr) {
    return 0.0;
  }
  return std::stod(value->value);
}

static std::shared_ptr<Mpu6050Driver> makeQosNode(MockI2C * mock, const std::string & qos)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("publisher_qos", qos)});
  return std::make_shared<Mpu6050Driver>(testNodeName(), options, mock);
}

static void expectPublisherQos(
  const std::shared_ptr<Mpu6050Driver> & node, rclcpp::ReliabilityPolicy reliability)
{
  for (const char * topic : {"output", "roll_pitch"}) {
    const auto name = node->get_node_topics_interface()->resolve_topic_name(topic);
    const auto infos = node->get_publishers_info_by_topic(name);
    ASSERT_EQ(infos.size(), 1u) << topic;
    EXPECT_EQ(infos[0].qos_profile().reliability(), reliability) << topic;
    EXPECT_EQ(infos[0].qos_profile().durability(), rclcpp::DurabilityPolicy::Volatile) << topic;
  }
}

TEST(Mpu6050DriverTest, PublisherQosPresetsHaveExpectedHistoryAndDepth)
{
  // History and depth are not carried by DDS discovery, so check the preset directly.
  const auto reliable = imu_driver::detail::resolvePublisherQoS("reliable").get_rmw_qos_profile();
  EXPECT_EQ(reliable.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  EXPECT_EQ(reliable.depth, 10u);
  EXPECT_EQ(reliable.reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(reliable.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
  const auto sensor = imu_driver::detail::resolvePublisherQoS("sensor_data").get_rmw_qos_profile();
  EXPECT_EQ(sensor.history, RMW_QOS_POLICY_HISTORY_KEEP_LAST);
  EXPECT_EQ(sensor.depth, 5u);
  EXPECT_EQ(sensor.reliability, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  EXPECT_EQ(sensor.durability, RMW_QOS_POLICY_DURABILITY_VOLATILE);
}

TEST(Mpu6050DriverTest, PublisherQosDefaultsToReliableAndAcceptsBothSubscribers)
{
  MockI2C mock;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), rclcpp::NodeOptions{}, &mock);
  EXPECT_EQ(node->get_parameter("publisher_qos").as_string(), "reliable");
  EXPECT_TRUE(node->describe_parameter("publisher_qos").read_only);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("publisher_qos", "sensor_data")).successful);
  expectPublisherQos(node, rclcpp::ReliabilityPolicy::Reliable);
  EXPECT_NE(spinAndCapture(node), nullptr);
  EXPECT_NE(
    spinAndCapture(node, std::chrono::milliseconds(1000), rclcpp::SensorDataQoS()), nullptr);
}

TEST(Mpu6050DriverTest, PublisherQosSensorDataMatchesOnlyBestEffortSubscribers)
{
  MockI2C mock;
  auto node = makeQosNode(&mock, "sensor_data");
  expectPublisherQos(node, rclcpp::ReliabilityPolicy::BestEffort);
  EXPECT_NE(
    spinAndCapture(node, std::chrono::milliseconds(1000), rclcpp::SensorDataQoS()), nullptr);
  EXPECT_EQ(spinAndCapture(node, std::chrono::milliseconds(200)), nullptr);
}

TEST(Mpu6050DriverTest, InvalidPublisherQosFallsBackToReliable)
{
  for (const char * invalid : {"", "best_effort_typo", "SENSOR_DATA"}) {
    MockI2C mock;
    auto node = makeQosNode(&mock, invalid);
    expectPublisherQos(node, rclcpp::ReliabilityPolicy::Reliable);
    EXPECT_NE(spinAndCapture(node), nullptr);
  }
}

TEST(Mpu6050DriverTest, StartupConfigurationRejectsRuntimeChangesWithoutChangingOutput)
{
  MockI2C mock;
  const std::vector<rclcpp::Parameter> configured{
    rclcpp::Parameter("publish_rate_hz", 50.0),
    rclcpp::Parameter("frame_id", "mounted_imu"),
    rclcpp::Parameter("angular_velocity_bias", std::vector<double>{0.1, 0.0, 0.0}),
    rclcpp::Parameter("linear_acceleration_bias", std::vector<double>{0.2, 0.0, 0.0}),
    rclcpp::Parameter("angular_velocity_covariance", std::vector<double>(9, 0.01)),
    rclcpp::Parameter("linear_acceleration_covariance", std::vector<double>(9, 0.02)),
  };
  rclcpp::NodeOptions options;
  options.parameter_overrides(configured);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), options, &mock);
  const std::vector<rclcpp::Parameter> changes{
    rclcpp::Parameter("publish_rate_hz", 200.0), rclcpp::Parameter("frame_id", "other"),
    rclcpp::Parameter("angular_velocity_bias", std::vector<double>{1.0, 2.0, 3.0}),
    rclcpp::Parameter("linear_acceleration_bias", std::vector<double>{1.0, 2.0, 3.0}),
    rclcpp::Parameter("angular_velocity_covariance", std::vector<double>(9, 1.0)),
    rclcpp::Parameter("linear_acceleration_covariance", std::vector<double>(9, 1.0)),
  };
  for (const auto & change : changes) {
    EXPECT_TRUE(node->describe_parameter(change.get_name()).read_only);
    EXPECT_FALSE(node->set_parameter(change).successful);
  }
  EXPECT_FALSE(node->set_parameters_atomically(changes).successful);
  const auto invalid = rclcpp::Parameter("angular_velocity_bias", std::vector<double>{NAN});
  EXPECT_FALSE(node->set_parameter(invalid).successful);
  for (const auto & parameter : configured) {
    EXPECT_EQ(
      node->get_parameter(parameter.get_name()).value_to_string(), parameter.value_to_string());
  }
  const auto messages = spinAndCaptureImuAndRollPitch(node);
  ASSERT_NE(messages.imu, nullptr);
  ASSERT_NE(messages.roll_pitch, nullptr);
  EXPECT_EQ(messages.imu->header.frame_id, "mounted_imu");
  EXPECT_EQ(messages.roll_pitch->header.frame_id, "mounted_imu");
  EXPECT_NEAR(messages.imu->angular_velocity.x, -0.1, 1e-6);
  EXPECT_NEAR(messages.imu->linear_acceleration.x, -0.2, 1e-6);
  EXPECT_DOUBLE_EQ(messages.imu->angular_velocity_covariance[0], 0.01);
  EXPECT_DOUBLE_EQ(messages.imu->linear_acceleration_covariance[0], 0.02);
  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status));
  const auto * lifecycle = findDiagnosticValue(status, "Parameter lifecycle");
  ASSERT_NE(lifecycle, nullptr);
  EXPECT_EQ(lifecycle->value, "startup-only; restart required");
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status));
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Effective publish_rate_hz"), 50.0);
}

TEST(Mpu6050DriverTest, FallsBackToDefaultFrameIdWhenEmpty)
{
  MockI2C mock;
  auto node = std::make_shared<Mpu6050Driver>(
    testNodeName(), optionsWithFrameId(""), &mock);

  const auto messages = spinAndCaptureImuAndRollPitch(node);
  ASSERT_NE(messages.imu, nullptr);
  ASSERT_NE(messages.roll_pitch, nullptr);
  EXPECT_EQ(messages.imu->header.frame_id, "imu");
  EXPECT_EQ(messages.roll_pitch->header.frame_id, "imu");
}

TEST(Mpu6050DriverTest, WakesDeviceFromSleepOnInit)
{
  // PWR_MGMT_1 (0x6B) must be written with 0x00 to wake MPU6050 from sleep.
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  ASSERT_EQ(mock.written_regs.count(0x6B), 1u)
    << "PWR_MGMT_1 (0x6B) must be written during initialization";
  EXPECT_EQ(mock.written_regs.at(0x6B), 0)
    << "PWR_MGMT_1 must be cleared to 0 to exit sleep mode";
}

TEST(Mpu6050DriverTest, HandlesI2CSetupFailureGracefully)
{
  // When the I2C device is not found, the node must not crash.
  MockI2C mock;
  mock.setup_return_value = -1;
  rclcpp::NodeOptions opts;

  ASSERT_NO_THROW(
  {
    auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);
    // Timer fires with fd==-1; must return early without UB.
    rclcpp::spin_some(node);
  });
}

TEST(Mpu6050DriverTest, TreatsAnyNegativeI2CSetupResultAsFailure)
{
  MockI2C mock;
  mock.setup_return_value = -2;
  rclcpp::NodeOptions opts;

  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);
  ASSERT_NE(node, nullptr);

  EXPECT_EQ(mock.written_regs.count(0x6B), 0u)
    << "PWR_MGMT_1 must not be written for any negative setup result";
  EXPECT_EQ(spinAndCapture(node, std::chrono::milliseconds(100)), nullptr)
    << "A negative setup result must prevent IMU publishing";
}

TEST(Mpu6050DriverTest, DoesNotWritePwrMgmtWhenSetupFails)
{
  MockI2C mock;
  mock.setup_return_value = -1;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  EXPECT_EQ(mock.written_regs.count(0x6B), 0u)
    << "PWR_MGMT_1 must not be written when I2C setup failed";
}

TEST(Mpu6050DriverTest, HandlesWakeUpWriteFailureAsInitializationFailure)
{
  MockI2C mock;
  mock.write_return_value = -1;
  {
    rclcpp::NodeOptions opts;
    auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

    EXPECT_EQ(mock.written_regs.at(0x6B), 0);
    EXPECT_EQ(mock.close_calls, 1);
    EXPECT_EQ(mock.closed_fd, 5);
    EXPECT_EQ(spinAndCapture(node, std::chrono::milliseconds(100)), nullptr)
      << "A failed wake-up write must prevent IMU publishing";

    diagnostic_msgs::msg::DiagnosticStatus status;
    ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status))
      << "Expected a hardware diagnostic status";
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
    EXPECT_EQ(status.message, "I2C not initialized");
  }
  EXPECT_EQ(mock.close_calls, 1)
    << "Wake-up failure must not cause a second close during destruction";
}

TEST(Mpu6050DriverTest, ClosesI2CHandleOnDestruction)
{
  MockI2C mock;
  {
    rclcpp::NodeOptions opts;
    auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);
    ASSERT_NE(node, nullptr);
    EXPECT_EQ(mock.close_calls, 0);
  }
  EXPECT_EQ(mock.close_calls, 1);
  EXPECT_EQ(mock.closed_fd, 5);
}

TEST(Mpu6050DriverTest, ClosesValidZeroFileDescriptor)
{
  MockI2C mock;
  mock.setup_return_value = 0;
  {
    rclcpp::NodeOptions opts;
    auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);
    ASSERT_NE(node, nullptr);
  }
  EXPECT_EQ(mock.close_calls, 1);
  EXPECT_EQ(mock.closed_fd, 0);
}

TEST(Mpu6050DriverTest, ClosesHandleAfterExecutorStopsAndRemovesNode)
{
  MockI2C mock;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), rclcpp::NodeOptions{}, &mock);
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (mock.sample_read_attempts == 0 && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_GT(mock.sample_read_attempts, 0);
    executor.cancel();
    executor.remove_node(node);
  }
  EXPECT_EQ(mock.close_calls, 0);
  node.reset();
  EXPECT_EQ(mock.close_calls, 1);
  EXPECT_EQ(mock.closed_fd, 5);
}

TEST(Mpu6050DriverTest, DoesNotCloseAfterI2CSetupFailure)
{
  MockI2C mock;
  mock.setup_return_value = -1;
  {
    rclcpp::NodeOptions opts;
    auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);
    ASSERT_NE(node, nullptr);
  }
  EXPECT_EQ(mock.close_calls, 0);
}

TEST(Mpu6050DriverTest, PublishesHardwareDiagnosticOk)
{
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status))
    << "Expected a hardware diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(status.hardware_id, "MPU6050");
}

TEST(Mpu6050DriverTest, PublishesHardwareDiagnosticErrorWhenI2CSetupFails)
{
  MockI2C mock;
  mock.setup_return_value = -1;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status))
    << "Expected a hardware diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "I2C not initialized");
}

TEST(Mpu6050DriverTest, PublishesHardwareDiagnosticWarnWhenAxisInStandby)
{
  MockI2C mock;
  mock.reg_values[0x6C] = 0x01;  // PWR_MGMT_2: accel Z standby bit set
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status))
    << "Expected a hardware diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "Sensor degraded");
}

TEST(Mpu6050DriverTest, PublishesHardwareDiagnosticWarnWhenTemperatureHigh)
{
  MockI2C mock;
  // TEMP_OUT raw = 0x2D28 = 11560 => 11560 / 340 + 36.53 = 70.53 C.
  mock.reg_values[0x41] = 0x2D;
  mock.reg_values[0x42] = 0x28;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status))
    << "Expected a hardware diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(status.message, "Sensor degraded");
}

TEST(Mpu6050DriverTest, PublishesHardwareDiagnosticErrorWhenTemperatureCritical)
{
  MockI2C mock;
  // TEMP_OUT raw = 0x4114 = 16660 => 16660 / 340 + 36.53 = 85.53 C.
  mock.reg_values[0x41] = 0x41;
  mock.reg_values[0x42] = 0x14;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status))
    << "Expected a hardware diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "Chip overheating");
}

TEST(Mpu6050DriverTest, PublishesHardwareDiagnosticErrorWhenRegisterReadFails)
{
  MockI2C mock;
  mock.reg_values[0x41] = -1;  // TEMP_OUT high byte read failure
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status))
    << "Expected a hardware diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "I2C read failed");
}

TEST(Mpu6050DriverTest, PublishesHardwareDiagnosticErrorWhenRegisterReadOutOfRange)
{
  MockI2C mock;
  mock.reg_values[0x41] = 0x100;  // TEMP_OUT high byte must be an unsigned byte.
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Hardware Status", &status))
    << "Expected a hardware diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "I2C read failed");
}

TEST(Mpu6050DriverTest, PublishesDataDiagnosticOkAfterSample)
{
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto imu_msg = spinAndCapture(node);
  ASSERT_NE(imu_msg, nullptr);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status))
    << "Expected a data diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "Data OK");
}

TEST(Mpu6050DriverTest, PublishesDataDiagnosticTimingFieldsAfterSamples)
{
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  ASSERT_NE(spinAndCapture(node), nullptr);
  ASSERT_NE(spinAndCapture(node), nullptr);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status))
    << "Expected a data diagnostic status";

  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Expected sample interval sec"), 0.01);
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Effective publish_rate_hz"), 100.0);
  EXPECT_GT(diagnosticValueAsDouble(status, "Latest sample interval sec"), 0.0);
  EXPECT_GE(diagnosticValueAsDouble(status, "Latest sample interval error sec"), 0.0);
  EXPECT_GE(diagnosticValueAsDouble(status, "Max sample interval error sec"), 0.0);
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Sample interval tolerance sec"), 0.01);
}

TEST(Mpu6050DriverTest, FallsBackToDefaultPublishRateWhenNonFinite)
{
  for (const double invalid_rate : {
    std::numeric_limits<double>::quiet_NaN(),
    std::numeric_limits<double>::infinity(),
    -std::numeric_limits<double>::infinity(),
  })
  {
    SCOPED_TRACE(invalid_rate);
    MockI2C mock;
    auto opts = optionsWithPublishRate(invalid_rate);
    auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

    ASSERT_NE(spinAndCapture(node), nullptr);

    diagnostic_msgs::msg::DiagnosticStatus status;
    ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status));
    EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Configured publish_rate_hz"), 100.0);
    EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Effective publish_rate_hz"), 100.0);
  }
}
TEST(Mpu6050DriverTest, FallsBackWhenPublishRateIsTooSmallForTimer)
{
  MockI2C mock;
  auto opts = optionsWithPublishRate(std::numeric_limits<double>::denorm_min());
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  ASSERT_NE(spinAndCapture(node), nullptr);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status));

  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Configured publish_rate_hz"), 100.0);
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Expected sample interval sec"), 0.01);
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Effective publish_rate_hz"), 100.0);
}

TEST(Mpu6050DriverTest, DataDiagnosticUsesClampedTimerPeriodForExpectedInterval)
{
  MockI2C mock;
  auto opts = optionsWithPublishRate(5000.0);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  ASSERT_NE(spinAndCapture(node), nullptr);
  ASSERT_NE(spinAndCapture(node), nullptr);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status))
    << "Expected a data diagnostic status";

  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Expected sample interval sec"), 0.001);
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Configured publish_rate_hz"), 5000.0);
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Effective publish_rate_hz"), 1000.0);
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Sample interval tolerance sec"), 0.001);
}

TEST(Mpu6050DriverTest, MarksLatestSampleInvalidWhenSampleReadFailsAfterSuccessfulSample)
{
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  ASSERT_NE(spinAndCapture(node), nullptr);
  mock.reg_values[0x43] = -1;  // GYRO_X high byte read failure

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status))
    << "Expected a data diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "I2C read failed");

  const auto * latest_sample_valid = findDiagnosticValue(status, "Latest sample valid");
  ASSERT_NE(latest_sample_valid, nullptr);
  EXPECT_FALSE(
    latest_sample_valid->value == "true" ||
    latest_sample_valid->value == "True" ||
    latest_sample_valid->value == "1");
}

TEST(Mpu6050DriverTest, PublishesDataDiagnosticErrorWhenSampleReadFails)
{
  MockI2C mock;
  mock.reg_values[0x43] = -1;  // GYRO_X high byte read failure
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status))
    << "Expected a data diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "I2C read failed");
  EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Rejected invalid samples"), 0.0);
}

TEST(Mpu6050DriverTest, PublishesDataDiagnosticErrorWhenRegisterReadOutOfRange)
{
  MockI2C mock;
  mock.reg_values[0x43] = 0x100;  // GYRO_X high byte must be an unsigned byte.
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status))
    << "Expected a data diagnostic status";
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(status.message, "I2C read failed");
}

TEST(ImuSampleValidationTest, AcceptsInclusiveLimitsAndRejectsValuesBeyondThem)
{
  std::array<double, 3> accel{24.0, -24.0, 0.0};
  std::array<double, 3> gyro{4.0, -4.0, 0.0};
  EXPECT_TRUE(imu_driver::detail::isImuSampleValid(accel, gyro, 24.0, 4.0));
  accel[0] = std::nextafter(24.0, 25.0);
  EXPECT_FALSE(imu_driver::detail::isImuSampleValid(accel, gyro, 24.0, 4.0));
  accel[0] = 24.0;
  gyro[1] = std::nextafter(-4.0, -5.0);
  EXPECT_FALSE(imu_driver::detail::isImuSampleValid(accel, gyro, 24.0, 4.0));
}

TEST(ImuSampleValidationTest, RejectsNonFiniteValuesOnEveryAxis)
{
  for (const double invalid : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity()})
  {
    for (std::size_t axis = 0; axis < 3; ++axis) {
      std::array<double, 3> values{};
      const std::array<double, 3> zero{};
      values[axis] = invalid;
      EXPECT_FALSE(imu_driver::detail::isImuSampleValid(values, zero, 24.0, 4.0));
      EXPECT_FALSE(imu_driver::detail::isImuSampleValid(zero, values, 24.0, 4.0));
    }
  }
}

TEST(Mpu6050DriverTest, RejectsInvalidSamplesBeforeFirstPublication)
{
  for (const bool gyro_invalid : {true, false}) {
    MockI2C mock;
    const std::vector<double> zero_bias{0.0, 0.0, 0.0};
    auto opts = optionsWithBiases(
      gyro_invalid ? std::vector<double>{10.0, 0.0, 0.0} : zero_bias,
      gyro_invalid ? zero_bias : std::vector<double>{30.0, 0.0, 0.0});
    auto node = std::make_shared<Mpu6050Driver>(
      testNodeName() + (gyro_invalid ? "_gyro" : "_accel"), opts, &mock);

    const auto messages = spinAndCaptureImuAndRollPitch(node, std::chrono::milliseconds(200));
    EXPECT_EQ(messages.imu, nullptr);
    EXPECT_EQ(messages.roll_pitch, nullptr);

    diagnostic_msgs::msg::DiagnosticStatus status;
    ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status));
    EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    EXPECT_EQ(status.message, "Invalid IMU sample rejected");
    EXPECT_DOUBLE_EQ(diagnosticValueAsDouble(status, "Published samples"), 0.0);
    EXPECT_GT(diagnosticValueAsDouble(status, "Rejected invalid samples"), 0.0);
    EXPECT_EQ(findDiagnosticValue(status, "Latest sample age sec"), nullptr);
  }
}

TEST(Mpu6050DriverTest, RejectedSamplesPreserveFreshnessAndRecover)
{
  MockI2C mock;
  mock.reg_values[0x3b] = 0x40;  // 1g minus bias remains within the accepted range.
  auto node = std::make_shared<Mpu6050Driver>(
    testNodeName(), optionsWithBiases({0.0, 0.0, 0.0}, {30.0, 0.0, 0.0}), &mock);
  ASSERT_NE(spinAndCapture(node), nullptr);
  ASSERT_NE(spinAndCapture(node), nullptr);

  const auto reads_before_rejection = mock.sample_read_attempts;
  mock.reg_values[0x3b] = 0x00;  // Corrected acceleration becomes -30 m/s^2.
  const auto rejected = spinAndCaptureImuAndRollPitch(node, std::chrono::milliseconds(200));
  EXPECT_EQ(rejected.imu, nullptr);
  EXPECT_EQ(rejected.roll_pitch, nullptr);

  diagnostic_msgs::msg::DiagnosticStatus first;
  diagnostic_msgs::msg::DiagnosticStatus second;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &first));
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &second));
  EXPECT_EQ(second.message, "Invalid IMU sample rejected");
  const double published = diagnosticValueAsDouble(second, "Published samples");
  EXPECT_GT(published, 0.0);
  EXPECT_DOUBLE_EQ(published, diagnosticValueAsDouble(first, "Published samples"));
  EXPECT_DOUBLE_EQ(
    diagnosticValueAsDouble(second, "Latest sample interval sec"),
    diagnosticValueAsDouble(first, "Latest sample interval sec"));
  EXPECT_DOUBLE_EQ(
    diagnosticValueAsDouble(second, "Max sample interval error sec"),
    diagnosticValueAsDouble(first, "Max sample interval error sec"));
  EXPECT_GT(
    diagnosticValueAsDouble(second, "Rejected invalid samples"),
    diagnosticValueAsDouble(first, "Rejected invalid samples"));
  EXPECT_GT(
    diagnosticValueAsDouble(second, "Latest sample age sec"),
    diagnosticValueAsDouble(first, "Latest sample age sec"));

  const auto rejected_attempts = mock.sample_read_attempts - reads_before_rejection;
  mock.reg_values[0x3b] = 0x40;
  const auto recovered = spinAndCaptureImuAndRollPitch(node);
  ASSERT_NE(recovered.imu, nullptr);
  ASSERT_NE(recovered.roll_pitch, nullptr);
  EXPECT_TRUE(std::isfinite(recovered.imu->linear_acceleration.x));
  diagnostic_msgs::msg::DiagnosticStatus status;
  ASSERT_TRUE(spinAndCaptureDiagnosticStatus(node, "Data Status", &status));
  EXPECT_EQ(status.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(status.message, "Data OK");
  EXPECT_GT(diagnosticValueAsDouble(status, "Published samples"), published);
  EXPECT_GT(
    diagnosticValueAsDouble(status, "Max sample interval error sec"),
    diagnosticValueAsDouble(second, "Max sample interval error sec"));
  EXPECT_DOUBLE_EQ(
    diagnosticValueAsDouble(status, "Rejected invalid samples"),
    static_cast<double>(rejected_attempts));
}

TEST(Mpu6050DriverTest, FallsBackToDefaultPublishRateWhenZero)
{
  MockI2C mock;
  auto opts = optionsWithPublishRate(0.0);
  std::shared_ptr<Mpu6050Driver> node;

  ASSERT_NO_THROW({node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);});
  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr) << "Invalid publish_rate_hz must fall back and still publish";
}

TEST(Mpu6050DriverTest, FallsBackToDefaultPublishRateWhenNegative)
{
  MockI2C mock;
  auto opts = optionsWithPublishRate(-10.0);
  std::shared_ptr<Mpu6050Driver> node;

  ASSERT_NO_THROW({node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);});
  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr) << "Negative publish_rate_hz must fall back and still publish";
}

TEST(Mpu6050DriverTest, AcceptsPositivePublishRateOverride)
{
  MockI2C mock;
  auto opts = optionsWithPublishRate(200.0);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr) << "Positive publish_rate_hz override must keep publishing";
}

TEST(Mpu6050DriverTest, PositiveAccelValueConvertedCorrectly)
{
  // Raw = 0x1000 = 4096 => accel_x = 4096 / 16384.0 = 0.25 g = 2.4516625 m/s^2
  MockI2C mock;
  mock.reg_values[0x3b] = 0x10;  // ACCEL_X high byte
  mock.reg_values[0x3c] = 0x00;  // ACCEL_X low byte
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr) << "Expected an IMU message to be published";
  EXPECT_FLOAT_EQ(msg->linear_acceleration.x, 0.25f * STANDARD_GRAVITY);
}

TEST(Mpu6050DriverTest, NegativeAccelValueConvertedCorrectly)
{
  // Raw = 0x8000 = 32768 => two's complement: 32768 - 65536 = -32768
  // => accel_x = -32768 / 16384.0 = -2.0 g = -19.6133 m/s^2
  // Regression: old code used value-65534, yielding -1.9999... instead of -2.0
  MockI2C mock;
  mock.reg_values[0x3b] = 0x80;  // ACCEL_X high byte
  mock.reg_values[0x3c] = 0x00;  // ACCEL_X low byte
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_FLOAT_EQ(msg->linear_acceleration.x, -2.0f * STANDARD_GRAVITY);
}

TEST(Mpu6050DriverTest, MaxNegativeAccelValue)
{
  // Raw = 0xFFFF = 65535 => two's complement: -1 => -1 / 16384.0 g
  MockI2C mock;
  mock.reg_values[0x3b] = 0xFF;
  mock.reg_values[0x3c] = 0xFF;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->linear_acceleration.x, -STANDARD_GRAVITY / 16384.0f, 1e-6f);
}

TEST(Mpu6050DriverTest, MaxPositiveAccelValue)
{
  // Raw = 0x7FFF = 32767 => 32767 / 16384.0 g
  MockI2C mock;
  mock.reg_values[0x3b] = 0x7F;
  mock.reg_values[0x3c] = 0xFF;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->linear_acceleration.x, 32767.0f / 16384.0f * STANDARD_GRAVITY, 1e-4f);
}

TEST(Mpu6050DriverTest, GyroScalingApplied)
{
  // Raw = 0x0083 = 131 => angular_velocity.x = 131 / 131.0 = 1.0 deg/s
  MockI2C mock;
  mock.reg_values[0x43] = 0x00;
  mock.reg_values[0x44] = 0x83;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->angular_velocity.x, 1.0f * DEG_TO_RAD, 1e-4f);
}

TEST(Mpu6050DriverTest, NegativeGyroScalingApplied)
{
  // Raw = 0xFF7D = 65405 => two's complement: 65405 - 65536 = -131
  // => angular_velocity.x = -131 / 131.0 = -1.0 deg/s
  MockI2C mock;
  mock.reg_values[0x43] = 0xFF;
  mock.reg_values[0x44] = 0x7D;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->angular_velocity.x, -1.0f * DEG_TO_RAD, 1e-4f);
}

TEST(Mpu6050DriverTest, DefaultBiasOffsetsPreservePublishedImuValues)
{
  MockI2C mock;
  // Accel X/Y/Z: 0.25g, 0.5g, 1.0g.
  mock.setReg16(0x3b, 0x1000);
  mock.setReg16(0x3d, 0x2000);
  mock.setReg16(0x3f, 0x4000);
  // Gyro X/Y/Z: 1, 2, 3 deg/s.
  mock.setReg16(0x43, 0x0083);
  mock.setReg16(0x45, 0x0106);
  mock.setReg16(0x47, 0x0189);
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->linear_acceleration.x, 0.25f * STANDARD_GRAVITY, 1e-4f);
  EXPECT_NEAR(msg->linear_acceleration.y, 0.5f * STANDARD_GRAVITY, 1e-4f);
  EXPECT_NEAR(msg->linear_acceleration.z, 1.0f * STANDARD_GRAVITY, 1e-4f);
  EXPECT_NEAR(msg->angular_velocity.x, 1.0f * DEG_TO_RAD, 1e-4f);
  EXPECT_NEAR(msg->angular_velocity.y, 2.0f * DEG_TO_RAD, 1e-4f);
  EXPECT_NEAR(msg->angular_velocity.z, 3.0f * DEG_TO_RAD, 1e-4f);
}

TEST(Mpu6050DriverTest, AngularVelocityBiasOffsetsAreSubtracted)
{
  MockI2C mock;
  // Gyro X/Y/Z: 1, 2, -1 deg/s.
  mock.setReg16(0x43, 0x0083);
  mock.setReg16(0x45, 0x0106);
  mock.setReg16(0x47, 0xFF7D);
  auto opts = optionsWithBiases(
    {0.001, -0.002, 0.003},
    {0.0, 0.0, 0.0});
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->angular_velocity.x, 1.0 * DEG_TO_RAD - 0.001, 1e-6);
  EXPECT_NEAR(msg->angular_velocity.y, 2.0 * DEG_TO_RAD + 0.002, 1e-6);
  EXPECT_NEAR(msg->angular_velocity.z, -1.0 * DEG_TO_RAD - 0.003, 1e-6);
}

TEST(Mpu6050DriverTest, LinearAccelerationBiasOffsetsAreSubtracted)
{
  MockI2C mock;
  // Accel X/Y/Z: 0.25g, -0.25g, 1.0g.
  mock.setReg16(0x3b, 0x1000);
  mock.setReg16(0x3d, 0xF000);
  mock.setReg16(0x3f, 0x4000);
  auto opts = optionsWithBiases(
    {0.0, 0.0, 0.0},
    {0.10, -0.20, 0.30});
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->linear_acceleration.x, 0.25 * STANDARD_GRAVITY - 0.10, 1e-5);
  EXPECT_NEAR(msg->linear_acceleration.y, -0.25 * STANDARD_GRAVITY + 0.20, 1e-5);
  EXPECT_NEAR(msg->linear_acceleration.z, 1.0 * STANDARD_GRAVITY - 0.30, 1e-5);
}

TEST(Mpu6050DriverTest, BiasOffsetsFallBackWhenSizeIsInvalid)
{
  MockI2C mock;
  // Gyro X: 1 deg/s.
  mock.setReg16(0x43, 0x0083);
  // Accel X: 0.25g.
  mock.setReg16(0x3b, 0x1000);
  auto opts = optionsWithBiases(
    {0.010},
    {0.10, 0.0, 0.0});
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->angular_velocity.x, 1.0 * DEG_TO_RAD, 1e-6);
  EXPECT_NEAR(msg->linear_acceleration.x, 0.25 * STANDARD_GRAVITY - 0.10, 1e-5);
}

TEST(Mpu6050DriverTest, BiasOffsetsFallBackWhenValueIsNonFinite)
{
  MockI2C mock;
  // Gyro X: 1 deg/s.
  mock.setReg16(0x43, 0x0083);
  // Accel X: 0.25g.
  mock.setReg16(0x3b, 0x1000);
  auto opts = optionsWithBiases(
    {0.010, 0.0, 0.0},
    {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0});
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->angular_velocity.x, 1.0 * DEG_TO_RAD - 0.010, 1e-6);
  EXPECT_NEAR(msg->linear_acceleration.x, 0.25 * STANDARD_GRAVITY, 1e-5);
}

TEST(Mpu6050DriverTest, ImuMessageHasCorrectFrameId)
{
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_EQ(msg->header.frame_id, "imu");
}

TEST(Mpu6050DriverTest, FrameIdOverrideIsAppliedToImuAndRollPitch)
{
  MockI2C mock;
  auto node = std::make_shared<Mpu6050Driver>(
    testNodeName(), optionsWithFrameId("imu_link"), &mock);

  auto imu_msg = spinAndCapture(node);
  ASSERT_NE(imu_msg, nullptr);
  EXPECT_EQ(imu_msg->header.frame_id, "imu_link");

  auto roll_pitch_msg = spinAndCaptureRollPitch(node);
  ASSERT_NE(roll_pitch_msg, nullptr);
  EXPECT_EQ(roll_pitch_msg->header.frame_id, "imu_link");
}

TEST(Mpu6050DriverTest, EmptyFrameIdFallsBackToDefault)
{
  MockI2C mock;
  auto node = std::make_shared<Mpu6050Driver>(
    testNodeName(), optionsWithFrameId(""), &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_EQ(msg->header.frame_id, "imu");
}

TEST(Mpu6050DriverTest, ImuMessageTimestampIsSet)
{
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  const auto & stamp = msg->header.stamp;
  EXPECT_TRUE(stamp.sec != 0 || stamp.nanosec != 0)
    << "Message timestamp must be filled in";
}

TEST(Mpu6050DriverTest, ImuAndRollPitchUseTheSameSampleTimestamp)
{
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  const auto messages = spinAndCaptureImuAndRollPitch(node);
  ASSERT_NE(messages.imu, nullptr);
  ASSERT_NE(messages.roll_pitch, nullptr);
  EXPECT_EQ(messages.imu->header.stamp.sec, messages.roll_pitch->header.stamp.sec);
  EXPECT_EQ(messages.imu->header.stamp.nanosec, messages.roll_pitch->header.stamp.nanosec);
}

TEST(Mpu6050DriverTest, ImuMessageUsesDefaultCovariances)
{
  MockI2C mock;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);

  std::array<double, 9> default_orientation_covariance{};
  default_orientation_covariance[0] = -1.0;
  const std::array<double, 9> default_measurement_covariance{};

  expectCovarianceEquals(msg->orientation_covariance, default_orientation_covariance);
  expectCovarianceEquals(msg->angular_velocity_covariance, default_measurement_covariance);
  expectCovarianceEquals(msg->linear_acceleration_covariance, default_measurement_covariance);
}

TEST(Mpu6050DriverTest, ImuMessagePublishesConfiguredCovariances)
{
  MockI2C mock;
  const std::vector<double> angular_velocity_covariance{
    0.01, 0.001, 0.002,
    0.001, 0.02, 0.003,
    0.002, 0.003, 0.03,
  };
  const std::vector<double> linear_acceleration_covariance{
    0.10, 0.011, 0.012,
    0.011, 0.20, 0.013,
    0.012, 0.013, 0.30,
  };
  auto opts = optionsWithCovariances(angular_velocity_covariance, linear_acceleration_covariance);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);

  const std::array<double, 9> expected_angular_velocity_covariance{
    0.01, 0.001, 0.002,
    0.001, 0.02, 0.003,
    0.002, 0.003, 0.03,
  };
  const std::array<double, 9> expected_linear_acceleration_covariance{
    0.10, 0.011, 0.012,
    0.011, 0.20, 0.013,
    0.012, 0.013, 0.30,
  };

  expectCovarianceEquals(msg->angular_velocity_covariance, expected_angular_velocity_covariance);
  expectCovarianceEquals(
    msg->linear_acceleration_covariance, expected_linear_acceleration_covariance);
}

TEST(Mpu6050DriverTest, ImuMessageFallsBackWhenCovarianceSizeIsInvalid)
{
  MockI2C mock;
  const std::vector<double> invalid_angular_velocity_covariance{0.01, 0.02, 0.03};
  const std::vector<double> linear_acceleration_covariance{
    0.10, 0.0, 0.0,
    0.0, 0.20, 0.0,
    0.0, 0.0, 0.30,
  };
  auto opts =
    optionsWithCovariances(invalid_angular_velocity_covariance, linear_acceleration_covariance);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);

  const std::array<double, 9> default_measurement_covariance{};
  const std::array<double, 9> expected_linear_acceleration_covariance{
    0.10, 0.0, 0.0,
    0.0, 0.20, 0.0,
    0.0, 0.0, 0.30,
  };

  expectCovarianceEquals(msg->angular_velocity_covariance, default_measurement_covariance);
  expectCovarianceEquals(
    msg->linear_acceleration_covariance, expected_linear_acceleration_covariance);
}

TEST(Mpu6050DriverTest, ImuMessageFallsBackWhenCovarianceContainsNonFiniteValue)
{
  MockI2C mock;
  const std::vector<double> angular_velocity_covariance{
    0.01, 0.0, 0.0,
    0.0, std::numeric_limits<double>::quiet_NaN(), 0.0,
    0.0, 0.0, 0.03,
  };
  const std::vector<double> linear_acceleration_covariance{
    0.10, 0.0, 0.0,
    0.0, 0.20, 0.0,
    0.0, 0.0, 0.30,
  };
  auto opts = optionsWithCovariances(angular_velocity_covariance, linear_acceleration_covariance);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);

  const std::array<double, 9> default_measurement_covariance{};
  const std::array<double, 9> expected_linear_acceleration_covariance{
    0.10, 0.0, 0.0,
    0.0, 0.20, 0.0,
    0.0, 0.0, 0.30,
  };

  expectCovarianceEquals(msg->angular_velocity_covariance, default_measurement_covariance);
  expectCovarianceEquals(
    msg->linear_acceleration_covariance, expected_linear_acceleration_covariance);
}

TEST(Mpu6050DriverTest, ImuMessageFallsBackWhenCovarianceDiagonalIsNegative)
{
  MockI2C mock;
  const std::vector<double> angular_velocity_covariance{
    0.01, 0.0, 0.0,
    0.0, 0.02, 0.0,
    0.0, 0.0, 0.03,
  };
  const std::vector<double> invalid_linear_acceleration_covariance{
    0.10, 0.0, 0.0,
    0.0, -0.20, 0.0,
    0.0, 0.0, 0.30,
  };
  auto opts =
    optionsWithCovariances(angular_velocity_covariance, invalid_linear_acceleration_covariance);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);

  const std::array<double, 9> expected_angular_velocity_covariance{
    0.01, 0.0, 0.0,
    0.0, 0.02, 0.0,
    0.0, 0.0, 0.03,
  };
  const std::array<double, 9> default_measurement_covariance{};

  expectCovarianceEquals(msg->angular_velocity_covariance, expected_angular_velocity_covariance);
  expectCovarianceEquals(msg->linear_acceleration_covariance, default_measurement_covariance);
}

TEST(Mpu6050DriverTest, ImuMessageAcceptsCovarianceRoundingError)
{
  MockI2C mock;
  const std::vector<double> angular_velocity_covariance{
    0.01, 0.001, 0.002,
    0.001 + 5e-15, 0.02, 0.003,
    0.002, 0.003, 0.03,
  };
  const std::vector<double> linear_acceleration_covariance(9, 0.0);
  auto opts = optionsWithCovariances(angular_velocity_covariance, linear_acceleration_covariance);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  expectCovarianceEquals(
    msg->angular_velocity_covariance,
    std::array<double, 9>{
    0.01, 0.001, 0.002,
    0.001 + 5e-15, 0.02, 0.003,
    0.002, 0.003, 0.03,
  });
  expectCovarianceEquals(msg->linear_acceleration_covariance, std::array<double, 9>{});
}

TEST(Mpu6050DriverTest, ChecksSmallCovariancesAtDifferentScales)
{
  for (const double scale : {1.0, 1e-200, 1e200}) {
    SCOPED_TRACE(scale);
    MockI2C mock;
    const double x = 5e-7 * scale;
    const std::vector<double> invalid{scale, 0, 0, 0, 0, x, 0, x, 0};
    const std::vector<double> valid{scale, 0, 0, 0, x, x, 0, x, x};
    auto opts = optionsWithCovariances(invalid, valid);
    auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

    auto msg = spinAndCapture(node);
    ASSERT_NE(msg, nullptr);
    expectCovarianceEquals(msg->angular_velocity_covariance, std::array<double, 9>{});
    expectCovarianceEquals(
      msg->linear_acceleration_covariance,
      std::array<double, 9>{scale, 0, 0, 0, x, x, 0, x, x});
  }
}

TEST(Mpu6050DriverTest, ChecksCovarianceNearSingularBoundary)
{
  MockI2C mock;
  // All two-axis blocks are PSD, but the full matrix is indefinite.
  const double x = 1.0 - 1e-7;
  const double y = 1.0 - 6e-7;
  const std::vector<double> invalid{1, x, x, x, 1, y, x, y, 1};
  const std::vector<double> rounded{1, 0, 0, 0, 0, 5e-13, 0, 5e-13, 0};
  auto opts = optionsWithCovariances(invalid, rounded);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  expectCovarianceEquals(msg->angular_velocity_covariance, std::array<double, 9>{});
  expectCovarianceEquals(
    msg->linear_acceleration_covariance,
    std::array<double, 9>{1, 0, 0, 0, 0, 5e-13, 0, 5e-13, 0});
}

TEST(Mpu6050DriverTest, ImuMessageFallsBackWhenCovarianceIsNotSymmetric)
{
  MockI2C mock;
  const std::vector<double> invalid_angular_velocity_covariance{
    0.01, 0.001, 0.002,
    0.0, 0.02, 0.003,
    0.002, 0.003, 0.03,
  };
  const std::vector<double> linear_acceleration_covariance(9, 0.0);
  auto opts =
    optionsWithCovariances(invalid_angular_velocity_covariance, linear_acceleration_covariance);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  expectCovarianceEquals(msg->angular_velocity_covariance, std::array<double, 9>{});
  expectCovarianceEquals(msg->linear_acceleration_covariance, std::array<double, 9>{});
}

TEST(Mpu6050DriverTest, ImuMessageFallsBackWhenCovarianceIsNotPositiveSemidefinite)
{
  MockI2C mock;
  const std::vector<double> invalid_angular_velocity_covariance{
    1.0, 2.0, 0.0,
    2.0, 1.0, 0.0,
    0.0, 0.0, 1.0,
  };
  const std::vector<double> linear_acceleration_covariance(9, 0.0);
  auto opts =
    optionsWithCovariances(invalid_angular_velocity_covariance, linear_acceleration_covariance);
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  expectCovarianceEquals(msg->angular_velocity_covariance, std::array<double, 9>{});
  expectCovarianceEquals(msg->linear_acceleration_covariance, std::array<double, 9>{});
}

TEST(Mpu6050DriverTest, AllAxesPublishedCorrectly)
{
  // Set distinct values on all 6 axes to verify they are mapped correctly.
  MockI2C mock;
  // Accel X: raw = 0x0200 = 512  => 512  / 16384.0 = 0.03125 g
  mock.setReg16(0x3b, 0x0200);
  // Accel Y: raw = 0x0400 = 1024 => 1024 / 16384.0 = 0.0625 g
  mock.setReg16(0x3d, 0x0400);
  // Accel Z: raw = 0x0800 = 2048 => 2048 / 16384.0 = 0.125 g
  mock.setReg16(0x3f, 0x0800);
  // Gyro X: raw = 0x0083 = 131   => 131  / 131.0   = 1.0 deg/s
  mock.setReg16(0x43, 0x0083);
  // Gyro Y: raw = 0x0106 = 262   => 262  / 131.0   = 2.0 deg/s
  mock.setReg16(0x45, 0x0106);
  // Gyro Z: raw = 0x0189 = 393   => 393  / 131.0   = 3.0 deg/s
  mock.setReg16(0x47, 0x0189);

  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCapture(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->linear_acceleration.x, 0.03125f * STANDARD_GRAVITY, 1e-4f);
  EXPECT_NEAR(msg->linear_acceleration.y, 0.0625f * STANDARD_GRAVITY, 1e-4f);
  EXPECT_NEAR(msg->linear_acceleration.z, 0.125f * STANDARD_GRAVITY, 1e-4f);
  EXPECT_NEAR(msg->angular_velocity.x, 1.0f * DEG_TO_RAD, 1e-4f);
  EXPECT_NEAR(msg->angular_velocity.y, 2.0f * DEG_TO_RAD, 1e-4f);
  EXPECT_NEAR(msg->angular_velocity.z, 3.0f * DEG_TO_RAD, 1e-4f);
}

TEST(Mpu6050DriverTest, RollPitchZeroWhenFlat)
{
  // Flat orientation: accel_x = 0, accel_y = 0, accel_z = 1g.
  MockI2C mock;
  mock.reg_values[0x3f] = 0x40;  // ACCEL_Z high byte => 16384 / 16384 = 1.0 g
  mock.reg_values[0x40] = 0x00;  // ACCEL_Z low byte
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCaptureRollPitch(node);
  ASSERT_NE(msg, nullptr) << "Expected a roll_pitch message to be published";
  EXPECT_NEAR(msg->vector.x, 0.0f, 0.01f) << "Roll must be 0 when flat";
  EXPECT_NEAR(msg->vector.y, 0.0f, 0.01f) << "Pitch must be 0 when flat";
  EXPECT_EQ(msg->vector.z, 0.0f);
  EXPECT_EQ(msg->header.frame_id, "imu");
}

TEST(Mpu6050DriverTest, RollFortyFiveDegrees)
{
  // accel_x = 0, accel_y = 1g, accel_z = 1g => roll = atan2(1, 1) = 45°.
  MockI2C mock;
  mock.reg_values[0x3d] = 0x40;  // ACCEL_Y high byte
  mock.reg_values[0x3e] = 0x00;  // ACCEL_Y low byte
  mock.reg_values[0x3f] = 0x40;  // ACCEL_Z high byte
  mock.reg_values[0x40] = 0x00;  // ACCEL_Z low byte
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCaptureRollPitch(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->vector.x, 45.0f, 0.01f) << "Roll must be 45° when accel_y == accel_z";
  EXPECT_NEAR(msg->vector.y, 0.0f, 0.01f) << "Pitch must be 0 when accel_x == 0";
}

TEST(Mpu6050DriverTest, RollKeepsQuadrantWithNegativeZ)
{
  // accel_x = 0, accel_y = 1g, accel_z = -1g => atan2(1, -1) = 135°.
  MockI2C mock;
  mock.reg_values[0x3d] = 0x40;  // ACCEL_Y high byte => 1.0 g
  mock.reg_values[0x3e] = 0x00;
  mock.reg_values[0x3f] = 0xC0;  // ACCEL_Z high byte => -1.0 g
  mock.reg_values[0x40] = 0x00;
  rclcpp::NodeOptions opts;
  auto node = std::make_shared<Mpu6050Driver>(testNodeName(), opts, &mock);

  auto msg = spinAndCaptureRollPitch(node);
  ASSERT_NE(msg, nullptr);
  EXPECT_NEAR(msg->vector.x, 135.0f, 0.01f) << "Roll must preserve quadrant information";
  EXPECT_NEAR(msg->vector.y, 0.0f, 0.01f);
}

// ---------------------------------------------------------------------------

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

// Copyright 2026 Takeshi Miura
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

#ifndef IMU_DRIVER__DETAIL__PUBLISHER_QOS_HPP_
#define IMU_DRIVER__DETAIL__PUBLISHER_QOS_HPP_

#include <string>

#include <rclcpp/qos.hpp>

namespace imu_driver
{
namespace detail
{
// "sensor_data" selects rclcpp::SensorDataQoS(); any other value (including
// "reliable" and invalid strings) selects the original KeepLast(10) reliable profile.
inline rclcpp::QoS resolvePublisherQoS(const std::string & name)
{
  if (name == "sensor_data") {
    return rclcpp::SensorDataQoS();
  }
  return rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
}
}  // namespace detail
}  // namespace imu_driver

#endif  // IMU_DRIVER__DETAIL__PUBLISHER_QOS_HPP_

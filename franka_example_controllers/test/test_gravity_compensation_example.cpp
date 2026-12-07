// Copyright (c) 2023 Franka Emika GmbH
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
#include <memory>
#include <vector>

#include "franka_example_controllers/gravity_compensation_example_controller.hpp"
#include "rclcpp/rclcpp.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

using hardware_interface::CommandInterface;
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::LoanedCommandInterface;

void assert_val_eq(const CommandInterface& cmdintf) {
#ifdef HW_HAS_GET_OPT
  const double val = cmdintf.get_optional().value();
#else
  const double val = cmdintf.get_value();
#endif
  ASSERT_EQ(val, 0.0);
}

class TestGravityCompensationExample : public ::testing::Test {
 public:
  static void SetUpTestSuite();
  static void TearDownTestSuite();

  void SetUp();
  void TearDown();

  void SetUpController();

 protected:
  std::unique_ptr<franka_example_controllers::GravityCompensationExampleController> controller_;

  // dummy joint state values used for tests
  static constexpr uint8_t kDOF = 7;
  const std::vector<std::string> joint_names_ = {"joint1", "joint2", "joint3", "joint4",
                                                 "joint5", "joint6", "joint7"};
  static constexpr std::array<double, kDOF> joint_commands_ = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

  std::array<CommandInterface::SharedPtr, kDOF> joint_pos_cmd_;
};

void TestGravityCompensationExample::SetUpTestSuite() {
  rclcpp::init(0, nullptr);
}

void TestGravityCompensationExample::TearDownTestSuite() {
  rclcpp::shutdown();
}

void TestGravityCompensationExample::SetUp() {
  controller_ =
      std::make_unique<franka_example_controllers::GravityCompensationExampleController>();
  for (std::size_t i = 0; i < kDOF; i++) {
    joint_pos_cmd_[i] = std::make_shared<CommandInterface>(joint_names_[i], HW_IF_EFFORT);
    ASSERT_TRUE(joint_pos_cmd_[i]->set_value(joint_commands_[i]));
  }
}

void TestGravityCompensationExample::TearDown() {
  controller_.reset(nullptr);
}

void TestGravityCompensationExample::SetUpController() {
  controller_interface::ControllerInterfaceParams params;
  params.controller_name="test_gravitiy_compensation_example";
  params.robot_description=ros2_control_test_assets::minimal_robot_urdf;  // urdf
  params.node_options=rclcpp::NodeOptions().enable_logger_service(true);  // node_options
  const auto result = controller_->init(params);
  ASSERT_EQ(result, controller_interface::return_type::OK);
  std::vector<LoanedCommandInterface> command_ifs;
  for (std::size_t i = 0; i < kDOF; i++) {
    command_ifs.emplace_back(joint_pos_cmd_[i], nullptr);
  }

  controller_->get_node()->declare_parameter("joints", std::vector<std::string>{});

  controller_->assign_interfaces(std::move(command_ifs), {});
}

TEST_F(TestGravityCompensationExample, JointsParameterNotSet) {
  GTEST_SKIP() << "Skipping joint parameters not set test";
  SetUpController();

  // TODO(baris) configure must fail, 'joints' parameter not set
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
}

TEST_F(TestGravityCompensationExample, JointsParameterIsEmpty) {
  GTEST_SKIP() << "Skipping joints parameter is empty test";
  SetUpController();
  controller_->get_node()->set_parameter({"joints", std::vector<std::string>()});

  // Should return ERROR!!
  // TODO(baris) params_.joints can't be empty add a check
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::ERROR);
}

TEST_F(TestGravityCompensationExample, given_correct_number_of_joints_configure_returns_success) {
  SetUpController();
  controller_->get_node()->set_parameter({"joints", joint_names_});

  // configure successful
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}

TEST_F(TestGravityCompensationExample, given_joints_and_interface_when_update_expect_zero_values) {
  SetUpController();
  controller_->get_node()->set_parameter({"joints", joint_names_});

  // configure successful
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  // update successful though no command has been send yet
  ASSERT_EQ(controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
            controller_interface::return_type::OK);

  // check joint commands are updated to zero torque value
  for (std::size_t i = 0; i < kDOF; i++) {
    assert_val_eq(*joint_pos_cmd_[i]);
  }
}

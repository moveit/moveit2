/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Sylvester Kaczmarek
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of PickNik Robotics nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

#include <moveit_setup_framework/testing_utils.hpp>
#include <moveit_setup_framework/data/urdf_config.hpp>
#include <fstream>

using moveit_setup::MoveItSetupTest;

TEST_F(MoveItSetupTest, LoadPreviousRestoresXacroArguments)
{
  output_dir_ /= "urdf_config";
  std::filesystem::create_directories(output_dir_);
  const auto xacro_path = output_dir_ / "test.urdf.xacro";
  {
    std::ofstream file(xacro_path);
    ASSERT_TRUE(file.is_open());
    file << R"xml(<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="test">
  <xacro:arg name="link_name" default="default_link"/>
  <link name="$(arg link_name)"/>
</robot>)xml";
  }

  auto config = config_data_->get<moveit_setup::URDFConfig>("urdf");
  YAML::Node saved;
  saved["package"] = "moveit_setup_framework";
  saved["relative_path"] = xacro_path.string();
  saved["xacro_args"] = "link_name:=custom_link";
  config->loadPrevious(output_dir_, saved);
  ASSERT_NE(config->getModel().getRoot(), nullptr);
  EXPECT_EQ(config->getModel().getRoot()->name, "custom_link");

  saved.remove("xacro_args");
  config->loadPrevious(output_dir_, saved);
  ASSERT_NE(config->getModel().getRoot(), nullptr);
  EXPECT_EQ(config->getModel().getRoot()->name, "default_link");
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

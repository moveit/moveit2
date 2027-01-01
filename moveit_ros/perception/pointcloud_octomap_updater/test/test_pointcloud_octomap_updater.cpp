/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, Rahul-cs50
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
 *   * Neither the name of the copyright holder nor the names of its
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

#include <gtest/gtest.h>

#include <moveit/occupancy_map_monitor/occupancy_map_monitor.hpp>
#include <moveit/pointcloud_octomap_updater/pointcloud_octomap_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace
{
constexpr double RESOLUTION = 0.1;

// x, y, z, intensity of each point; no coordinate is on a voxel boundary
const std::vector<std::array<float, 4>> POINTS = { { 1.03f, 0.27f, 0.33f, 2.07f },
                                                   { 1.47f, -0.33f, 0.53f, 2.47f },
                                                   { 0.83f, 0.67f, 0.13f, 1.87f },
                                                   { 1.27f, 0.07f, 0.77f, 2.27f } };

// Build a 2x2 organized cloud of POINTS whose fields x, y, z, intensity start at the given byte offsets.
// Two rows, so that each field's iterator has to be moved to the start of the second row.
sensor_msgs::msg::PointCloud2 makeCloud(const std::array<uint32_t, 4>& offsets)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = "map";
  cloud.height = 2;
  cloud.width = POINTS.size() / cloud.height;
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 16;
  cloud.row_step = cloud.point_step * cloud.width;
  const std::array<std::string, 4> names = { "x", "y", "z", "intensity" };
  for (size_t i = 0; i < names.size(); ++i)
  {
    sensor_msgs::msg::PointField field;
    field.name = names[i];
    field.offset = offsets[i];
    field.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field.count = 1;
    cloud.fields.push_back(field);
  }
  cloud.data.resize(cloud.row_step * cloud.height);
  for (size_t p = 0; p < POINTS.size(); ++p)
  {
    for (size_t i = 0; i < names.size(); ++i)
      std::memcpy(&cloud.data[p * cloud.point_step + offsets[i]], &POINTS[p][i], sizeof(float));
  }
  return cloud;
}

struct UpdaterOutput
{
  std::vector<octomap::point3d> occupied;  // centers of the occupied voxels
  sensor_msgs::msg::PointCloud2::ConstSharedPtr filtered;
};

// Feed one cloud to a PointCloudOctomapUpdater and return the occupied voxels and the filtered cloud
UpdaterOutput runUpdater(const sensor_msgs::msg::PointCloud2& cloud)
{
  rclcpp::NodeOptions options;
  options.automatically_declare_parameters_from_overrides(true);
  options.parameter_overrides({ { "cloud.point_cloud_topic", "test_cloud" },
                                { "cloud.max_range", 5.0 },
                                { "cloud.padding_offset", 0.0 },
                                { "cloud.padding_scale", 1.0 },
                                { "cloud.point_subsample", 1 },
                                { "cloud.max_update_rate", 0.0 },
                                { "cloud.filtered_cloud_topic", "filtered_cloud" } });
  auto node = std::make_shared<rclcpp::Node>("test_pointcloud_octomap_updater", options);

  // No TF buffer and no map frame: the updater takes the cloud's frame as the map frame
  occupancy_map_monitor::OccupancyMapMonitor monitor(node, RESOLUTION);
  auto updater = std::make_shared<occupancy_map_monitor::PointCloudOctomapUpdater>();
  updater->setMonitor(&monitor);
  EXPECT_TRUE(updater->initialize(node));
  EXPECT_TRUE(updater->setParams("cloud"));
  monitor.addUpdater(updater);
  // No shapes are masked out, so there are no shape transforms to provide
  updater->setTransformCacheCallback([](const std::string& /*frame*/, const rclcpp::Time& /*stamp*/,
                                        occupancy_map_monitor::ShapeTransformCache& /*cache*/) { return true; });

  std::atomic<bool> updated{ false };
  monitor.setUpdateCallback([&updated] { updated = true; });
  monitor.startMonitor();

  UpdaterOutput output;
  auto subscription = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "filtered_cloud", rclcpp::SensorDataQoS(),
      [&output](const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg) { output.filtered = msg; });
  auto publisher = node->create_publisher<sensor_msgs::msg::PointCloud2>("test_cloud", rclcpp::SensorDataQoS());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while ((!updated || !output.filtered) && std::chrono::steady_clock::now() < deadline)
  {
    publisher->publish(cloud);
    executor.spin_all(std::chrono::milliseconds(100));
  }
  monitor.stopMonitor();
  EXPECT_TRUE(updated) << "the updater never processed the cloud";

  const collision_detection::OccMapTreePtr& tree = monitor.getOcTreePtr();
  tree->lockRead();
  for (auto it = tree->begin_leafs(), end = tree->end_leafs(); it != end; ++it)
  {
    if (tree->isNodeOccupied(*it))
      output.occupied.push_back(it.getCoordinate());
  }
  tree->unlockRead();
  return output;
}

void expectFilteredCloudHoldsPoints(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& filtered)
{
  ASSERT_NE(filtered, nullptr) << "no filtered cloud was published";
  ASSERT_EQ(static_cast<size_t>(filtered->width) * filtered->height, POINTS.size());
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*filtered, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*filtered, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*filtered, "z");
  for (const auto& point : POINTS)
  {
    EXPECT_FLOAT_EQ(*iter_x, point[0]);
    EXPECT_FLOAT_EQ(*iter_y, point[1]);
    EXPECT_FLOAT_EQ(*iter_z, point[2]);
    ++iter_x;
    ++iter_y;
    ++iter_z;
  }
}

void expectOccupiedAtPoints(const std::vector<octomap::point3d>& occupied)
{
  ASSERT_EQ(occupied.size(), POINTS.size());
  for (const auto& point : POINTS)
  {
    bool found = false;
    for (const auto& center : occupied)
    {
      if (std::abs(center.x() - point[0]) < RESOLUTION / 2 && std::abs(center.y() - point[1]) < RESOLUTION / 2 &&
          std::abs(center.z() - point[2]) < RESOLUTION / 2)
        found = true;
    }
    EXPECT_TRUE(found) << "no occupied voxel at (" << point[0] << ", " << point[1] << ", " << point[2] << ')';
  }
}
}  // namespace

TEST(PointCloudOctomapUpdater, UsesXyzStoredContiguously)
{
  const UpdaterOutput output = runUpdater(makeCloud({ 0, 4, 8, 12 }));
  expectOccupiedAtPoints(output.occupied);
  expectFilteredCloudHoldsPoints(output.filtered);
}

// y and z are not right after x here, as PointCloud2 allows; the updater must still use the y and z fields
TEST(PointCloudOctomapUpdater, UsesXyzWithAFieldBetweenXAndY)
{
  const UpdaterOutput output = runUpdater(makeCloud({ 0, 8, 12, 4 }));
  expectOccupiedAtPoints(output.occupied);
  expectFilteredCloudHoldsPoints(output.filtered);
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}

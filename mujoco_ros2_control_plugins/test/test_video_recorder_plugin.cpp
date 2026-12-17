/**
 * Copyright (c) 2026, United States Government, as represented by the
 * Administrator of the National Aeronautics and Space Administration.
 *
 * All rights reserved.
 *
 * This software is licensed under the Apache License, Version 2.0
 * (the "License"); you may not use this file except in compliance with the
 * License. You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
 * License for the specific language governing permissions and limitations
 * under the License.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>

#include <unistd.h>

#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>

#include "video_recorder_plugin.hpp"

using namespace std::chrono_literals;

namespace
{
std::string single_camera_xml(const std::string& camera_name, const std::string& resolution = "64 48")
{
  return R"(<?xml version="1.0"?>
<mujoco model="with_camera">
  <worldbody>
    <body name="box" pos="0 0 0.1">
      <freejoint/>
      <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
      <geom type="box" size="0.05 0.05 0.05"/>
    </body>
    <camera name=")" +
         camera_name + R"(" pos="0 -1 1" xyaxes="1 0 0 0 0.707 0.707"
            fovy="60" resolution=")" +
         resolution + R"("/>
  </worldbody>
</mujoco>
)";
}
}  // namespace

class VideoRecorderPluginTest : public ::testing::Test
{
protected:
  static constexpr auto WAIT_TIMEOUT = 2s;
  static constexpr auto POLL_INTERVAL = 20ms;

  static void SetUpTestSuite()
  {
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok())
    {
      rclcpp::shutdown();
    }
  }

  void SetUp() override
  {
    node_ = rclcpp::Node::make_shared("test_video_recorder_plugin_node");
    plugin_node_ = node_->create_sub_node("video_recorder_plugin");
  }

  void TearDown() override
  {
    plugin_node_.reset();
    node_.reset();

    if (data_)
    {
      mj_deleteData(data_);
      data_ = nullptr;
    }
    if (model_)
    {
      mj_deleteModel(model_);
      model_ = nullptr;
    }

    for (const auto& path : temp_files_)
    {
      if (std::filesystem::exists(path))
      {
        std::filesystem::remove(path);
      }
    }
  }

  void load_model(const std::string& xml)
  {
    auto path = "/tmp/test_video_recorder_plugin_model_" + std::to_string(temp_files_.size()) + ".xml";
    {
      std::ofstream f(path);
      f << xml;
    }
    temp_files_.push_back(path);

    char error[1000] = "";
    model_ = mj_loadXML(path.c_str(), nullptr, error, sizeof(error));
    ASSERT_NE(model_, nullptr) << "mj_loadXML failed: " << error;
    data_ = mj_makeData(model_);
    ASSERT_NE(data_, nullptr);
  }

  // Blocks until the rendering thread has finished initializing its GL context.
  void wait_for_rendering(mujoco_ros2_control_plugins::VideoRecorderPlugin& plugin)
  {
    const auto deadline = std::chrono::steady_clock::now() + WAIT_TIMEOUT;
    while (!plugin.is_rendering_available() && std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(POLL_INTERVAL);
    }
    ASSERT_TRUE(plugin.is_rendering_available()) << "OpenGL rendering unavailable in this environment!!! Failing...";
  }

  std::string declare_output_path()
  {
    const std::string path = "/tmp/test_video_recorder_plugin_output_" + std::to_string(::getpid()) + "_" +
                             std::to_string(temp_files_.size()) + ".mp4";
    temp_files_.push_back(path);
    const std::string param_prefix = "mujoco_plugins." + plugin_node_->get_sub_namespace() + ".";
    plugin_node_->declare_parameter(param_prefix + "output_path", path);
    return path;
  }

  void declare_camera_name(const std::string& camera_name)
  {
    const std::string param_prefix = "mujoco_plugins." + plugin_node_->get_sub_namespace() + ".";
    plugin_node_->declare_parameter(param_prefix + "camera_name", camera_name);
  }

  // Returns the number of decodable video frames in an mp4, or -1 if ffprobe couldn't read it.
  int count_video_frames(const std::string& path)
  {
    const std::string probe_cmd = "ffprobe -v error -count_frames -select_streams v:0 "
                                  "-show_entries stream=nb_read_frames -of csv=p=0 '" +
                                  path + "' 2>/dev/null";
    FILE* probe = popen(probe_cmd.c_str(), "r");
    if (!probe)
    {
      return -1;
    }
    char buf[64] = {};
    if (!fgets(buf, sizeof(buf), probe))
    {
      pclose(probe);
      return -1;
    }
    pclose(probe);
    return std::atoi(buf);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr plugin_node_;
  mjModel* model_{ nullptr };
  mjData* data_{ nullptr };
  std::vector<std::string> temp_files_;
};

// camera_name is required; init must fail cleanly (no render thread, no ffmpeg) without it.
TEST_F(VideoRecorderPluginTest, InitFailsWithoutCameraName)
{
  load_model(single_camera_xml("test_cam"));

  mujoco_ros2_control_plugins::VideoRecorderPlugin plugin;
  EXPECT_FALSE(plugin.init(plugin_node_, model_, data_, []() { return 0; }));
  plugin.cleanup();
}

// A camera_name that doesn't match any camera in the model must fail init.
TEST_F(VideoRecorderPluginTest, InitFailsWithUnknownCamera)
{
  load_model(single_camera_xml("test_cam"));
  declare_camera_name("does_not_exist");

  mujoco_ros2_control_plugins::VideoRecorderPlugin plugin;
  EXPECT_FALSE(plugin.init(plugin_node_, model_, data_, []() { return 0; }));
  plugin.cleanup();
}

// Odd camera resolutions aren't supported (libx264's yuv420p needs even width/height).
TEST_F(VideoRecorderPluginTest, InitFailsWithOddResolution)
{
  load_model(single_camera_xml("test_cam", "65 48"));
  declare_camera_name("test_cam");

  mujoco_ros2_control_plugins::VideoRecorderPlugin plugin;
  EXPECT_FALSE(plugin.init(plugin_node_, model_, data_, []() { return 0; }));
  plugin.cleanup();
}

// End-to-end: captured frames must land in a playable mp4 with the expected frame count once
// the plugin is cleaned up (i.e. ffmpeg has finalized the file).
TEST_F(VideoRecorderPluginTest, RecordsFramesToPlayableFile)
{
  load_model(single_camera_xml("test_cam"));
  declare_camera_name("test_cam");
  const std::string output_path = declare_output_path();

  mujoco_ros2_control_plugins::VideoRecorderPlugin plugin;
  // GLFW is not initialized and no OpenGL framebuffer will be available, so fall back to EGL.
  ASSERT_TRUE(plugin.init(plugin_node_, model_, data_, []() { return 0; }));
  wait_for_rendering(plugin);

  constexpr int kFrames = 5;
  for (int i = 0; i < kFrames; ++i)
  {
    plugin.trigger_capture();
  }

  plugin.cleanup();

  ASSERT_TRUE(std::filesystem::exists(output_path));
  EXPECT_GT(std::filesystem::file_size(output_path), 0u);
  EXPECT_EQ(count_video_frames(output_path), kFrames);
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

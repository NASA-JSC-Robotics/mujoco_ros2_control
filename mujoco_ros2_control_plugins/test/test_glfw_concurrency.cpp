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
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>

#include "camera_plugin.hpp"
#include "video_recorder_plugin.hpp"

using namespace std::chrono_literals;

namespace
{
std::string single_camera_xml(const std::string& camera_name)
{
  return R"(<?xml version="1.0"?>
<mujoco model="m">
  <worldbody>
    <body name="box" pos="0 0 0.1">
      <freejoint/>
      <inertial pos="0 0 0" mass="1.0" diaginertia="0.01 0.01 0.01"/>
      <geom type="box" size="0.05 0.05 0.05"/>
    </body>
    <camera name=")" +
         camera_name + R"(" pos="0 -1 1" xyaxes="1 0 0 0 0.707 0.707"
            fovy="60" resolution="64 48"/>
  </worldbody>
</mujoco>
)";
}
}  // namespace

// Regression test for a crash where CameraPlugin's and VideoRecorderPlugin's independent GLFW
// rendering threads raced on GLFW's X11 backend: glfwInit/glfwWindowHint/glfwCreateWindow are
// documented "must only be called from the main thread", and on Linux the X11 backend enforces
// this (loosely) via a single global error-handler slot that asserts if two threads touch it
// concurrently (`_glfwGrabErrorHandlerX11` abort). CameraPlugin alone got away with calling GLFW
// off the main thread because it was the only such thread; adding VideoRecorderPlugin's own
// thread made the two race reliably. Both plugins now hold a shared `glfw_mutex()` around their
// GLFW call sites (see glfw_lock.hpp).
//
// This test proves that lock actually serializes two *different* plugin instances rather than
// each locking its own private mutex, by having both plugins' injected GlfwInitFn record when it
// acquired the shared critical section and hold it for 50ms. It can't reproduce the literal X11
// assertion itself -- that needs a real display, and this sandbox has none, so both plugins fall
// back to EGL regardless -- but it does prove the shared lock is correctly wired and doesn't
// deadlock across plugin types.
TEST(GlfwConcurrencyTest, CameraAndVideoRecorderPluginsSerializeGlfwAccess)
{
  if (!rclcpp::ok())
  {
    rclcpp::init(0, nullptr);
  }

  auto node = rclcpp::Node::make_shared("test_glfw_concurrency_node");
  auto camera_node = node->create_sub_node("camera_plugin");
  auto recorder_node = node->create_sub_node("video_recorder_plugin");

  const std::string camera_model_path = "/tmp/test_glfw_concurrency_camera.xml";
  const std::string recorder_model_path = "/tmp/test_glfw_concurrency_recorder.xml";
  {
    std::ofstream f(camera_model_path);
    f << single_camera_xml("cam");
  }
  {
    std::ofstream f(recorder_model_path);
    f << single_camera_xml("recording_camera");
  }

  char error[1000] = "";
  mjModel* camera_model = mj_loadXML(camera_model_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_NE(camera_model, nullptr) << "mj_loadXML failed: " << error;
  mjData* camera_data = mj_makeData(camera_model);

  mjModel* recorder_model = mj_loadXML(recorder_model_path.c_str(), nullptr, error, sizeof(error));
  ASSERT_NE(recorder_model, nullptr) << "mj_loadXML failed: " << error;
  mjData* recorder_data = mj_makeData(recorder_model);

  const std::string output_path = "/tmp/test_glfw_concurrency_output.mp4";
  {
    const std::string prefix = "mujoco_plugins." + recorder_node->get_sub_namespace() + ".";
    recorder_node->declare_parameter(prefix + "camera_name", std::string("recording_camera"));
    recorder_node->declare_parameter(prefix + "output_path", output_path);
  }

  // Both lambdas record when they entered the locked section and hold it for 50ms before
  // returning 0 (forcing the EGL fallback). If the two plugins share one mutex, their
  // [enter, enter+50ms) critical sections cannot overlap.
  std::mutex record_mutex;
  std::vector<std::pair<std::string, std::chrono::steady_clock::time_point>> enters;
  auto make_glfw_fn = [&](const std::string& label) {
    return [&record_mutex, &enters, label]() {
      {
        std::lock_guard<std::mutex> lock(record_mutex);
        enters.emplace_back(label, std::chrono::steady_clock::now());
      }
      std::this_thread::sleep_for(50ms);
      return 0;
    };
  };

  mujoco_ros2_control_plugins::CameraPlugin camera_plugin;
  mujoco_ros2_control_plugins::VideoRecorderPlugin recorder_plugin;

  bool camera_init_ok = false;
  bool recorder_init_ok = false;
  std::thread t1(
      [&]() { camera_init_ok = camera_plugin.init(camera_node, camera_model, camera_data, make_glfw_fn("camera")); });
  std::thread t2([&]() {
    recorder_init_ok = recorder_plugin.init(recorder_node, recorder_model, recorder_data, make_glfw_fn("recorder"));
  });
  t1.join();
  t2.join();

  EXPECT_TRUE(camera_init_ok);
  EXPECT_TRUE(recorder_init_ok);

  ASSERT_EQ(enters.size(), 2u);
  const auto gap = enters[0].second < enters[1].second ? (enters[1].second - enters[0].second) :
                                                         (enters[0].second - enters[1].second);
  const auto gap_ms = std::chrono::duration_cast<std::chrono::milliseconds>(gap).count();
  EXPECT_GE(gap_ms, 40) << "CameraPlugin and VideoRecorderPlugin entered their glfw_init_fn critical "
                           "sections only "
                        << gap_ms << "ms apart; glfw_mutex() is not actually serializing them.";

  camera_plugin.cleanup();
  recorder_plugin.cleanup();

  mj_deleteData(camera_data);
  mj_deleteModel(camera_model);
  mj_deleteData(recorder_data);
  mj_deleteModel(recorder_model);

  std::filesystem::remove(camera_model_path);
  std::filesystem::remove(recorder_model_path);
  if (std::filesystem::exists(output_path))
  {
    std::filesystem::remove(output_path);
  }
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

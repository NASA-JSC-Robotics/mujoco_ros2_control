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

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>

#include <pluginlib/class_list_macros.hpp>

namespace mujoco_ros2_control_plugins
{

/**
 * @brief Plugin that records one MuJoCo camera to an MP4 file via an `ffmpeg` subprocess.
 *
 * Mirrors CameraPlugin's rendering architecture (dedicated thread, own GL context with a GLFW /
 * headless-EGL fallback, snapshot of mjData copied under a lock so rendering never touches the
 * live simulation). Instead of publishing ROS images, each rendered frame is streamed straight
 * to ffmpeg's stdin as it's captured, so memory use stays bounded regardless of run length. The
 * output file is only finalized (its container trailer written, making it playable) when the
 * plugin is cleaned up, which is what makes "one video file per sim run" hold even though the
 * encoding itself happens incrementally rather than all at the end.
 *
 * Plugin Parameters Structure
 * ---------------------------
 *
 * mujoco_video_recorder_plugin:
 *   type: "mujoco_ros2_control_plugins/VideoRecorderPlugin"
 *   camera_name: <name>              # required; must match a camera defined in the MJCF
 *   fps: 20.0                        # capture rate, in simulated seconds
 *   output_path: "mujoco_recording.mp4"
 *
 * Implementation notes
 * --------------------
 * Requires the `ffmpeg` binary on PATH at runtime (it is invoked as a subprocess, not linked).
 * init() fails if `camera_name` is missing/unknown, the camera's resolution is odd in either
 * dimension (libx264's yuv420p needs even dimensions), or ffmpeg cannot be started.
 * There is no per-episode splitting: a world reset (on_reset()) does not start a new file, the
 * whole plugin lifetime (process lifetime, in practice) is recorded into the one output file.
 */
class VideoRecorderPlugin : public MuJoCoROS2ControlPluginBase
{
public:
  /** Signature of the GLFW initializer; injectable for testing. */
  using GlfwInitFn = std::function<int()>;

  VideoRecorderPlugin() = default;
  ~VideoRecorderPlugin() override = default;

  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data) override;

  /**
   * @brief Overload of init() that takes an injectable GLFW initializer.
   *
   * Exists so tests can substitute a fake @p glfw_init_fn (e.g. one that always fails) to
   * exercise the EGL fallback / rendering-disabled paths without requiring a real display or
   * GL context. The public init() override simply forwards to this overload using the real
   * `glfwInit`.
   */
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data, GlfwInitFn glfw_init_fn);
  void update_write(const mjModel* model, mjData* data) override;
  void cleanup() override;

  /**
   * @brief Whether the rendering thread has successfully initialized its GL context and is
   * actively capturing frames.
   */
  bool is_rendering_available() const
  {
    return recording_active_.load();
  }

  /**
   * @brief Synchronously run a single capture/encode cycle in the calling thread.
   *
   * Mirrors what the rendering thread does on each pass. Intended for tests, where it lets a
   * frame capture be forced deterministically without waiting on the real fps-gated clock or
   * the asynchronous rendering thread.
   */
  void trigger_capture();

private:
  /**
   * @brief Stops the rendering thread and finalizes the ffmpeg process, call before shutdown.
   */
  void close();

  /**
   * @brief Spawns the ffmpeg subprocess that frames are streamed to.
   * @return true if ffmpeg started successfully.
   */
  bool start_ffmpeg();

  /**
   * @brief Initializes the rendering context and runs the capture loop until stopped.
   */
  void update_loop();

  /**
   * @brief Renders the current snapshot and writes the resulting frame to ffmpeg.
   */
  void capture_frame();

  bool init_egl_context();
  void cleanup_egl_context();

  rclcpp::Logger logger_{ rclcpp::get_logger("VideoRecorderPlugin") };
  rclcpp::Node::SharedPtr node_;

  const mjModel* mj_model_{ nullptr };
  mjData* mj_camera_data_{ nullptr };

  std::string camera_name_;
  std::string output_path_;
  double fps_{ 20.0 };
  rclcpp::Time last_capture_time_{ 0, 0, RCL_ROS_TIME };

  mjvCamera mjv_cam_;
  mjrRect viewport_{};
  uint32_t width_{ 0 };
  uint32_t height_{ 0 };

  // Rendering options, scene, and context used by the capture thread.
  mjvOption mjv_opt_;
  mjvScene mjv_scn_;
  mjrContext mjr_con_;

  std::vector<uint8_t> read_buffer_;   // raw GL readback (OpenGL's bottom-left origin)
  std::vector<uint8_t> frame_buffer_;  // row-flipped frame, ready to write to ffmpeg

  FILE* ffmpeg_pipe_{ nullptr };

  // Capture thread and objects for syncing with update_write().
  std::thread rendering_thread_;
  std::atomic_bool recording_active_{ false };
  std::atomic_bool stop_requested_{ false };
  std::mutex data_mutex_;
  std::condition_variable data_cv_;
  bool new_data_{ false };

  // EGL context for headless rendering (used when GLFW is unavailable)
  EGLDisplay egl_display_{ EGL_NO_DISPLAY };
  EGLContext egl_context_{ EGL_NO_CONTEXT };
  EGLSurface egl_surface_{ EGL_NO_SURFACE };
  bool use_egl_{ false };
};

}  // namespace mujoco_ros2_control_plugins

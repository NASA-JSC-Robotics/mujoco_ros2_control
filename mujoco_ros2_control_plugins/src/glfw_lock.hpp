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

#include <mutex>

namespace mujoco_ros2_control_plugins
{

/**
 * @brief Mutex guarding GLFW calls shared by every plugin that creates its own offscreen GLFW
 * window on a dedicated thread (CameraPlugin, VideoRecorderPlugin, ...).
 *
 * glfwInit/glfwWindowHint/glfwCreateWindow/glfwDestroyWindow are documented by GLFW as callable
 * only from the main thread; on Linux this is enforced by the X11 backend installing a temporary
 * error handler in a single global slot, which asserts if a second thread tries to do the same
 * concurrently (`_glfwGrabErrorHandlerX11` abort). A single GLFW-using background thread mostly
 * gets away with ignoring this, but two or more racing at startup reliably crash the process.
 * Every plugin's GLFW init/window-create/window-destroy call sites must hold this lock.
 */
inline std::mutex& glfw_mutex()
{
  static std::mutex m;
  return m;
}

}  // namespace mujoco_ros2_control_plugins

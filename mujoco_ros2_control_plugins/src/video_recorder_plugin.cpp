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

#include "video_recorder_plugin.hpp"

#include <sys/wait.h>
#include <cerrno>
#include <cstring>
#include <sstream>

#include "glfw_lock.hpp"

namespace mujoco_ros2_control_plugins
{

namespace
{
// Wraps a string in single quotes for safe use in a shell command, escaping any embedded
// single quotes. output_path_ comes from a YAML/launch parameter, not untrusted user input, but
// it still ends up interpolated into a popen() shell command, so it gets quoted defensively.
std::string shell_quote(const std::string& s)
{
  std::string out = "'";
  for (char c : s)
  {
    if (c == '\'')
    {
      out += "'\\''";
    }
    else
    {
      out += c;
    }
  }
  out += "'";
  return out;
}
}  // namespace

bool VideoRecorderPlugin::init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data)
{
  // by default use `glfwInit` to check if the GLFW is initialized.
  return this->init(node, model, data, glfwInit);
}

bool VideoRecorderPlugin::init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/,
                               GlfwInitFn glfw_init_fn)
{
  node_ = node;
  mj_model_ = model;
  logger_ = node_->get_logger().get_child(node->get_sub_namespace());

  const std::string param_prefix = "mujoco_plugins." + node_->get_sub_namespace() + ".";

  if (!node_->has_parameter(param_prefix + "camera_name"))
  {
    node_->declare_parameter(param_prefix + "camera_name", std::string(""));
  }
  camera_name_ = node_->get_parameter(param_prefix + "camera_name").as_string();
  if (camera_name_.empty())
  {
    RCLCPP_ERROR(logger_, "VideoRecorderPlugin requires a non-empty 'camera_name' parameter.");
    return false;
  }

  const int cam_id = mj_name2id(mj_model_, mjOBJ_CAMERA, camera_name_.c_str());
  if (cam_id < 0)
  {
    RCLCPP_ERROR(logger_, "Camera '%s' not found in the model.", camera_name_.c_str());
    return false;
  }

  if (!node_->has_parameter(param_prefix + "fps"))
  {
    node_->declare_parameter(param_prefix + "fps", 20.0);
  }
  fps_ = node_->get_parameter(param_prefix + "fps").as_double();
  if (fps_ <= 0.0)
  {
    RCLCPP_ERROR(logger_, "VideoRecorderPlugin 'fps' must be positive, got %f.", fps_);
    return false;
  }

  if (!node_->has_parameter(param_prefix + "output_path"))
  {
    node_->declare_parameter(param_prefix + "output_path", std::string("mujoco_recording.mp4"));
  }
  output_path_ = node_->get_parameter(param_prefix + "output_path").as_string();

  const int* cam_resolution = mj_model_->cam_resolution + 2 * cam_id;
  width_ = static_cast<uint32_t>(cam_resolution[0]);
  height_ = static_cast<uint32_t>(cam_resolution[1]);
  if (width_ % 2 != 0 || height_ % 2 != 0)
  {
    // shortcut: libx264's yuv420p output needs even dimensions; odd MJCF camera resolutions
    // aren't padded/cropped to fit. Bump the resolution in the MJCF if this ever triggers.
    RCLCPP_ERROR(logger_, "Camera '%s' resolution %ux%u must be even in both dimensions for video encoding.",
                 camera_name_.c_str(), width_, height_);
    return false;
  }

  mjv_defaultCamera(&mjv_cam_);
  mjv_cam_.type = mjCAMERA_FIXED;
  mjv_cam_.fixedcamid = cam_id;
  viewport_ = { 0, 0, static_cast<int>(width_), static_cast<int>(height_) };

  read_buffer_.resize(static_cast<size_t>(width_) * height_ * 3);
  frame_buffer_.resize(static_cast<size_t>(width_) * height_ * 3);

  if (!start_ffmpeg())
  {
    return false;
  }

  RCLCPP_INFO(logger_, "Recording camera '%s' (%ux%u @ %.2f fps) to '%s'", camera_name_.c_str(), width_, height_, fps_,
              output_path_.c_str());

  // Start the rendering thread process.
  // Try GLFW first, fall back to EGL for headless environments.
  // glfwInit() is documented main-thread-only; lock so it can't race another plugin's GLFW calls
  // (e.g. CameraPlugin's own rendering thread doing the same at the same time).
  {
    std::lock_guard<std::mutex> glfw_lock(glfw_mutex());
    if (glfw_init_fn())
    {
      use_egl_ = false;
    }
    else
    {
      RCLCPP_WARN(logger_, "Failed to initialize GLFW. Attempting EGL for headless rendering.");
      use_egl_ = true;
    }
  }
  rendering_thread_ = std::thread(&VideoRecorderPlugin::update_loop, this);
  return true;
}

bool VideoRecorderPlugin::start_ffmpeg()
{
  std::ostringstream cmd;
  // `ros2 launch` shutdown (and a terminal Ctrl+C) delivers SIGINT/SIGTERM to the whole process
  // group, which includes this popen()'d child -- without the trap, ffmpeg is killed by that
  // signal instead of by our own graceful shutdown (closing its stdin in close()), leaving the
  // output file unfinalized. Ignored signals stay ignored across exec() per POSIX, so the trap
  // prevents that outright kill. ffmpeg re-installs its own SIGINT/SIGTERM handler once it starts
  // running, so it still notices the signal and reports a non-zero exit (commonly 255) -- but it
  // keeps consuming and encoding every frame written after the signal and finalizes a complete
  // file regardless (verified manually: a real ffmpeg process fed frames before and after a
  // process-group SIGINT produced every frame in the final file). There's no automated regression
  // test for this: it needs sending a real signal to the whole process group, which would also
  // hit whatever's running the test binary itself (shell, ctest, ...), not just the code under
  // test. Closing the pipe (EOF) is what actually ends it.
  cmd << "trap '' INT TERM; exec ffmpeg -y -loglevel error -f rawvideo -pixel_format rgb24"
      << " -video_size " << width_ << "x" << height_ << " -framerate " << fps_
      << " -i - -pix_fmt yuv420p -preset ultrafast " << shell_quote(output_path_);

  ffmpeg_pipe_ = popen(cmd.str().c_str(), "w");
  if (!ffmpeg_pipe_)
  {
    RCLCPP_ERROR(logger_, "Failed to start ffmpeg (command: %s)", cmd.str().c_str());
    return false;
  }
  return true;
}

void VideoRecorderPlugin::update_write(const mjModel* /*model*/, mjData* data)
{
  if (!recording_active_)
  {
    return;
  }

  // Capture on a fixed-rate clock, serviced here on the control thread because this is the
  // only place we can safely snapshot the live mjData without racing the simulation.
  const auto now = node_->get_clock()->now();
  if ((now - last_capture_time_).seconds() < (1.0 / fps_))
  {
    return;
  }
  last_capture_time_ = now;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    mjv_copyData(mj_camera_data_, mj_model_, data);
    new_data_ = true;
  }
  data_cv_.notify_one();
}

void VideoRecorderPlugin::trigger_capture()
{
  capture_frame();
}

void VideoRecorderPlugin::cleanup()
{
  close();
}

void VideoRecorderPlugin::close()
{
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    stop_requested_ = true;
  }
  data_cv_.notify_one();
  if (rendering_thread_.joinable())
  {
    rendering_thread_.join();
  }

  if (ffmpeg_pipe_)
  {
    // Closes ffmpeg's stdin (EOF) and blocks until it finishes encoding and finalizes the
    // output file's container (e.g. writes the mp4 moov atom), making it playable.
    const int status = pclose(ffmpeg_pipe_);
    ffmpeg_pipe_ = nullptr;
    // pclose() returns a raw wait() status, not a plain exit code -- it must be decoded with
    // the WIF*/W*STATUS macros, not printed directly (a bare "2" is WTERMSIG(status) for
    // SIGINT, not exit code 2).
    if (status < 0)
    {
      RCLCPP_ERROR(logger_, "pclose() failed while finalizing '%s': %s", output_path_.c_str(), strerror(errno));
    }
    else if (WIFSIGNALED(status))
    {
      RCLCPP_ERROR(logger_, "ffmpeg was killed by signal %d while finalizing '%s'; the file may be incomplete.",
                   WTERMSIG(status), output_path_.c_str());
    }
    else if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
    {
      // Exit code 255 commonly just means ffmpeg's own handler saw a SIGINT/SIGTERM reach it
      // (see start_ffmpeg()) -- it still finishes encoding everything written before the pipe
      // was closed, so this isn't necessarily data loss, but it's worth a human checking the file.
      RCLCPP_ERROR(logger_,
                   "ffmpeg exited with status %d while finalizing '%s'; verify the file, though a "
                   "clean shutdown can still produce this (e.g. status 255 if it saw an interrupt signal).",
                   WIFEXITED(status) ? WEXITSTATUS(status) : status, output_path_.c_str());
    }
    else
    {
      RCLCPP_INFO(logger_, "Saved recording to '%s'", output_path_.c_str());
    }
  }
}

bool VideoRecorderPlugin::init_egl_context()
{
  egl_display_ = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, NULL);

  EGLint major, minor;
  if (!eglInitialize(egl_display_, &major, &minor))
  {
    RCLCPP_ERROR(logger_, "EGL: Failed to initialize (error: 0x%x)", eglGetError());
    return false;
  }
  RCLCPP_INFO(logger_, "EGL: Initialized version %d.%d", major, minor);

  const EGLint config_attribs[] = { EGL_SURFACE_TYPE,
                                    EGL_PBUFFER_BIT,
                                    EGL_RED_SIZE,
                                    8,
                                    EGL_GREEN_SIZE,
                                    8,
                                    EGL_BLUE_SIZE,
                                    8,
                                    EGL_ALPHA_SIZE,
                                    8,
                                    EGL_DEPTH_SIZE,
                                    24,
                                    EGL_RENDERABLE_TYPE,
                                    EGL_OPENGL_BIT,
                                    EGL_NONE };

  EGLConfig egl_config;
  EGLint num_configs;
  if (!eglChooseConfig(egl_display_, config_attribs, &egl_config, 1, &num_configs) || num_configs == 0)
  {
    RCLCPP_ERROR(logger_, "EGL: Failed to choose config (error: 0x%x)", eglGetError());
    eglTerminate(egl_display_);
    egl_display_ = EGL_NO_DISPLAY;
    return false;
  }

  if (!eglBindAPI(EGL_OPENGL_API))
  {
    RCLCPP_ERROR(logger_, "EGL: Failed to bind OpenGL API (error: 0x%x)", eglGetError());
    eglTerminate(egl_display_);
    egl_display_ = EGL_NO_DISPLAY;
    return false;
  }

  egl_context_ = eglCreateContext(egl_display_, egl_config, EGL_NO_CONTEXT, nullptr);
  if (egl_context_ == EGL_NO_CONTEXT)
  {
    RCLCPP_ERROR(logger_, "EGL: Failed to create context (error: 0x%x)", eglGetError());
    eglTerminate(egl_display_);
    egl_display_ = EGL_NO_DISPLAY;
    return false;
  }

  const EGLint pbuffer_attribs[] = { EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE };
  egl_surface_ = eglCreatePbufferSurface(egl_display_, egl_config, pbuffer_attribs);
  if (egl_surface_ == EGL_NO_SURFACE)
  {
    RCLCPP_ERROR(logger_, "EGL: Failed to create PBuffer surface (error: 0x%x)", eglGetError());
    eglDestroyContext(egl_display_, egl_context_);
    eglTerminate(egl_display_);
    egl_context_ = EGL_NO_CONTEXT;
    egl_display_ = EGL_NO_DISPLAY;
    return false;
  }

  if (!eglMakeCurrent(egl_display_, egl_surface_, egl_surface_, egl_context_))
  {
    RCLCPP_ERROR(logger_, "EGL: Failed to make context current (error: 0x%x)", eglGetError());
    cleanup_egl_context();
    return false;
  }

  RCLCPP_INFO(logger_, "EGL: Successfully initialized headless OpenGL context");
  return true;
}

void VideoRecorderPlugin::cleanup_egl_context()
{
  if (egl_display_ != EGL_NO_DISPLAY)
  {
    eglMakeCurrent(egl_display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    if (egl_surface_ != EGL_NO_SURFACE)
    {
      eglDestroySurface(egl_display_, egl_surface_);
      egl_surface_ = EGL_NO_SURFACE;
    }
    if (egl_context_ != EGL_NO_CONTEXT)
    {
      eglDestroyContext(egl_display_, egl_context_);
      egl_context_ = EGL_NO_CONTEXT;
    }
    eglTerminate(egl_display_);
    egl_display_ = EGL_NO_DISPLAY;
  }
}

void VideoRecorderPlugin::update_loop()
{
  GLFWwindow* window = nullptr;

  if (use_egl_)
  {
    if (!init_egl_context())
    {
      RCLCPP_ERROR(logger_, "Failed to initialize EGL context. Disabling video recording.");
      recording_active_ = false;
      return;
    }
  }
  else
  {
    // glfwWindowHint/glfwCreateWindow are documented main-thread-only; on Linux the X11 backend
    // races on a single global error-handler slot if two threads call them concurrently, so this
    // must be locked against every other plugin's GLFW window creation/destruction.
    {
      std::lock_guard<std::mutex> glfw_lock(glfw_mutex());
      glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
      window = glfwCreateWindow(1, 1, "", NULL, NULL);
    }
    if (!window)
    {
      RCLCPP_ERROR(logger_, "Failed to create GLFW window. Disabling video recording.");
      recording_active_ = false;
      return;
    }
    glfwMakeContextCurrent(window);
  }

  const char* backend = use_egl_ ? "EGL" : "GLFW";
  RCLCPP_INFO(logger_, "Initializing rendering for video recording (using %s)", backend);

  mjv_defaultOption(&mjv_opt_);
  mjv_defaultScene(&mjv_scn_);
  mjr_defaultContext(&mjr_con_);

  // Turn rangefinder rendering off so we don't get rays in the recording.
  mjv_opt_.flags[mjtVisFlag::mjVIS_RANGEFINDER] = 0;
  // Turn off site rendering so the recording looks like a realistic scene.
  for (int i = 0; i < mjNGROUP; i++)
  {
    mjv_opt_.sitegroup[i] = 0;
  }

  mj_camera_data_ = mj_makeData(mj_model_);

  mjv_makeScene(mj_model_, &mjv_scn_, 2000);
  mjr_makeContext(mj_model_, &mjr_con_, mjFONTSCALE_150);
  mjr_resizeOffscreen(static_cast<int>(width_), static_cast<int>(height_), &mjr_con_);

  // Only start capturing once all data has been initialized, and do it until told to stop.
  // Set under the lock so a shutdown requested during the (possibly slow) initialization above
  // is observed here rather than being clobbered.
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    recording_active_ = !stop_requested_;
  }

  while (rclcpp::ok() && !stop_requested_)
  {
    std::unique_lock<std::mutex> lock(data_mutex_);
    data_cv_.wait(lock, [this] { return new_data_ || stop_requested_; });

    if (stop_requested_)
    {
      break;
    }
    new_data_ = false;
    lock.unlock();

    capture_frame();
  }
  recording_active_ = false;

  mjv_freeScene(&mjv_scn_);
  mjr_freeContext(&mjr_con_);
  mj_deleteData(mj_camera_data_);

  if (use_egl_)
  {
    cleanup_egl_context();
  }
  else if (window)
  {
    std::lock_guard<std::mutex> glfw_lock(glfw_mutex());
    glfwDestroyWindow(window);
  }
}

void VideoRecorderPlugin::capture_frame()
{
  mjr_setBuffer(mjFB_OFFSCREEN, &mjr_con_);
  mjv_updateScene(mj_model_, mj_camera_data_, &mjv_opt_, NULL, &mjv_cam_, mjCAT_ALL, &mjv_scn_);
  mjr_render(viewport_, &mjv_scn_, &mjr_con_);
  // Depth isn't needed for video, so pass nullptr: mjr_readPixels skips reading a buffer whose
  // pointer is NULL, saving a GPU readback we'd otherwise discard.
  mjr_readPixels(read_buffer_.data(), nullptr, viewport_, &mjr_con_);

  // OpenGL's coordinate system's origin is in the bottom left, so we invert the image row-by-row.
  const auto row_size = width_ * 3;
  for (uint32_t h = 0; h < height_; ++h)
  {
    const auto src_idx = h * row_size;
    const auto dest_idx = (height_ - 1 - h) * row_size;
    std::memcpy(&frame_buffer_[dest_idx], &read_buffer_[src_idx], row_size);
  }

  if (ffmpeg_pipe_)
  {
    const auto written = std::fwrite(frame_buffer_.data(), 1, frame_buffer_.size(), ffmpeg_pipe_);
    if (written != frame_buffer_.size())
    {
      RCLCPP_ERROR(logger_, "Failed writing frame to ffmpeg (wrote %zu of %zu bytes); stopping recording.", written,
                   frame_buffer_.size());
      stop_requested_ = true;
    }
  }
}

}  // namespace mujoco_ros2_control_plugins

// Export the plugin
PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control_plugins::VideoRecorderPlugin,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)

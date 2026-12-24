/*******************************************************************************
 * Copyright (c) 2023 Orbbec 3D Technology, Inc
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *******************************************************************************/

#include "orbbec_camera/ob_camera_node.h"
#include "libobsensor/hpp/Utils.hpp"
#include <ros/master.h>
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <fstream>
#include <vector>
#include <xmlrpcpp/XmlRpcValue.h>
#if defined(USE_RK_HW_DECODER)
#include "orbbec_camera/rk_mpp_decoder.h"
#elif defined(USE_NV_HW_DECODER)
#include "orbbec_camera/jetson_nv_decoder.h"
#endif
#include <malloc.h>
#include <fstream>
namespace orbbec_camera {
namespace {
std::string toLowerCopy(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value;
}

std::string trimParameterValue(const std::string& value) {
  auto begin = value.begin();
  while (begin != value.end() && std::isspace(static_cast<unsigned char>(*begin))) {
    ++begin;
  }
  auto end = value.end();
  while (end != begin && std::isspace(static_cast<unsigned char>(*(end - 1)))) {
    --end;
  }
  return std::string(begin, end);
}

bool parseDispOutliersSearchModeParameter(const std::string& raw_value, int& search_mode) {
  const auto value = trimParameterValue(raw_value);
  const auto lower_value = toLowerCopy(value);
  if (lower_value.empty()) {
    search_mode = -1;
    return true;
  }
  if (lower_value == "full") {
    search_mode = 0;
    return true;
  }
  if (lower_value == "offset_80") {
    search_mode = 1;
    return true;
  }
  return false;
}

int getDispOutliersSearchModeParameter(ros::NodeHandle& nh_private, const std::string& param_name) {
  XmlRpc::XmlRpcValue raw_value;
  if (!nh_private.getParam(param_name, raw_value)) {
    return -1;
  }

  int search_mode = -1;
  if (raw_value.getType() == XmlRpc::XmlRpcValue::TypeString) {
    if (parseDispOutliersSearchModeParameter(static_cast<std::string>(raw_value), search_mode)) {
      return search_mode;
    }
  }

  ROS_WARN_STREAM("Invalid " << param_name
                             << " value. Expected FULL, OFFSET_80, or empty; using empty");
  return -1;
}

std::string formatParameterValue(const std::string& value) {
  return value.empty() ? std::string("\"\"") : "'" + value + "'";
}

std::string formatValidParameterValues(const std::vector<std::string>& valid_values) {
  std::stringstream ss;
  for (size_t i = 0; i < valid_values.size(); ++i) {
    if (i != 0) {
      ss << ", ";
    }
    ss << formatParameterValue(valid_values[i]);
  }
  return ss.str();
}

std::string normalizeClosedSetParameterValue(const std::string& param_name,
                                             const std::string& value,
                                             const std::vector<std::string>& valid_values,
                                             const std::string& default_value) {
  const auto lower_value = toLowerCopy(value);
  for (const auto& valid_value : valid_values) {
    if (lower_value == toLowerCopy(valid_value)) {
      return valid_value;
    }
  }

  ROS_ERROR_STREAM("Invalid parameter "
                   << param_name << " " << formatParameterValue(value)
                   << ". Valid values: " << formatValidParameterValues(valid_values)
                   << ". Skip setting and use " << formatParameterValue(default_value) << ".");
  return default_value;
}

int64_t getSystemNowUs() {
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

int64_t getSteadyNowUs() {
  return std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
}  // namespace

OBCameraNode::OBCameraNode(ros::NodeHandle& nh, ros::NodeHandle& nh_private,
                           std::shared_ptr<ob::Device> device, bool is_playback_device)
    : nh_(nh),
      nh_private_(nh_private),
      device_(std::move(device)),
      device_info_(device_->getDeviceInfo()),
      rgb_buffer_(nullptr),
      rgb_buffer_left_(nullptr),
      rgb_buffer_right_(nullptr),
      rgb_is_decoded_(false),
      rgb_left_is_decoded_(false),
      rgb_right_is_decoded_(false),
      is_running_(false),
      is_initialized_(false),
      is_playback_device_(is_playback_device) {
  // Initialize global image_transport (persistent across node recreations)
  initializeGlobalImageTransport();
  init();
  callback_context_->attach(this);
  try {
    // Cached publishers keep existing subscribers across reconnects, so ROS
    // need not emit another connect callback for them.
    callback_context_->invoke([](OBCameraNode& node) { node.restoreSubscriberStreams(); });
  } catch (...) {
    clean();
    throw;
  }
}

void OBCameraNode::init() {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  CHECK_NOTNULL(device_.get());
  is_running_ = true;
  setupConfig();
  getParameters();
  loadConfigJson();
  syncConfigJsonApplicationConfig();
  setupDevices();
  setupDepthPostProcessFilter();
  setupColorPostProcessFilter();
  setupRightIrPostProcessFilter();
  setupLeftIrPostProcessFilter();
  setupIrPostProcessFilter();
  syncConfigJsonDeviceSettings();
  syncConfigJsonFilterSettings(depth_filter_list_, "depth");
  syncConfigJsonFilterSettings(color_filter_list_, "color");
  syncConfigJsonFilterSettings(left_ir_filter_list_, "left_ir");
  syncConfigJsonFilterSettings(right_ir_filter_list_, "right_ir");
  setupUndistortionFilters();
  selectBaseStream();
  setupProfiles();
  validateFrameAggregation(enable_stream_);
  setupFrameTimestampCsvLogger();
  if (enable_enhanced_depth_.load()) {
    std::string message;
    ROS_INFO_STREAM("Pre-creating enhanced depth filter");
    if (!ensureEnhancedDepthFilter(message)) {
      throw StreamConfigurationError(message);
    }
    ROS_INFO_STREAM("Enhanced depth filter pre-created");
  }
  setupCameraInfo();
  setupTopics();
  setupCameraCtrlServices();
  setupFrameCallback();
  readDefaultExposure();
  readDefaultGain();
  readDefaultWhiteBalance();
  setupImageBuffers();
  exportConfigJsonIfRequested();
  if (diagnostics_frequency_ > 0.0 && !is_playback_device_) {
    // Ensure we don't create multiple diagnostic threads
    if (diagnostics_thread_ && diagnostics_thread_->joinable()) {
      diagnostics_thread_->join();
    }
    diagnostics_thread_ = std::make_shared<std::thread>([this]() { setupDiagnosticUpdater(); });
  }
  is_initialized_ = true;
}

bool OBCameraNode::isInitialized() const { return is_initialized_; }

void OBCameraNode::restartPlaybackStreams() {
  if (!is_playback_device_ || !is_initialized_ || !is_running_.load()) {
    return;
  }
  try {
    stopStreams();
    startStreams();
    if (enable_sync_output_accel_gyro_) {
      stopIMU();
      startIMUSyncStream();
    } else {
      for (const auto& stream_index : HID_STREAMS) {
        if (enable_stream_[stream_index]) {
          stopIMU(stream_index);
          startIMU(stream_index);
        }
      }
    }
  } catch (const ob::Error& e) {
    ROS_WARN_STREAM(
        "Failed to restart playback streams: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_WARN_STREAM("Failed to restart playback streams: " << e.what());
  } catch (...) {
    ROS_WARN_STREAM("Failed to restart playback streams");
  }
}

void OBCameraNode::rebootDevice() {
  ROS_INFO("Do cleanup before rebooting device");
  malloc_trim(0);
  clean();
  malloc_trim(0);
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  ROS_INFO("Reboot device");
  if (device_) {
    device_->reboot();
  }
  malloc_trim(0);
  ROS_INFO("Reboot device DONE");
}

void OBCameraNode::clean() {
  // Drain callbacks before taking device_lock_: callbacks take this lock too.
  callback_context_->detach();
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);

  if (is_cleaned_) {
    ROS_DEBUG_STREAM("OBCameraNode::clean() already called, skipping...");
    return;
  }
  is_cleaned_ = true;

  ROS_DEBUG_STREAM("OBCameraNode::clean() start");
  is_running_ = false;
  {
    std::lock_guard<std::mutex> lk(frame_info_logged_mutex_);
    frame_info_logged_.clear();
  }
  if (lrm_obstacle_distance_timer_.isValid()) {
    lrm_obstacle_distance_timer_.stop();
  }
  if (software_trigger_timer_.isValid()) {
    software_trigger_timer_.stop();
  }
  if (sync_host_time_timer_.isValid()) {
    sync_host_time_timer_.stop();
  }
  ROS_DEBUG_STREAM("OBCameraNode::clean() stop tf thread");
  if (tf_thread_ && tf_thread_->joinable()) {
    tf_thread_->join();
  }

  stopColorFrameThreads();

  // Clear any remaining frames in the queue to prevent memory leaks
  {
    std::unique_lock<std::mutex> lock(colorFrameMtx_);
    while (!colorFrameQueue_.empty()) {
      colorFrameQueue_.pop();
    }
    std::unique_lock<std::mutex> left_lock(leftColorFrameMtx_);
    while (!leftColorFrameQueue_.empty()) {
      leftColorFrameQueue_.pop();
    }
    std::unique_lock<std::mutex> right_lock(rightColorFrameMtx_);
    while (!rightColorFrameQueue_.empty()) {
      rightColorFrameQueue_.pop();
    }
  }
  if (diagnostics_thread_ && diagnostics_thread_->joinable()) {
    diagnostics_thread_->join();
  }

  ROS_DEBUG_STREAM("OBCameraNode::clean() stop stream");
  stopIMU();
  stopStreams();
  ROS_DEBUG_STREAM("OBCameraNode::clean() delete rgb_buffer");
  if (rgb_buffer_) {
    delete[] rgb_buffer_;
    rgb_buffer_ = nullptr;
    rgb_buffer_size_ = 0;
  }
  if (rgb_buffer_left_) {
    delete[] rgb_buffer_left_;
    rgb_buffer_left_ = nullptr;
    rgb_buffer_left_size_ = 0;
  }
  if (rgb_buffer_right_) {
    delete[] rgb_buffer_right_;
    rgb_buffer_right_ = nullptr;
    rgb_buffer_right_size_ = 0;
  }

  // Don't clear global publisher cache here - let it persist across node recreations
  // Global resources will only be cleaned up when the driver process terminates

  if (color_camera_info_manager_) {
    color_camera_info_manager_.reset();
  }
  if (ir_camera_info_manager_) {
    ir_camera_info_manager_.reset();
  }
  if (timestamp_csv_logger_) {
    timestamp_csv_logger_->shutdown();
    timestamp_csv_logger_.reset();
  }
  {
    std::lock_guard<std::mutex> status_lock(stream_status_mutex_);
    stream_status_trackers_.clear();
    image_transport_subscriber_counts_.clear();
  }

  ROS_DEBUG_STREAM("OBCameraNode::clean() end (global image_transport persists)");
}

OBCameraNode::~OBCameraNode() noexcept { clean(); }

void OBCameraNode::clearColorFrameQueues() {
  {
    std::lock_guard<std::mutex> lock(colorFrameMtx_);
    ColorFrameQueue empty;
    std::swap(colorFrameQueue_, empty);
  }
  {
    std::lock_guard<std::mutex> lock(leftColorFrameMtx_);
    ColorFrameQueue empty;
    std::swap(leftColorFrameQueue_, empty);
  }
  {
    std::lock_guard<std::mutex> lock(rightColorFrameMtx_);
    ColorFrameQueue empty;
    std::swap(rightColorFrameQueue_, empty);
  }
  rgb_is_decoded_ = false;
  rgb_left_is_decoded_ = false;
  rgb_right_is_decoded_ = false;
}

void OBCameraNode::enqueueColorFrame(ColorFrameQueue& queue, std::mutex& mutex,
                                     std::condition_variable& condition_variable,
                                     ColorQueueStats& stats, int capacity_frames,
                                     const std::shared_ptr<ob::FrameSet>& frame_set,
                                     const char* queue_name) {
  uint64_t overflow_count = 0;
  {
    std::lock_guard<std::mutex> lock(mutex);
    const auto now = std::chrono::steady_clock::now();
    if (queue.size() >= static_cast<size_t>(capacity_frames)) {
      const auto oldest_age =
          std::chrono::duration<double, std::milli>(now - queue.front().enqueue_time).count();
      stats.max_queue_wait_ms = std::max(stats.max_queue_wait_ms, oldest_age);
      queue.pop();
      overflow_count = ++stats.overflow_count;
    }
    queue.push(QueuedColorFrame{frame_set, now});
    stats.max_queue_size = std::max(stats.max_queue_size, queue.size());
  }
  condition_variable.notify_one();
  if (overflow_count == 1 || (overflow_count > 0 && overflow_count % 100 == 0)) {
    ROS_WARN_STREAM("Color frame queue overflow: queue=" << queue_name
                                                         << " count=" << overflow_count
                                                         << " capacity_frames=" << capacity_frames);
  }
}

OBCameraNode::ColorQueueStatsSnapshot OBCameraNode::getColorQueueStats(ColorFrameQueue& queue,
                                                                       std::mutex& mutex,
                                                                       ColorQueueStats& stats,
                                                                       int capacity_frames,
                                                                       bool reset) {
  std::lock_guard<std::mutex> lock(mutex);
  const auto oldest_queue_wait_ms =
      queue.empty() ? 0.0
                    : std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                                queue.front().enqueue_time)
                          .count();
  stats.max_queue_wait_ms = std::max(stats.max_queue_wait_ms, oldest_queue_wait_ms);
  const ColorQueueStatsSnapshot snapshot{capacity_frames,      queue.size(),
                                         stats.max_queue_size, stats.overflow_count,
                                         oldest_queue_wait_ms, stats.max_queue_wait_ms};
  if (reset) {
    stats.max_queue_size = queue.size();
    stats.overflow_count = 0;
    stats.max_queue_wait_ms = oldest_queue_wait_ms;
  }
  return snapshot;
}

void OBCameraNode::startColorFrameThreads() {
  if (!colorFrameThread_ && enable_stream_[COLOR]) {
    ROS_DEBUG_STREAM("Create color frame read thread.");
    colorFrameThread_ = std::make_shared<std::thread>([this]() { onNewColorFrameCallback(); });
  }
  if (!leftColorFrameThread_ && enable_stream_[COLOR_LEFT]) {
    ROS_DEBUG_STREAM("Create left color frame read thread.");
    leftColorFrameThread_ =
        std::make_shared<std::thread>([this]() { onNewLeftColorFrameCallback(); });
  }
  if (!rightColorFrameThread_ && enable_stream_[COLOR_RIGHT]) {
    ROS_DEBUG_STREAM("Create right color frame read thread.");
    rightColorFrameThread_ =
        std::make_shared<std::thread>([this]() { onNewRightColorFrameCallback(); });
  }
}

void OBCameraNode::stopColorFrameThreads() {
  if (!colorFrameThread_ && !leftColorFrameThread_ && !rightColorFrameThread_) {
    return;
  }

  {
    // Pair the stop predicate with the waiters' mutexes. An atomic store plus
    // notify alone can be lost between a predicate check and entering wait().
    std::scoped_lock lock(colorFrameMtx_, leftColorFrameMtx_, rightColorFrameMtx_);
    stop_color_frame_threads_.store(true);
  }
  colorFrameCV_.notify_all();
  leftColorFrameCV_.notify_all();
  rightColorFrameCV_.notify_all();

  if (colorFrameThread_ && colorFrameThread_->joinable()) {
    colorFrameThread_->join();
  }
  if (leftColorFrameThread_ && leftColorFrameThread_->joinable()) {
    leftColorFrameThread_->join();
  }
  if (rightColorFrameThread_ && rightColorFrameThread_->joinable()) {
    rightColorFrameThread_->join();
  }

  colorFrameThread_.reset();
  leftColorFrameThread_.reset();
  rightColorFrameThread_.reset();
  stop_color_frame_threads_.store(false);
}

void OBCameraNode::setupImageBuffers() {
  mjpeg_decoder_.reset();
  jpeg_decoder_left_.reset();
  jpeg_decoder_right_.reset();

#if defined(USE_RK_HW_DECODER)
  if (enable_stream_[COLOR]) {
    mjpeg_decoder_ = std::make_shared<RKMjpegDecoder>(width_[COLOR], height_[COLOR]);
  }
  if (enable_stream_[COLOR_LEFT]) {
    jpeg_decoder_left_ = std::make_shared<RKMjpegDecoder>(width_[COLOR_LEFT], height_[COLOR_LEFT]);
  }
  if (enable_stream_[COLOR_RIGHT]) {
    jpeg_decoder_right_ =
        std::make_shared<RKMjpegDecoder>(width_[COLOR_RIGHT], height_[COLOR_RIGHT]);
  }
#elif defined(USE_NV_HW_DECODER)
  if (enable_stream_[COLOR]) {
    mjpeg_decoder_ = std::make_shared<JetsonNvJPEGDecoder>(width_[COLOR], height_[COLOR]);
  }
  if (enable_stream_[COLOR_LEFT]) {
    jpeg_decoder_left_ =
        std::make_shared<JetsonNvJPEGDecoder>(width_[COLOR_LEFT], height_[COLOR_LEFT]);
  }
  if (enable_stream_[COLOR_RIGHT]) {
    jpeg_decoder_right_ =
        std::make_shared<JetsonNvJPEGDecoder>(width_[COLOR_RIGHT], height_[COLOR_RIGHT]);
  }
#endif
  delete[] rgb_buffer_;
  rgb_buffer_ = nullptr;
  rgb_buffer_size_ = 0;
  delete[] rgb_buffer_left_;
  rgb_buffer_left_ = nullptr;
  rgb_buffer_left_size_ = 0;
  delete[] rgb_buffer_right_;
  rgb_buffer_right_ = nullptr;
  rgb_buffer_right_size_ = 0;

  if (enable_stream_[COLOR]) {
    CHECK(width_[COLOR] > 0 && height_[COLOR] > 0);
    rgb_buffer_size_ = static_cast<size_t>(width_[COLOR]) * height_[COLOR] * 4;
    rgb_buffer_ = new uint8_t[rgb_buffer_size_];
  }
  if (enable_stream_[COLOR_LEFT]) {
    CHECK(width_[COLOR_LEFT] > 0 && height_[COLOR_LEFT] > 0);
    rgb_buffer_left_size_ = static_cast<size_t>(width_[COLOR_LEFT]) * height_[COLOR_LEFT] * 4;
    rgb_buffer_left_ = new uint8_t[rgb_buffer_left_size_];
  }
  if (enable_stream_[COLOR_RIGHT]) {
    CHECK(width_[COLOR_RIGHT] > 0 && height_[COLOR_RIGHT] > 0);
    rgb_buffer_right_size_ = static_cast<size_t>(width_[COLOR_RIGHT]) * height_[COLOR_RIGHT] * 4;
    rgb_buffer_right_ = new uint8_t[rgb_buffer_right_size_];
  }
  if (enable_colored_point_cloud_ && enable_stream_[COLOR] && enable_stream_[DEPTH]) {
    CHECK(width_[COLOR] > 0 && height_[COLOR] > 0);
    rgb_point_cloud_buffer_size_ = width_[COLOR] * height_[COLOR] * sizeof(OBColorPoint);
    xy_table_data_size_ = width_[COLOR] * height_[COLOR] * 2;
  }
  rgb_is_decoded_ = false;
  rgb_left_is_decoded_ = false;
  rgb_right_is_decoded_ = false;
}

void OBCameraNode::getParameters() {
  captureInitialRosParameters();

  camera_name_ = nh_private_.param<std::string>("camera_name", "camera");
  color_frame_queue_max_frames_ = nh_private_.param<int>("color_frame_queue_max_frames", 1);
  left_color_frame_queue_max_frames_ =
      nh_private_.param<int>("left_color_frame_queue_max_frames", 1);
  right_color_frame_queue_max_frames_ =
      nh_private_.param<int>("right_color_frame_queue_max_frames", 1);
  const auto validate_queue_capacity = [](const char* name, int capacity) {
    if (capacity < 1) {
      throw StreamConfigurationError(std::string(name) + " must be greater than zero");
    }
  };
  validate_queue_capacity("color_frame_queue_max_frames", color_frame_queue_max_frames_);
  validate_queue_capacity("left_color_frame_queue_max_frames", left_color_frame_queue_max_frames_);
  validate_queue_capacity("right_color_frame_queue_max_frames",
                          right_color_frame_queue_max_frames_);
  enable_frame_drop_log_ = nh_private_.param<bool>("enable_frame_drop_log", false);
  frame_timestamp_csv_file_ = nh_private_.param<std::string>("frame_timestamp_csv_file", "");
  camera_link_frame_id_ = camera_name_ + "_link";
  for (const auto& stream_index : IMAGE_STREAMS) {
    frame_id_[stream_index] = camera_name_ + "_" + stream_name_[stream_index] + "_frame";
    optical_frame_id_[stream_index] =
        camera_name_ + "_" + stream_name_[stream_index] + "_optical_frame";
  }
  for (const auto& stream_index : IMAGE_STREAMS) {
    std::string param_name = stream_name_[stream_index] + "_width";
    width_[stream_index] = nh_private_.param<int>(param_name, IMAGE_WIDTH);
    param_name = stream_name_[stream_index] + "_height";
    height_[stream_index] = nh_private_.param<int>(param_name, IMAGE_HEIGHT);
    param_name = stream_name_[stream_index] + "_fps";
    fps_[stream_index] = nh_private_.param<int>(param_name, IMAGE_FPS);
    param_name = "enable_" + stream_name_[stream_index];
    enable_stream_[stream_index] = nh_private_.param<bool>(param_name, false);
    param_name = stream_name_[stream_index] + "_flip";
    image_flip_[stream_index] = nh_private_.param<bool>(param_name, false);
    param_name = stream_name_[stream_index] + "_mirror";
    image_mirror_[stream_index] = nh_private_.param<bool>(param_name, false);
    param_name = stream_name_[stream_index] + "_format";
    format_str_[stream_index] =
        nh_private_.param<std::string>(param_name, format_str_[stream_index]);
    format_[stream_index] = OBFormatFromString(format_str_[stream_index]);
    param_name = stream_name_[stream_index] + "_rotation";
    image_rotation_[stream_index] = nh_private_.param<int>(param_name, -1);
  }
  depth_aligned_frame_id_[DEPTH] = optical_frame_id_[COLOR];

  accel_gyro_frame_id_ = camera_name_ + "_accel_gyro_optical_frame";

  publish_tf_ = nh_private_.param<bool>("publish_tf", false);
  enable_image_transport_plugins_ = nh_private_.param<bool>("enable_image_transport_plugins", true);
  depth_registration_ = nh_private_.param<bool>("depth_registration", false);
  enable_enhanced_depth_.store(nh_private_.param<bool>("enable_enhanced_depth", false));
  enhanced_depth_model_path_ = nh_private_.param<std::string>("enhanced_depth_model_path", "");
  enhanced_depth_confidence_threshold_ =
      nh_private_.param<int>("enhanced_depth_confidence_threshold", 51);
  enable_frame_sync_ = nh_private_.param<bool>("enable_frame_sync", false);
  ir_info_uri_ = nh_private_.param<std::string>("ir_info_uri", "");
  color_info_uri_ = nh_private_.param<std::string>("color_info_uri", "");
  enable_d2c_viewer_ = nh_private_.param<bool>("enable_d2c_viewer", false);
  enable_pipeline_ = nh_private_.param<bool>("enable_pipeline", true);
  enable_point_cloud_ = nh_private_.param<bool>("enable_point_cloud", true);
  enable_colored_point_cloud_ = nh_private_.param<bool>("enable_colored_point_cloud", false);
  point_cloud_decimation_filter_factor_ =
      nh_private_.param<int>("point_cloud_decimation_filter_factor", 1);
  colorizer_mode_ = nh_private_.param<std::string>("depth_colorizer_mode", "none");
  colorizer_mode_ = normalizeClosedSetParameterValue("depth_colorizer_mode", colorizer_mode_,
                                                     {"none", "jet", "jet_inv", "gray"}, "none");
  if (enable_d2c_viewer_ && colorizer_mode_ != "none") {
    ROS_WARN_STREAM(
        "enable_d2c_viewer requires a raw 16UC1 depth image and is incompatible with "
        "depth_colorizer_mode='"
        << colorizer_mode_ << "'. Disabling enable_d2c_viewer.");
    enable_d2c_viewer_ = false;
  }
  disparity_to_depth_mode_ = nh_private_.param<std::string>("disparity_to_depth_mode", "");
  disparity_to_depth_mode_ = normalizeClosedSetParameterValue(
      "disparity_to_depth_mode", disparity_to_depth_mode_, {"", "HW", "SW", "disable"}, "");
  depth_work_mode_ = nh_private_.param<std::string>("depth_work_mode", "");
  preset_resolution_config_ = nh_private_.param<std::string>("preset_resolution_config", "");
  enable_soft_filter_ = nh_private_.param<bool>("enable_soft_filter", true);
  enable_color_auto_exposure_ = nh_private_.param<bool>("enable_color_auto_exposure", true);
  enable_color_auto_exposure_priority_ =
      nh_private_.param<bool>("enable_color_auto_exposure_priority", false);
  color_anti_flicker_ = nh_private_.param<bool>("color_anti_flicker", false);
  enable_color_auto_white_balance_ =
      nh_private_.param<bool>("enable_color_auto_white_balance", true);
  color_backlight_compensation_ = nh_private_.param<int>("color_backlight_compensation", -1);
  color_powerline_freq_ = nh_private_.param<std::string>("color_powerline_freq", "");
  enable_color_decimation_filter_ =
      nh_private_.param<bool>("enable_color_decimation_filter", false);
  color_ae_roi_left_ = nh_private_.param<int>("color_ae_roi_left", -1);
  color_ae_roi_top_ = nh_private_.param<int>("color_ae_roi_top", -1);
  color_ae_roi_right_ = nh_private_.param<int>("color_ae_roi_right", -1);
  color_ae_roi_bottom_ = nh_private_.param<int>("color_ae_roi_bottom", -1);
  color_exposure_ = nh_private_.param<int>("color_exposure", -1);
  color_gain_ = nh_private_.param<int>("color_gain", -1);
  color_mjpeg_quality_ = nh_private_.param<int>("color_mjpeg_quality", -1);
  color_brightness_ = nh_private_.param<int>("color_brightness", -1);
  color_roi_brightness_ = nh_private_.param<int>("color_roi_brightness", -1);
  color_sharpness_ = nh_private_.param<int>("color_sharpness", -1);
  color_gamma_ = nh_private_.param<int>("color_gamma", -1);
  color_white_balance_ = nh_private_.param<int>("color_white_balance", -1);
  color_saturation_ = nh_private_.param<int>("color_saturation", -1);
  color_contrast_ = nh_private_.param<int>("color_contrast", -1);
  color_hue_ = nh_private_.param<int>("color_hue", -1);
  color_ae_max_exposure_ = nh_private_.param<int>("color_ae_max_exposure", -1);
  color_ae_max_gain_ = nh_private_.param<int>("color_ae_max_gain", -1);
  color_decimation_filter_scale_ = nh_private_.param<int>("color_decimation_filter_scale", -1);
  enable_depth_auto_exposure_priority_ =
      nh_private_.param<bool>("enable_depth_auto_exposure_priority", false);
  depth_ae_roi_left_ = nh_private_.param<int>("depth_ae_roi_left", -1);
  depth_ae_roi_top_ = nh_private_.param<int>("depth_ae_roi_top", -1);
  depth_ae_roi_right_ = nh_private_.param<int>("depth_ae_roi_right", -1);
  depth_ae_roi_bottom_ = nh_private_.param<int>("depth_ae_roi_bottom", -1);
  depth_brightness_ = nh_private_.param<int>("depth_brightness", -1);
  mean_intensity_set_point_ = nh_private_.param<int>("mean_intensity_set_point", depth_brightness_);
  enable_ir_auto_exposure_ = nh_private_.param<bool>("enable_ir_auto_exposure", true);
  depth_exposure_ = nh_private_.param<int>("depth_exposure", -1);
  depth_gain_ = nh_private_.param<int>("depth_gain", -1);
  ir_gain_ = nh_private_.param<int>("ir_gain", -1);
  ir_exposure_ = nh_private_.param<int>("ir_exposure", -1);
  ir_brightness_ = nh_private_.param<int>("ir_brightness", -1);
  ir_ae_max_exposure_ = nh_private_.param<int>("ir_ae_max_exposure", -1);
  enable_ir_long_exposure_ = nh_private_.param<bool>("enable_ir_long_exposure", false);
  enable_right_ir_sequence_id_filter_ =
      nh_private_.param<bool>("enable_right_ir_sequence_id_filter", false);
  right_ir_sequence_id_filter_id_ = nh_private_.param<int>("right_ir_sequence_id_filter_id", -1);
  enable_left_ir_sequence_id_filter_ =
      nh_private_.param<bool>("enable_left_ir_sequence_id_filter", false);
  left_ir_sequence_id_filter_id_ = nh_private_.param<int>("left_ir_sequence_id_filter_id", -1);
  sync_mode_str_ = nh_private_.param<std::string>("sync_mode", "");
  depth_delay_us_ = nh_private_.param<int>("depth_delay_us", 0);
  color_delay_us_ = nh_private_.param<int>("color_delay_us", 0);
  trigger2image_delay_us_ = nh_private_.param<int>("trigger2image_delay_us", 0);
  trigger_out_delay_us_ = nh_private_.param<int>("trigger_out_delay_us", 0);
  trigger_out_enabled_ = nh_private_.param<bool>("trigger_out_enabled", false);
  software_trigger_enabled_ = nh_private_.param<bool>("software_trigger_enabled", true);
  frames_per_trigger_ = nh_private_.param<int>("frames_per_trigger", 1);
  software_trigger_period_ = nh_private_.param<int>("software_trigger_period", 33);
  enable_ptp_config_ = nh_private_.param<bool>("enable_ptp_config", false);
  depth_precision_str_ = nh_private_.param<std::string>("depth_precision", "");
  //   if (!depth_precision_str_.empty()) {
  //     depth_precision_level_ = DEPTH_PRECISION_STR2ENUM.at(depth_precision_str_);
  //   }
  if (enable_colored_point_cloud_ || enable_d2c_viewer_) {
    depth_registration_ = true;
  }
  depth_filter_config_ = nh_private_.param<std::string>("depth_filter_config", "");
  ordered_pc_ = nh_private_.param<bool>("ordered_pc", false);
  max_save_images_count_ = nh_private_.param<int>("max_save_images_count", 10);
  if (!depth_filter_config_.empty()) {
    enable_depth_filter_ = true;
  }

  imu_max_frames_per_packet_ = nh_private_.param<int>("imu_max_frames_per_packet", -1);
  enable_sync_output_accel_gyro_ = nh_private_.param<bool>("enable_sync_output_accel_gyro", false);
  for (const auto& stream_index : HID_STREAMS) {
    std::string param_name = "enable_" + stream_name_[stream_index];
    enable_stream_[stream_index] = nh_private_.param<bool>(param_name, false);
    if (enable_sync_output_accel_gyro_) {
      enable_stream_[stream_index] = true;
    }
    param_name = stream_name_[stream_index] + "_rate";
    imu_rate_[stream_index] = nh_private_.param<std::string>(param_name, "");
    param_name = stream_name_[stream_index] + "_range";
    imu_range_[stream_index] = nh_private_.param<std::string>(param_name, "");
    param_name = camera_name_ + "_" + stream_name_[stream_index] + "_frame_id";
    std::string default_frame_id = camera_name_ + "_" + stream_name_[stream_index] + "_frame";
    frame_id_[stream_index] = nh_private_.param<std::string>(param_name, default_frame_id);
    std::string default_optical_frame_id =
        camera_name_ + "_" + stream_name_[stream_index] + "_optical_frame";
    param_name = stream_name_[stream_index] + "_optical_frame_id";
    optical_frame_id_[stream_index] =
        nh_private_.param<std::string>(param_name, default_optical_frame_id);
  }
  if (isGemini435LePID(device_->getDeviceInfo()->getPid())) {
    depth_work_mode_ = nh_private_.param<std::string>("device_preset", "");
  } else {
    device_preset_ = nh_private_.param<std::string>("device_preset", "");
  }
  device_preset_version_ = nh_private_.param<std::string>("device_preset_version", "");
  color_preset_ = nh_private_.param<std::string>("color_preset", "");
  // filter switch
  enable_decimation_filter_ = nh_private_.param<bool>("enable_decimation_filter", false);
  enable_hdr_merge_ = nh_private_.param<bool>("enable_hdr_merge", false);
  enable_sequenced_filter_ = nh_private_.param<bool>("enable_sequenced_filter", false);
  enable_disparity_to_depth_ = nh_private_.param<bool>("enable_disparity_to_depth", true);
  enable_threshold_filter_ = nh_private_.param<bool>("enable_threshold_filter", false);
  enable_hardware_noise_removal_filter_ =
      nh_private_.param<bool>("enable_hardware_noise_removal_filter", true);
  enable_noise_removal_filter_ = nh_private_.param<bool>("enable_noise_removal_filter", true);
  enable_spatial_filter_ = nh_private_.param<bool>("enable_spatial_filter", false);
  enable_temporal_filter_ = nh_private_.param<bool>("enable_temporal_filter", false);
  enable_hole_filling_filter_ = nh_private_.param<bool>("enable_hole_filling_filter", false);
  enable_spatial_fast_filter_ = nh_private_.param<bool>("enable_spatial_fast_filter", false);
  enable_spatial_moderate_filter_ =
      nh_private_.param<bool>("enable_spatial_moderate_filter", false);
  enable_edge_noise_removal_filter_ =
      nh_private_.param<bool>("enable_edge_noise_removal_filter", false);
  enable_false_positive_filter_ = nh_private_.param<bool>("enable_false_positive_filter", false);
  enable_mgc_noise_removal_filter_ =
      nh_private_.param<bool>("enable_mgc_noise_removal_filter", false);
  enable_lut_noise_removal_filter_ =
      nh_private_.param<bool>("enable_lut_noise_removal_filter", false);
  enable_disp_outliers_filter_ = nh_private_.param<bool>("enable_disp_outliers_filter", false);
  disp_outliers_filter_search_mode_ =
      getDispOutliersSearchModeParameter(nh_private_, "disp_outliers_filter_search_mode");
  decimation_filter_scale_range_ = nh_private_.param<int>("decimation_filter_scale_range", -1);
  sequence_id_filter_id_ = nh_private_.param<int>("sequence_id_filter_id", -1);
  threshold_filter_max_ = nh_private_.param<int>("threshold_filter_max", -1);
  threshold_filter_min_ = nh_private_.param<int>("threshold_filter_min", -1);
  hardware_noise_removal_filter_threshold_ =
      nh_private_.param<float>("hardware_noise_removal_filter_threshold", -1.0);
  noise_removal_filter_min_diff_ = nh_private_.param<int>("noise_removal_filter_min_diff", -1);
  noise_removal_filter_max_size_ = nh_private_.param<int>("noise_removal_filter_max_size", -1);
  spatial_filter_alpha_ = nh_private_.param<float>("spatial_filter_alpha", -1.0);
  spatial_filter_diff_threshold_ = nh_private_.param<int>("spatial_filter_diff_threshold", -1);
  spatial_filter_magnitude_ = nh_private_.param<int>("spatial_filter_magnitude", -1);
  spatial_filter_radius_ = nh_private_.param<int>("spatial_filter_radius", -1);
  temporal_filter_diff_threshold_ =
      nh_private_.param<float>("temporal_filter_diff_threshold", -1.0);
  temporal_filter_weight_ = nh_private_.param<float>("temporal_filter_weight", -1.0);
  hole_filling_filter_mode_ = nh_private_.param<std::string>("hole_filling_filter_mode", "");
  hdr_merge_exposure_1_ = nh_private_.param<int>("hdr_merge_exposure_1", -1);
  hdr_merge_gain_1_ = nh_private_.param<int>("hdr_merge_gain_1", -1);
  hdr_merge_exposure_2_ = nh_private_.param<int>("hdr_merge_exposure_2", -1);
  hdr_merge_gain_2_ = nh_private_.param<int>("hdr_merge_gain_2", -1);
  spatial_fast_filter_radius_ = nh_private_.param<int>("spatial_fast_filter_radius", -1);
  spatial_moderate_filter_diff_threshold_ =
      nh_private_.param<int>("spatial_moderate_filter_diff_threshold", -1);
  spatial_moderate_filter_magnitude_ =
      nh_private_.param<int>("spatial_moderate_filter_magnitude", -1);
  spatial_moderate_filter_radius_ = nh_private_.param<int>("spatial_moderate_filter_radius", -1);

  diagnostics_frequency_ = nh_private_.param<double>("diagnostics_frequency", 0.0);
  enable_laser_ = nh_private_.param<bool>("enable_laser", true);
  align_mode_ = nh_private_.param<std::string>("align_mode", "HW");
  align_mode_ = normalizeClosedSetParameterValue("align_mode", align_mode_, {"HW", "SW"}, "HW");
  std::string align_target_stream_str_;
  align_target_stream_str_ = nh_private_.param<std::string>("align_target_stream", "COLOR");
  align_target_stream_str_ = normalizeClosedSetParameterValue(
      "align_target_stream", align_target_stream_str_, {"COLOR", "DEPTH"}, "COLOR");
  if (depth_registration_ && align_mode_ == "HW" && align_target_stream_str_ != "COLOR") {
    ROS_ERROR_STREAM("HW D2C only supports COLOR as align_target_stream; got "
                     << align_target_stream_str_
                     << ". Skip setting and use 'COLOR'. Use align_mode:=SW to align to DEPTH.");
    align_target_stream_str_ = "COLOR";
  }
  align_target_stream_ = obStreamTypeFromString(align_target_stream_str_);
  enable_color_hdr_ = nh_private_.param<bool>("enable_color_hdr", false);
  enable_depth_scale_ = nh_private_.param<bool>("enable_depth_scale", true);
  retry_on_usb3_detection_failure_ =
      nh_private_.param<bool>("retry_on_usb3_detection_failure", false);
  laser_energy_level_ = nh_private_.param<int>("laser_energy_level", -1);
  enable_ldp_ = nh_private_.param<bool>("enable_ldp", true);
  enable_lrm_obstacle_distance_publish_ =
      nh_private_.param<bool>("enable_lrm_obstacle_distance_publish", false);
  lrm_obstacle_distance_publish_rate_ =
      nh_private_.param<double>("lrm_obstacle_distance_publish_rate", 10.0);
  if (enable_lrm_obstacle_distance_publish_ && !enable_ldp_) {
    ROS_INFO_STREAM("enable_lrm_obstacle_distance_publish is true, enabling LDP");
    enable_ldp_ = true;
  }
  if (lrm_obstacle_distance_publish_rate_ <= 0.0) {
    ROS_WARN_STREAM("Invalid lrm_obstacle_distance_publish_rate "
                    << lrm_obstacle_distance_publish_rate_ << ", reset to 10.0");
    lrm_obstacle_distance_publish_rate_ = 10.0;
  }
  tf_publish_rate_ = nh_private_.param<double>("tf_publish_rate", 0.0);
  enable_heartbeat_ = nh_private_.param<bool>("enable_heartbeat", false);
  enable_firmware_log_ = nh_private_.param<bool>("enable_firmware_log", false);
  monitor_poll_interval_sec_ = nh_private_.param<int>("monitor_poll_interval_sec", -1);
  if (monitor_poll_interval_sec_ != -1 &&
      (monitor_poll_interval_sec_ < 1 || monitor_poll_interval_sec_ > 10)) {
    const auto requested_monitor_poll_interval_sec = monitor_poll_interval_sec_;
    monitor_poll_interval_sec_ = std::clamp(monitor_poll_interval_sec_, 1, 10);
    ROS_WARN_STREAM("monitor_poll_interval_sec value " << requested_monitor_poll_interval_sec
                                                       << " is out of range [1, 10], clamped to "
                                                       << monitor_poll_interval_sec_);
  }
  enable_fps_boost_ = nh_private_.param<bool>("enable_fps_boost", false);
  for (const auto& stream_index : IMAGE_STREAMS) {
    const auto param_name = "enable_" + stream_name_[stream_index] + "_undistortion";
    enable_undistortion_[stream_index] = nh_private_.param<bool>(param_name, false);
  }
  time_domain_ = nh_private_.param<std::string>("time_domain", "global");
  time_domain_ = normalizeClosedSetParameterValue("time_domain", time_domain_,
                                                  {"global", "device", "system"}, "global");
  exposure_range_mode_ = nh_private_.param<std::string>("exposure_range_mode", "");
  load_config_json_file_path_ = nh_private_.param<std::string>("load_config_json_file_path", "");
  export_config_json_file_path_ =
      nh_private_.param<std::string>("export_config_json_file_path", "");
  disparity_range_mode_ = nh_private_.param<int>("disparity_range_mode", -1);
  disparity_search_offset_ = nh_private_.param<int>("disparity_search_offset", -1);
  disparity_offset_config_ = nh_private_.param<bool>("disparity_offset_config", false);
  offset_index0_ = nh_private_.param<int>("offset_index0", -1);
  offset_index1_ = nh_private_.param<int>("offset_index1", -1);
  sync_io_voltage_level_ = nh_private_.param<int>("sync_io_voltage_level", -1);
  frame_aggregate_mode_ = nh_private_.param<std::string>("frame_aggregate_mode", "ANY");
  frame_aggregate_mode_ = normalizeClosedSetParameterValue(
      "frame_aggregate_mode", frame_aggregate_mode_,
      {"full_frame", "color_frame", "ANY", "disable", "depth_ir_pair", "color_depth_pair"}, "ANY");
  interleave_ae_mode_ = nh_private_.param<std::string>("interleave_ae_mode", "");
  interleave_frame_enable_ = nh_private_.param<bool>("interleave_frame_enable", false);
  interleave_skip_enable_ = nh_private_.param<bool>("interleave_skip_enable", false);
  interleave_skip_index_ = nh_private_.param<int>("interleave_skip_index", -1);
  // hdr and laser interleave params
  hdr_index1_laser_control_ = nh_private_.param<int>("hdr_index1_laser_control", -1);
  hdr_index1_depth_exposure_ = nh_private_.param<int>("hdr_index1_depth_exposure", -1);
  hdr_index1_depth_gain_ = nh_private_.param<int>("hdr_index1_depth_gain", -1);
  hdr_index1_ir_brightness_ = nh_private_.param<int>("hdr_index1_ir_brightness", -1);
  hdr_index1_ir_ae_max_exposure_ = nh_private_.param<int>("hdr_index1_ir_ae_max_exposure", -1);
  hdr_index0_laser_control_ = nh_private_.param<int>("hdr_index0_laser_control", -1);
  hdr_index0_depth_exposure_ = nh_private_.param<int>("hdr_index0_depth_exposure", -1);
  hdr_index0_depth_gain_ = nh_private_.param<int>("hdr_index0_depth_gain", -1);
  hdr_index0_ir_brightness_ = nh_private_.param<int>("hdr_index0_ir_brightness", -1);
  hdr_index0_ir_ae_max_exposure_ = nh_private_.param<int>("hdr_index0_ir_ae_max_exposure", -1);

  laser_index1_laser_control_ = nh_private_.param<int>("laser_index1_laser_control", -1);
  laser_index1_depth_exposure_ = nh_private_.param<int>("laser_index1_depth_exposure", -1);
  laser_index1_depth_gain_ = nh_private_.param<int>("laser_index1_depth_gain", -1);
  laser_index1_ir_brightness_ = nh_private_.param<int>("laser_index1_ir_brightness", -1);
  laser_index1_ir_ae_max_exposure_ = nh_private_.param<int>("laser_index1_ir_ae_max_exposure", -1);
  laser_index0_laser_control_ = nh_private_.param<int>("laser_index0_laser_control", -1);
  laser_index0_depth_exposure_ = nh_private_.param<int>("laser_index0_depth_exposure", -1);
  laser_index0_depth_gain_ = nh_private_.param<int>("laser_index0_depth_gain", -1);
  laser_index0_ir_brightness_ = nh_private_.param<int>("laser_index0_ir_brightness", -1);
  laser_index0_ir_ae_max_exposure_ = nh_private_.param<int>("laser_index0_ir_ae_max_exposure", -1);
  intra_camera_sync_reference_ = nh_private_.param<std::string>("intra_camera_sync_reference", "");
  ae_reference_stream_ = nh_private_.param<std::string>("ae_reference_stream", "");
  ae_strategy_ = nh_private_.param<std::string>("ae_strategy", "");
  depth_decimation_factor_ = nh_private_.param<int>("depth_decimation_factor", 1);
  left_ir_decimation_factor_ = nh_private_.param<int>("left_ir_decimation_factor", 1);
  right_ir_decimation_factor_ = nh_private_.param<int>("right_ir_decimation_factor", 1);

  ROS_DEBUG_STREAM("hdr_index1_laser_control_ "
                   << hdr_index1_laser_control_ << " hdr_index1_depth_exposure_ "
                   << hdr_index1_depth_exposure_ << " hdr_index1_depth_gain_ "
                   << hdr_index1_depth_gain_ << " hdr_index1_ir_brightness_ "
                   << hdr_index1_ir_brightness_ << " hdr_index1_ir_ae_max_exposure_ "
                   << hdr_index1_ir_ae_max_exposure_ << "\n");
  ROS_DEBUG_STREAM("hdr_index0_laser_control_ "
                   << hdr_index0_laser_control_ << " hdr_index0_depth_exposure_ "
                   << hdr_index0_depth_exposure_ << " hdr_index0_depth_gain_ "
                   << hdr_index0_depth_gain_ << " hdr_index0_ir_brightness_ "
                   << hdr_index0_ir_brightness_ << " hdr_index0_ir_ae_max_exposure_ "
                   << hdr_index0_ir_ae_max_exposure_ << "\n");
  ROS_DEBUG_STREAM("laser_index1_laser_control_ "
                   << laser_index1_laser_control_ << " laser_index1_depth_exposure_ "
                   << laser_index1_depth_exposure_ << " laser_index1_depth_gain_ "
                   << laser_index1_depth_gain_ << " laser_index1_ir_brightness_ "
                   << laser_index1_ir_brightness_ << " laser_index1_ir_ae_max_exposure_ "
                   << laser_index1_ir_ae_max_exposure_ << "\n");
  ROS_DEBUG_STREAM("laser_index0_laser_control_ "
                   << laser_index0_laser_control_ << " laser_index0_depth_exposure_ "
                   << laser_index0_depth_exposure_ << " laser_index0_depth_gain_ "
                   << laser_index0_depth_gain_ << " laser_index0_ir_brightness_ "
                   << laser_index0_ir_brightness_ << " laser_index0_ir_ae_max_exposure_ "
                   << laser_index0_ir_ae_max_exposure_ << "\n");
  auto device_info = device_->getDeviceInfo();
  CHECK_NOTNULL(device_info.get());
  auto pid = device_info->pid();
  if (device_preset_ == "Dual Color Streams") {
    ROS_INFO_STREAM(
        "Using Dual Color Streams preset, only left and right color streams are enabled.");
    enable_stream_[COLOR] = false;
    enable_stream_[DEPTH] = false;
    enable_stream_[INFRA0] = false;
    enable_stream_[INFRA1] = false;
    enable_stream_[INFRA2] = false;
    enable_stream_[LIDAR] = false;
    enable_stream_[COLOR_LEFT] = true;
    enable_stream_[COLOR_RIGHT] = true;

    enable_point_cloud_ = false;
    enable_colored_point_cloud_ = false;
    depth_registration_ = false;
    enable_d2c_viewer_ = false;
    enable_depth_filter_ = false;
    enable_undistortion_[COLOR] = false;
  }
  if (isOpenNIDevice(pid)) {
    time_domain_ = "system";
  }
  if (time_domain_ == "global" && !is_playback_device_) {
    device_->enableGlobalTimestamp(true);
  }

  ROS_INFO_STREAM("current time domain:" << time_domain_);

  enable_sync_host_time_ = nh_private_.param<bool>("enable_sync_host_time", true);
  ROS_INFO_STREAM("enable_sync_host_time:" << (enable_sync_host_time_ ? "true" : "false"));
  if (!isOpenNIDevice(device_info_->pid()) && !is_playback_device_) {
    device_->timerSyncWithHost();
    if (enable_sync_host_time_ && time_domain_ != "global") {
      device_->enableGlobalTimestamp(false);
      sync_host_time_timer_ = nh_private_.createTimer(
          ros::Duration(60.0), bindTimerCallback([this](const ros::TimerEvent&) {
            if (device_) {
              device_->timerSyncWithHost();
            }
          }));
      ROS_INFO_STREAM("Enabled timer sync with host every 60 seconds");
    }
  }
}

void OBCameraNode::setupFrameTimestampCsvLogger() {
  if (timestamp_csv_logger_) {
    return;
  }
  if (!enable_frame_drop_log_ && frame_timestamp_csv_file_.empty()) {
    return;
  }
  TimestampCsvLogger::Config timestamp_config;
  timestamp_config.frame_drop_log_enabled = enable_frame_drop_log_;
  timestamp_config.csv_file_path = frame_timestamp_csv_file_;
  timestamp_config.frame_sync_enabled = enable_pipeline_ && enable_frame_sync_;
  timestamp_config.color_enabled = enable_stream_[COLOR];
  timestamp_config.left_color_enabled = enable_stream_[COLOR_LEFT];
  timestamp_config.right_color_enabled = enable_stream_[COLOR_RIGHT];
  timestamp_config.depth_enabled = enable_stream_[DEPTH];
  timestamp_config.left_ir_enabled = enable_stream_[INFRA1];
  timestamp_config.right_ir_enabled = enable_stream_[INFRA2];
  timestamp_config.imu_sync_enabled = enable_sync_output_accel_gyro_;
  timestamp_config.accel_enabled = enable_stream_[ACCEL];
  timestamp_config.gyro_enabled = enable_stream_[GYRO];
  timestamp_csv_logger_ = std::make_unique<TimestampCsvLogger>(std::move(timestamp_config));
  if (!timestamp_csv_logger_->enabled()) {
    timestamp_csv_logger_.reset();
  }
}

void OBCameraNode::init_interleave_mode() {
  static bool has_run = false;
  if (has_run) {
    return;
  }
  if (!isLaunchParamProvided("interleave_frame_enable")) {
    has_run = true;
    return;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(1000));
  // set interleave mode
  if (interleave_ae_mode_ == "hdr" && interleave_frame_enable_) {
    ROS_INFO_STREAM("Setting interleave mode to hdr");
    device_->loadFrameInterleave("Depth from HDR");
    init_interleave_hdr_param();
  } else if (interleave_ae_mode_ == "laser" && interleave_frame_enable_) {
    ROS_INFO_STREAM("Setting interleave mode to laser");
    device_->loadFrameInterleave("Laser On-Off");
    init_interleave_laser_param();
  } else {
    ROS_DEBUG_STREAM("Setting interleave mode to nothing");
  }
  // enable interleave frame
  if ((interleave_ae_mode_ == "hdr") || (interleave_ae_mode_ == "laser")) {
    ROS_INFO_STREAM("current interleave_ae_mode_: " << interleave_ae_mode_);
    if (device_->isPropertySupported(OB_PROP_FRAME_INTERLEAVE_ENABLE_BOOL, OB_PERMISSION_WRITE)) {
      TRY_TO_SET_PROPERTY(setBoolProperty, OB_PROP_FRAME_INTERLEAVE_ENABLE_BOOL,
                          interleave_frame_enable_);
      TRY_EXECUTE_BLOCK(ROS_INFO_STREAM(
          "Enable enable_interleave_depth_frame to "
          << (device_->getBoolProperty(OB_PROP_FRAME_INTERLEAVE_ENABLE_BOOL) ? "true" : "false")));
    }
  }
  // set interleave larse PATTERN_SYNC_DELAY
  if ((interleave_ae_mode_ == "laser") && interleave_frame_enable_ &&
      device_->isPropertySupported(OB_PROP_FRAME_INTERLEAVE_LASER_PATTERN_SYNC_DELAY_INT,
                                   OB_PERMISSION_READ_WRITE) &&
      (sync_mode_str_ == "PRIMARY" || sync_mode_str_ == "SOFTWARE_TRIGGERING")) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    TRY_TO_SET_PROPERTY(setIntProperty, OB_PROP_FRAME_INTERLEAVE_LASER_PATTERN_SYNC_DELAY_INT, 0);
    TRY_EXECUTE_BLOCK(
        ROS_INFO_STREAM("Current interleave laser pattern sync delay: " << device_->getIntProperty(
                            OB_PROP_FRAME_INTERLEAVE_LASER_PATTERN_SYNC_DELAY_INT)));
  }
  has_run = true;
}
int OBCameraNode::init_interleave_hdr_param() {
  auto set_int_if_configured = [this](OBPropertyID property_id, int value) {
    if (value != -1) {
      device_->setIntProperty(property_id, value);
    }
  };
  device_->setIntProperty(OB_PROP_FRAME_INTERLEAVE_CONFIG_INDEX_INT, 1);
  set_int_if_configured(OB_PROP_LASER_CONTROL_INT, hdr_index1_laser_control_);
  set_int_if_configured(OB_PROP_DEPTH_EXPOSURE_INT, hdr_index1_depth_exposure_);
  set_int_if_configured(OB_PROP_IR_EXPOSURE_INT, hdr_index1_depth_exposure_);
  set_int_if_configured(OB_PROP_DEPTH_GAIN_INT, hdr_index1_depth_gain_);
  set_int_if_configured(OB_PROP_IR_BRIGHTNESS_INT, hdr_index1_ir_brightness_);
  set_int_if_configured(OB_PROP_IR_AE_MAX_EXPOSURE_INT, hdr_index1_ir_ae_max_exposure_);

  // set interleaveae
  device_->setIntProperty(OB_PROP_FRAME_INTERLEAVE_CONFIG_INDEX_INT, 0);
  set_int_if_configured(OB_PROP_LASER_CONTROL_INT, hdr_index0_laser_control_);
  set_int_if_configured(OB_PROP_DEPTH_EXPOSURE_INT, hdr_index0_depth_exposure_);
  set_int_if_configured(OB_PROP_IR_EXPOSURE_INT, hdr_index0_depth_exposure_);
  set_int_if_configured(OB_PROP_DEPTH_GAIN_INT, hdr_index0_depth_gain_);
  set_int_if_configured(OB_PROP_IR_BRIGHTNESS_INT, hdr_index0_ir_brightness_);
  set_int_if_configured(OB_PROP_IR_AE_MAX_EXPOSURE_INT, hdr_index0_ir_ae_max_exposure_);
  return 0;
}

int OBCameraNode::init_interleave_laser_param() {
  auto set_int_if_configured = [this](OBPropertyID property_id, int value) {
    if (value != -1) {
      device_->setIntProperty(property_id, value);
    }
  };
  device_->setIntProperty(OB_PROP_FRAME_INTERLEAVE_CONFIG_INDEX_INT, 1);
  set_int_if_configured(OB_PROP_LASER_CONTROL_INT, laser_index1_laser_control_);
  set_int_if_configured(OB_PROP_DEPTH_EXPOSURE_INT, laser_index1_depth_exposure_);
  set_int_if_configured(OB_PROP_IR_EXPOSURE_INT, laser_index1_depth_exposure_);
  set_int_if_configured(OB_PROP_DEPTH_GAIN_INT, laser_index1_depth_gain_);
  set_int_if_configured(OB_PROP_IR_BRIGHTNESS_INT, laser_index1_ir_brightness_);
  set_int_if_configured(OB_PROP_IR_AE_MAX_EXPOSURE_INT, laser_index1_ir_ae_max_exposure_);

  // set interleaveae
  device_->setIntProperty(OB_PROP_FRAME_INTERLEAVE_CONFIG_INDEX_INT, 0);
  set_int_if_configured(OB_PROP_LASER_CONTROL_INT, laser_index0_laser_control_);
  set_int_if_configured(OB_PROP_DEPTH_EXPOSURE_INT, laser_index0_depth_exposure_);
  set_int_if_configured(OB_PROP_IR_EXPOSURE_INT, laser_index0_depth_exposure_);
  set_int_if_configured(OB_PROP_DEPTH_GAIN_INT, laser_index0_depth_gain_);
  set_int_if_configured(OB_PROP_IR_BRIGHTNESS_INT, laser_index0_ir_brightness_);
  set_int_if_configured(OB_PROP_IR_AE_MAX_EXPOSURE_INT, laser_index0_ir_ae_max_exposure_);
  return 0;
}

void OBCameraNode::startStreams() {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  if (enable_pipeline_) {
    if (pipeline_started_ ||
        std::none_of(IMAGE_STREAMS.begin(), IMAGE_STREAMS.end(),
                     [this](const auto& index) { return enable_stream_.at(index); })) {
      return;
    }
    CHECK_NOTNULL(pipeline_.get());
    if (enable_frame_sync_) {
      ROS_INFO_STREAM_ONCE("Enable frame sync");
      pipeline_->enableFrameSync();
    } else {
      pipeline_->disableFrameSync();
    }
    try {
      pipeline_config_ = buildPipelineConfig(enable_stream_, true);
      pipeline_->start(pipeline_config_, [this](const std::shared_ptr<ob::FrameSet>& frame_set) {
        CHECK_NOTNULL(frame_set.get());
        this->onNewFrameSetCallback(frame_set);
      });
    } catch (const ob::Error& e) {
      if (frame_aggregate_mode_ == "depth_ir_pair") {
        throw;
      }
      ROS_ERROR_STREAM("failed to start pipeline: " << orbbec_camera::formatObErrorWithStatus(e)
                                                    << " try to disable ir stream try again");
      enable_stream_[INFRA0] = false;
      setupImagePublisher(INFRA0);
      pipeline_config_ = buildPipelineConfig(enable_stream_, true);
      pipeline_->start(pipeline_config_, [this](const std::shared_ptr<ob::FrameSet>& frame_set) {
        CHECK_NOTNULL(frame_set.get());
        this->onNewFrameSetCallback(frame_set);
      });
    } catch (...) {
      ROS_ERROR_STREAM("failed to start pipeline");
      throw;
    }
    startColorFrameThreads();
    init_interleave_mode();
    pipeline_started_ = true;
  } else {
    for (const auto& stream_index : IMAGE_STREAMS) {
      if (enable_stream_[stream_index] && !stream_started_[stream_index]) {
        startStream(stream_index);
      }
    }
  }
}

void OBCameraNode::startIMUSyncStream() {
  if (!imuPipeline_) {
    ROS_INFO_STREAM("start IMU sync stream failed, IMU pileline is not initialized!");
    return;
  }

  if (imu_sync_output_start_) {
    ROS_INFO_STREAM("IMU sync stream already started.");
    return;
  }

  // ACCEL
  auto accelProfiles = imuPipeline_->getStreamProfileList(OB_SENSOR_ACCEL);
  auto accel_range = fullAccelScaleRangeFromString(imu_range_[ACCEL]);
  auto accel_rate = sampleRateFromString(imu_rate_[ACCEL]);
  auto accelProfile = accelProfiles->getAccelStreamProfile(accel_range, accel_rate);
  // GYRO
  auto gyroProfiles = imuPipeline_->getStreamProfileList(OB_SENSOR_GYRO);
  auto gyro_range = fullGyroScaleRangeFromString(imu_range_[GYRO]);
  auto gyro_rate = sampleRateFromString(imu_rate_[GYRO]);
  auto gyroProfile = gyroProfiles->getGyroStreamProfile(gyro_range, gyro_rate);
  std::shared_ptr<ob::Config> imuConfig = std::make_shared<ob::Config>();
  imuConfig->enableStream(accelProfile);
  imuConfig->enableStream(gyroProfile);
  imuPipeline_->enableFrameSync();
  imuPipeline_->start(imuConfig, [&](std::shared_ptr<ob::Frame> frame) {
    auto frameSet = frame->as<ob::FrameSet>();
    if (!frameSet) {
      return;
    }
    auto aFrame = frameSet->getFrame(OB_FRAME_ACCEL);
    auto gFrame = frameSet->getFrame(OB_FRAME_GYRO);
    const bool log_imu_timestamps = isInitialized() && ros::ok() && timestamp_csv_logger_ &&
                                    timestamp_csv_logger_->syncedImuEnabled();
    const auto arrival_system_us = log_imu_timestamps ? getSystemNowUs() : 0;
    if (aFrame && gFrame) {
      onNewIMUFrameSyncOutputCallback(aFrame, gFrame, arrival_system_us);
    } else if (log_imu_timestamps && (aFrame || gFrame)) {
      timestamp_csv_logger_->recordSyncedImu(aFrame, gFrame, arrival_system_us, std::nullopt);
    }
  });

  imu_sync_output_start_ = true;
  if (!imu_sync_output_start_) {
    ROS_ERROR_STREAM(
        "Failed to start IMU stream, please check the imu_rate and imu_range parameters.");
  } else {
    ROS_INFO_STREAM("start accel stream with range: " << fullAccelScaleRangeToString(accel_range)
                                                      << ",rate:" << sampleRateToString(accel_rate)
                                                      << ", and start gyro stream with range:"
                                                      << fullGyroScaleRangeToString(gyro_range)
                                                      << ",rate:" << sampleRateToString(gyro_rate));
  }
}

void OBCameraNode::startAccel() {
  const stream_index_pair stream_index = ACCEL;
  if (!enable_stream_[stream_index]) {
    return;
  }
  if (!sensors_[stream_index] || !imu_sensor_[stream_index]) {
    ROS_ERROR_STREAM("accel sensor is null");
    return;
  }
  auto profile_list = sensors_[ACCEL]->getStreamProfileList();
  for (size_t i = 0; i < profile_list->count(); i++) {
    auto item = profile_list->getProfile(i);
    auto profile = item->as<ob::AccelStreamProfile>();
    auto accel_rate = sampleRateFromString(imu_rate_[stream_index]);
    auto accel_range = fullAccelScaleRangeFromString(imu_range_[stream_index]);
    if (profile->fullScaleRange() == accel_range && profile->sampleRate() == accel_rate) {
      imu_sensor_[stream_index]->start(
          profile, [this, stream_index](const std::shared_ptr<ob::Frame>& frame) {
            onNewIMUFrameCallback(frame, stream_index);
          });
      imu_started_[stream_index] = true;
      ROS_INFO_STREAM("start accel stream with " << fullAccelScaleRangeToString(accel_range)
                                                 << " range and " << sampleRateToString(accel_rate)
                                                 << " rate");
    }
  }
  if (enable_stream_[stream_index] && !imu_started_[stream_index]) {
    ROS_INFO_STREAM("Failed to start IMU stream: "
                    << stream_name_[stream_index]
                    << ", please check the imu_rate and imu_range parameters");
  }
}

void OBCameraNode::startGyro() {
  const stream_index_pair stream_index = GYRO;
  if (!enable_stream_[stream_index]) {
    return;
  }
  if (!sensors_[stream_index] || !imu_sensor_[stream_index]) {
    ROS_ERROR_STREAM("gyro sensor is null");
  }
  auto profile_list = sensors_[GYRO]->getStreamProfileList();
  for (size_t i = 0; i < profile_list->count(); i++) {
    auto item = profile_list->getProfile(i);
    auto profile = item->as<ob::GyroStreamProfile>();
    auto gyro_rate = sampleRateFromString(imu_rate_[stream_index]);
    auto gyro_range = fullGyroScaleRangeFromString(imu_range_[stream_index]);
    if (profile->fullScaleRange() == gyro_range && profile->sampleRate() == gyro_rate) {
      imu_sensor_[stream_index]->start(
          profile, [this, stream_index](const std::shared_ptr<ob::Frame>& frame) {
            onNewIMUFrameCallback(frame, stream_index);
          });
      imu_started_[stream_index] = true;
      ROS_INFO_STREAM("start gyro stream with " << fullGyroScaleRangeToString(gyro_range)
                                                << " range and " << sampleRateToString(gyro_rate)
                                                << " rate");
    }
  }
  if (enable_stream_[stream_index] && !imu_started_[stream_index]) {
    ROS_INFO_STREAM("Failed to start IMU stream: "
                    << stream_name_[stream_index]
                    << ", please check the imu_rate and imu_range parameters");
  }
}

void OBCameraNode::startIMU(const stream_index_pair& stream_index) {
  if (enable_sync_output_accel_gyro_) {
    startIMUSyncStream();
  } else {
    if (!stream_profile_[stream_index]) {
      ROS_ERROR_STREAM("stream " << stream_name_[stream_index] << " profile is null!");
      return;
    }
    auto profile = stream_profile_[stream_index];
    imu_sensor_[stream_index]->start(profile,
                                     [this, stream_index](const std::shared_ptr<ob::Frame>& frame) {
                                       onNewIMUFrameCallback(frame, stream_index);
                                     });
    imu_started_[stream_index] = true;
    ROS_INFO_STREAM("start IMU stream with " << imu_range_[stream_index] << " range and "
                                             << imu_rate_[stream_index] << " rate");
  }
}

void OBCameraNode::stopStreams() {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  if (enable_pipeline_ && pipeline_ && pipeline_started_) {
    CHECK_NOTNULL(pipeline_.get());
    try {
      pipeline_->stop();
      // disable interleave frame
      if (((interleave_ae_mode_ == "hdr") || (interleave_ae_mode_ == "laser")) && !is_running_) {
        ROS_INFO_STREAM("current interleave_ae_mode_: " << interleave_ae_mode_);
        if (device_->isPropertySupported(OB_PROP_FRAME_INTERLEAVE_ENABLE_BOOL,
                                         OB_PERMISSION_WRITE)) {
          interleave_frame_enable_ = false;
          ROS_INFO_STREAM("Enable enable_interleave_depth_frame to "
                          << (interleave_frame_enable_ ? "true" : "false"));
          device_->setBoolProperty(OB_PROP_FRAME_INTERLEAVE_ENABLE_BOOL, interleave_frame_enable_);
        }
      }
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to stop pipeline: " << orbbec_camera::formatObErrorWithStatus(e));
    }
    pipeline_started_ = false;
  } else {
    for (const auto& stream_index : IMAGE_STREAMS) {
      if (stream_started_[stream_index]) {
        stopStream(stream_index);
      }
    }
  }
}

void OBCameraNode::stopIMU(const orbbec_camera::stream_index_pair& stream_index) {
  if (imu_started_[stream_index]) {
    CHECK(sensors_.count(stream_index));
    ROS_INFO_STREAM("stop " << stream_name_[stream_index] << " stream");
    imu_sensor_[stream_index]->stop();
    imu_started_[stream_index] = false;
  }
}

void OBCameraNode::stopIMU() {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  if (enable_sync_output_accel_gyro_) {
    if (!imu_sync_output_start_ || !imuPipeline_) {
      return;
    }
    try {
      imuPipeline_->stop();
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM(
          "Failed to stop imu pipeline: " << orbbec_camera::formatObErrorWithStatus(e));
    }
    imu_sync_output_start_ = false;
  } else {
    for (const auto& stream_index : HID_STREAMS) {
      if (imu_started_[stream_index]) {
        stopIMU(stream_index);
      }
    }
  }
}

void OBCameraNode::startStream(const stream_index_pair& stream_index) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  if (enable_pipeline_) {
    ROS_DEBUG_STREAM("Cannot start stream when pipeline is enabled");
    return;
  }
  if (!enable_stream_[stream_index]) {
    ROS_DEBUG_STREAM("Stream " << stream_name_[stream_index]
                               << " is not enabled, cannot start it.");
    return;
  }
  if (stream_started_[stream_index]) {
    ROS_DEBUG_STREAM("Stream " << stream_name_[stream_index] << " is already started.");
    return;
  }
  ROS_INFO_STREAM("Starting stream " << stream_name_[stream_index] << "...");
  const bool has_subscriber = hasImageStreamSubscriber(stream_index) || save_images_[stream_index];
  if (!has_subscriber) {
    ROS_INFO_STREAM("No subscriber for stream " << stream_name_[stream_index] << ", skip it.");
    return;
  }
  CHECK_GE(stream_profile_.count(stream_index), 0u);
  CHECK_GE(frame_callback_.count(stream_index), 0u);
  CHECK_GE(sensors_.count(stream_index), 0u);
  auto callback = frame_callback_[stream_index];
  auto profile = stream_profile_[stream_index];
  try {
    sensors_[stream_index]->startStream(profile, callback);
    stream_started_[stream_index] = true;

    if (!colorFrameThread_ && stream_index == COLOR) {
      ROS_INFO_STREAM("Create color frame read thread.");
      colorFrameThread_ = std::make_shared<std::thread>([this]() { onNewColorFrameCallback(); });
    }
    if (!leftColorFrameThread_ && stream_index == COLOR_LEFT) {
      ROS_INFO_STREAM("Create left color frame read thread.");
      leftColorFrameThread_ =
          std::make_shared<std::thread>([this]() { onNewLeftColorFrameCallback(); });
    }
    if (!rightColorFrameThread_ && stream_index == COLOR_RIGHT) {
      ROS_INFO_STREAM("Create right color frame read thread.");
      rightColorFrameThread_ =
          std::make_shared<std::thread>([this]() { onNewRightColorFrameCallback(); });
    }
    ROS_INFO_STREAM("Stream " << stream_name_[stream_index] << " started.");
  } catch (...) {
    ROS_ERROR_STREAM("Failed to start stream " << stream_name_[stream_index] << ".");
  }
}

void OBCameraNode::stopStream(const stream_index_pair& stream_index) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  if (enable_pipeline_) {
    ROS_DEBUG_STREAM("Cannot stop stream when pipeline is enabled");
    return;
  }
  if (!stream_started_[stream_index]) {
    ROS_DEBUG_STREAM("Stream " << stream_name_[stream_index] << " is not started.");
    return;
  }
  sensors_[stream_index]->stopStream();
  stream_started_[stream_index] = false;
  ROS_INFO_STREAM("Stream " << stream_name_[stream_index] << " stopped.");
}

void OBCameraNode::publishPointCloud(const std::shared_ptr<ob::FrameSet>& frame_set) {
  try {
    if (isDepthRegistrationActive() || enable_colored_point_cloud_) {
      if (frame_set->depthFrame() != nullptr && frame_set->colorFrame() != nullptr) {
        publishColoredPointCloud(frame_set);
      }
    }

    if (enable_point_cloud_ && frame_set->depthFrame() != nullptr) {
      publishDepthPointCloud(frame_set);
    }
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM(orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_ERROR_STREAM(e.what());
  } catch (...) {
    ROS_ERROR_STREAM("publishPointCloud with unknown error");
  }
}

void OBCameraNode::publishDepthPointCloud(const std::shared_ptr<ob::FrameSet>& frame_set) {
  if (!depth_cloud_pub_ || depth_cloud_pub_.getNumSubscribers() == 0 || !enable_point_cloud_) {
    return;
  }
  std::lock_guard<decltype(cloud_mutex_)> cloud_lock(cloud_mutex_);
  auto depth_frame = frame_set->depthFrame();
  if (!depth_frame) {
    ROS_ERROR_STREAM("depth frame is null");
    return;
  }
  CHECK_NOTNULL(pipeline_);
  auto camera_params = pipeline_->getCameraParam();
  if (isDepthRegistrationActive() && isGemini330SeriesPID(device_info_->pid())) {
    // if depth registration is enabled and the device is a Gemini 335, use the rgb intrinsic as the
    // depth intrinsic
    camera_params.depthIntrinsic = camera_params.rgbIntrinsic;
  }
  if (device_info_->pid() == DABAI_MAX_PID) {
    // if the device is a DABAI MAX, use the rgb intrinsic as the depth intrinsic
    camera_params.depthIntrinsic = camera_params.rgbIntrinsic;
  }
  depth_point_cloud_filter_.setCameraParam(camera_params);
  float depth_scale = depth_frame->getValueScale();
  depth_point_cloud_filter_.setPositionDataScaled(depth_scale);
  depth_point_cloud_filter_.setCreatePointFormat(OB_FORMAT_POINT);
  depth_point_cloud_filter_.setDecimationFactor(point_cloud_decimation_filter_factor_);
  auto result_frame = depth_point_cloud_filter_.process(depth_frame);
  if (!result_frame) {
    ROS_DEBUG("Failed to create point cloud");
    return;
  }
  auto point_size = result_frame->dataSize() / sizeof(OBPoint);
  auto* points = reinterpret_cast<OBPoint*>(result_frame->data());
  auto width = depth_frame->width();
  auto height = depth_frame->height();
  sensor_msgs::PointCloud2Modifier modifier(cloud_msg_);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(width * height);
  cloud_msg_.width = depth_frame->width();
  cloud_msg_.height = depth_frame->height();
  cloud_msg_.row_step = cloud_msg_.width * cloud_msg_.point_step;
  cloud_msg_.data.resize(cloud_msg_.height * cloud_msg_.row_step);
  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg_, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg_, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg_, "z");
  const static double MIN_DISTANCE = 20.0;
  const static double MAX_DISTANCE = 10000.0;
  const static double min_depth = MIN_DISTANCE / depth_scale;
  const static double max_depth = MAX_DISTANCE / depth_scale;
  size_t valid_count = 0;
  for (size_t i = 0; i < point_size; i++) {
    bool valid_point = points[i].z >= min_depth && points[i].z <= max_depth;
    if (valid_point || ordered_pc_) {
      *iter_x = static_cast<float>(points[i].x / 1000.0);
      *iter_y = static_cast<float>(points[i].y / 1000.0);
      *iter_z = static_cast<float>(points[i].z / 1000.0);
      ++iter_x, ++iter_y, ++iter_z;
      valid_count++;
    }
  }
  if (!ordered_pc_) {
    cloud_msg_.is_dense = true;
    cloud_msg_.width = valid_count;
    cloud_msg_.height = 1;
    modifier.resize(valid_count);
  }
  auto frame_timestamp = getFrameTimestampUs(depth_frame);
  auto timestamp = fromUsToROSTime(frame_timestamp);
  std::string frame_id = isDepthRegistrationActive() && align_target_stream_ == OB_STREAM_COLOR
                             ? depth_aligned_frame_id_[DEPTH]
                             : optical_frame_id_[DEPTH];
  cloud_msg_.header.stamp = timestamp;
  cloud_msg_.header.frame_id = frame_id;
  recordStreamStatus("depth/points", cloud_msg_.header.stamp);
  depth_cloud_pub_.publish(cloud_msg_);
  if (save_point_cloud_) {
    save_point_cloud_ = false;
    auto now = std::time(nullptr);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&now), "%Y%m%d_%H%M%S");
    auto current_path = boost::filesystem::current_path().string();
    std::string filename = current_path + "/point_cloud/points_" + ss.str() + ".ply";
    if (!boost::filesystem::exists(current_path + "/point_cloud")) {
      boost::filesystem::create_directory(current_path + "/point_cloud");
    }
    ROS_INFO_STREAM("Saving point cloud to " << filename);
    try {
      saveDepthPointCloudMsgToPly(cloud_msg_, filename);
    } catch (const std::exception& e) {
      ROS_ERROR_STREAM("Failed to save point cloud: " << e.what());
    } catch (...) {
      ROS_ERROR_STREAM("Failed to save point cloud");
    }
  }
}

void OBCameraNode::publishColoredPointCloud(const std::shared_ptr<ob::FrameSet>& frame_set) {
  if (!depth_registered_cloud_pub_ || depth_registered_cloud_pub_.getNumSubscribers() == 0 ||
      !enable_colored_point_cloud_) {
    return;
  }
  std::lock_guard<decltype(cloud_mutex_)> cloud_lock(cloud_mutex_);
  auto depth_frame = frame_set->depthFrame();
  auto color_frame = frame_set->colorFrame();
  if (!depth_frame || !color_frame) {
    return;
  }
  auto depth_width = depth_frame->width();
  auto depth_height = depth_frame->height();
  auto color_width = color_frame->width();
  auto color_height = color_frame->height();
  if (depth_width != color_width || depth_height != color_height) {
    ROS_DEBUG("Depth (%d x %d) and color (%d x %d) frame size mismatch", depth_width, depth_height,
              color_width, color_height);
    return;
  }

  CHECK_NOTNULL(pipeline_);
  auto camera_params = pipeline_->getCameraParam();
  auto device_info = device_->getDeviceInfo();
  CHECK_NOTNULL(device_info.get());
  auto pid = device_info->pid();
  if (isDepthRegistrationActive() || pid == DABAI_MAX_PID) {
    camera_params.depthIntrinsic = camera_params.rgbIntrinsic;
  }

  color_point_cloud_filter_.setCameraParam(camera_params);
  auto depth_scale = depth_frame->getValueScale();
  color_point_cloud_filter_.setPositionDataScaled(depth_scale);
  color_point_cloud_filter_.setCreatePointFormat(OB_FORMAT_RGB_POINT);
  color_point_cloud_filter_.setDecimationFactor(point_cloud_decimation_filter_factor_);
  auto result_frame = color_point_cloud_filter_.process(frame_set);
  if (!result_frame) {
    ROS_ERROR_STREAM("Failed to process depth frame");
    return;
  }
  auto point_size = result_frame->dataSize() / sizeof(OBColorPoint);
  auto* point_cloud = static_cast<OBColorPoint*>(result_frame->data());

  sensor_msgs::PointCloud2Modifier modifier(cloud_msg_);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  cloud_msg_.width = color_frame->width();
  cloud_msg_.height = color_frame->height();
  std::string format_str = "rgb";
  cloud_msg_.point_step = addPointField(cloud_msg_, format_str, 1, sensor_msgs::PointField::FLOAT32,
                                        static_cast<int>(cloud_msg_.point_step));
  cloud_msg_.row_step = cloud_msg_.width * cloud_msg_.point_step;
  cloud_msg_.data.resize(cloud_msg_.height * cloud_msg_.row_step);
  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud_msg_, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud_msg_, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud_msg_, "z");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_r(cloud_msg_, "r");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_g(cloud_msg_, "g");
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_b(cloud_msg_, "b");
  size_t valid_count = 0;
  static const float MIN_DISTANCE = 20.0;
  static const float MAX_DISTANCE = 10000.0;
  static float min_depth = MIN_DISTANCE / depth_scale;
  static float max_depth = MAX_DISTANCE / depth_scale;
  for (size_t i = 0; i < point_size; i++) {
    bool valid_point = point_cloud[i].z >= min_depth && point_cloud[i].z <= max_depth;
    if (valid_point || ordered_pc_) {
      *iter_x = static_cast<float>(point_cloud[i].x / 1000.0);
      *iter_y = static_cast<float>(point_cloud[i].y / 1000.0);
      *iter_z = static_cast<float>(point_cloud[i].z / 1000.0);
      *iter_r = static_cast<uint8_t>(point_cloud[i].r);
      *iter_g = static_cast<uint8_t>(point_cloud[i].g);
      *iter_b = static_cast<uint8_t>(point_cloud[i].b);
      ++iter_x, ++iter_y, ++iter_z, ++iter_r, ++iter_g, ++iter_b;
      ++valid_count;
    }
  }
  if (!ordered_pc_) {
    cloud_msg_.is_dense = true;
    cloud_msg_.width = valid_count;
    cloud_msg_.height = 1;
    modifier.resize(valid_count);
  }
  auto frame_timestamp = getFrameTimestampUs(depth_frame);
  auto timestamp = fromUsToROSTime(frame_timestamp);
  cloud_msg_.header.stamp = timestamp;
  cloud_msg_.header.frame_id = optical_frame_id_[COLOR];
  recordStreamStatus("depth_registered/points", cloud_msg_.header.stamp);
  depth_registered_cloud_pub_.publish(cloud_msg_);
  if (save_colored_point_cloud_) {
    save_colored_point_cloud_ = false;
    auto now = std::time(nullptr);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&now), "%Y%m%d_%H%M%S");
    auto current_path = boost::filesystem::current_path().string();
    std::string filename = current_path + "/point_cloud/colored_points_" + ss.str() + ".ply";
    if (!boost::filesystem::exists(current_path + "/point_cloud")) {
      boost::filesystem::create_directory(current_path + "/point_cloud");
    }
    ROS_INFO_STREAM("Saving point cloud to " << filename);
    try {
      saveRGBPointCloudMsgToPly(cloud_msg_, filename);
    } catch (const std::exception& e) {
      ROS_ERROR_STREAM("Failed to save colored point cloud: " << e.what());
    } catch (...) {
      ROS_ERROR_STREAM("Failed to save colored point cloud with unknown error");
    }
  }
}

void OBCameraNode::publishRawDepthImage(const std::shared_ptr<ob::Frame>& depth_frame) {
  const bool has_unaligned_depth_subscriber =
      (depth_unaligned_publisher_ && depth_unaligned_publisher_.getNumSubscribers() > 0) ||
      (depth_unaligned_raw_publisher_ && depth_unaligned_raw_publisher_.getNumSubscribers() > 0);
  if (!depth_frame || !has_unaligned_depth_subscriber) {
    return;
  }

  auto video_frame = depth_frame->as<ob::DepthFrame>();
  if (!video_frame) {
    return;
  }

  int width = static_cast<int>(video_frame->width());
  int height = static_cast<int>(video_frame->height());
  auto frame_timestamp = getFrameTimestampUs(depth_frame);
  auto timestamp = fromUsToROSTime(frame_timestamp);

  std::string frame_id = optical_frame_id_[DEPTH];

  cv::Mat depth_image(height, width, image_format_[DEPTH]);
  memcpy(depth_image.data, video_frame->getData(), video_frame->getDataSize());

  auto depth_scale = video_frame->getValueScale();
  depth_image.convertTo(depth_image, depth_image.type(), depth_scale);

  sensor_msgs::Image image_msg;
  image_msg.header.stamp = timestamp;
  image_msg.header.frame_id = frame_id;
  image_msg.height = height;
  image_msg.width = width;
  image_msg.encoding = encoding_[DEPTH];
  image_msg.is_bigendian = false;
  image_msg.step = width * unit_step_size_[DEPTH];
  image_msg.data.resize(image_msg.step * height);
  memcpy(image_msg.data.data(), depth_image.data, image_msg.data.size());

  if (depth_unaligned_raw_publisher_) {
    depth_unaligned_raw_publisher_.publish(image_msg);
  } else {
    depth_unaligned_publisher_.publish(image_msg);
  }
}

cv::Mat OBCameraNode::colorizeDepthImage(const cv::Mat& depth_image,
                                         const std::string& colorizer_mode) {
  if (depth_image.empty() || depth_image.channels() != 1) {
    return {};
  }

  if (colorizer_mode == "none") {
    return {};
  }

  if (depth_image.type() != CV_16UC1 && depth_image.type() != CV_32FC1 &&
      depth_image.type() != CV_8UC1) {
    ROS_WARN_THROTTLE(5.0, "Unsupported depth image type for colorizer: %d", depth_image.type());
    return {};
  }

  constexpr double kViewerColorizerGamma = 0.65;
  constexpr uint16_t kViewerColorizerMaxDistanceMm = 10000;
  constexpr uint16_t kViewerColorizerDefaultMinDistanceMm = 100;
  constexpr uint16_t kViewerColorizerG305MinDistanceMm = 40;

  cv::Mat depth_16u;
  depth_image.convertTo(depth_16u, CV_16UC1);

  const uint16_t min_depth = isGemini301SeriesPID(device_info_->pid())
                                 ? kViewerColorizerG305MinDistanceMm
                                 : kViewerColorizerDefaultMinDistanceMm;
  const uint16_t max_depth = kViewerColorizerMaxDistanceMm;
  const uint32_t value_range = static_cast<uint32_t>(max_depth) - min_depth + 1;
  std::array<uint32_t, static_cast<size_t>(kViewerColorizerMaxDistanceMm) + 1> histogram{};
  uint32_t valid_pixel_count = 0;

  for (int row = 0; row < depth_16u.rows; ++row) {
    const auto* depth_row = depth_16u.ptr<uint16_t>(row);
    for (int col = 0; col < depth_16u.cols; ++col) {
      const uint16_t depth_value = depth_row[col];
      if (depth_value >= min_depth && depth_value <= max_depth) {
        ++histogram[depth_value];
        ++valid_pixel_count;
      }
    }
  }
  for (uint32_t depth_value = 1; depth_value <= max_depth; ++depth_value) {
    histogram[depth_value] += histogram[depth_value - 1];
  }

  cv::Mat depth_8u(depth_16u.size(), CV_8UC1);
  for (int row = 0; row < depth_16u.rows; ++row) {
    const auto* depth_row = depth_16u.ptr<uint16_t>(row);
    auto* mapped_row = depth_8u.ptr<uint8_t>(row);
    for (int col = 0; col < depth_16u.cols; ++col) {
      uint16_t depth_value = depth_row[col];
      if (depth_value > max_depth) {
        depth_value = max_depth;
      }
      if (valid_pixel_count != 0 && depth_value >= min_depth) {
        depth_value = static_cast<uint16_t>(static_cast<float>(value_range) *
                                                histogram[depth_value] / valid_pixel_count +
                                            min_depth);
      }
      const double normalized_depth = std::max(
          0.0,
          std::min(1.0, (static_cast<double>(depth_value) - min_depth) / (max_depth - min_depth)));
      const double scale_value = 255.0 * std::pow(normalized_depth, kViewerColorizerGamma);
      mapped_row[col] = static_cast<uint8_t>(std::max(0.0, std::min(255.0, scale_value)));
    }
  }

  cv::Mat invalid_depth_mask;
  cv::compare(depth_image, cv::Scalar(0), invalid_depth_mask, cv::CMP_EQ);
  depth_8u.setTo(cv::Scalar::all(0), invalid_depth_mask);

  if (colorizer_mode == "gray") {
    return depth_8u;
  }
  if (colorizer_mode == "jet_inv") {
    depth_8u = 255 - depth_8u;
    depth_8u.setTo(cv::Scalar::all(0), invalid_depth_mask);
  }

  cv::Mat colorized_bgr;
  cv::applyColorMap(depth_8u, colorized_bgr, cv::COLORMAP_JET);
  colorized_bgr.setTo(cv::Scalar::all(0), invalid_depth_mask);

  cv::Mat colorized_rgb;
  cv::cvtColor(colorized_bgr, colorized_rgb, cv::COLOR_BGR2RGB);
  return colorized_rgb;
}

IMUInfo OBCameraNode::createIMUInfo(const stream_index_pair& stream_index) {
  IMUInfo imu_info;
  imu_info.header.frame_id = optical_frame_id_[stream_index];
  imu_info.header.stamp = ros::Time::now();
  auto imu_profile = stream_profile_[stream_index];
  if (stream_index == GYRO) {
    auto gyro_profile = stream_profile_[stream_index]->as<ob::GyroStreamProfile>();
    auto gyro_intrinsics = gyro_profile->getIntrinsic();
    imu_info.noise_density = gyro_intrinsics.noiseDensity;
    imu_info.random_walk = gyro_intrinsics.randomWalk;
    imu_info.reference_temperature = gyro_intrinsics.referenceTemp;
    imu_info.bias = {gyro_intrinsics.bias[0], gyro_intrinsics.bias[1], gyro_intrinsics.bias[2]};
    imu_info.scale_misalignment = {
        gyro_intrinsics.scaleMisalignment[0], gyro_intrinsics.scaleMisalignment[1],
        gyro_intrinsics.scaleMisalignment[2], gyro_intrinsics.scaleMisalignment[3],
        gyro_intrinsics.scaleMisalignment[4], gyro_intrinsics.scaleMisalignment[5],
        gyro_intrinsics.scaleMisalignment[6], gyro_intrinsics.scaleMisalignment[7],
        gyro_intrinsics.scaleMisalignment[8]};
    imu_info.temperature_slope = {
        gyro_intrinsics.tempSlope[0], gyro_intrinsics.tempSlope[1], gyro_intrinsics.tempSlope[2],
        gyro_intrinsics.tempSlope[3], gyro_intrinsics.tempSlope[4], gyro_intrinsics.tempSlope[5],
        gyro_intrinsics.tempSlope[6], gyro_intrinsics.tempSlope[7], gyro_intrinsics.tempSlope[8]};
  } else if (stream_index == ACCEL) {
    auto accel_profile = stream_profile_[stream_index]->as<ob::AccelStreamProfile>();
    auto accel_intrinsics = accel_profile->getIntrinsic();
    imu_info.noise_density = accel_intrinsics.noiseDensity;
    imu_info.random_walk = accel_intrinsics.randomWalk;
    imu_info.reference_temperature = accel_intrinsics.referenceTemp;
    imu_info.bias = {accel_intrinsics.bias[0], accel_intrinsics.bias[1], accel_intrinsics.bias[2]};
    imu_info.gravity = {accel_intrinsics.gravity[0], accel_intrinsics.gravity[1],
                        accel_intrinsics.gravity[2]};
    imu_info.scale_misalignment = {
        accel_intrinsics.scaleMisalignment[0], accel_intrinsics.scaleMisalignment[1],
        accel_intrinsics.scaleMisalignment[2], accel_intrinsics.scaleMisalignment[3],
        accel_intrinsics.scaleMisalignment[4], accel_intrinsics.scaleMisalignment[5],
        accel_intrinsics.scaleMisalignment[6], accel_intrinsics.scaleMisalignment[7],
        accel_intrinsics.scaleMisalignment[8]};
    imu_info.temperature_slope = {accel_intrinsics.tempSlope[0], accel_intrinsics.tempSlope[1],
                                  accel_intrinsics.tempSlope[2], accel_intrinsics.tempSlope[3],
                                  accel_intrinsics.tempSlope[4], accel_intrinsics.tempSlope[5],
                                  accel_intrinsics.tempSlope[6], accel_intrinsics.tempSlope[7],
                                  accel_intrinsics.tempSlope[8]};
  }

  return imu_info;
}

void OBCameraNode::setDefaultIMUMessage(sensor_msgs::Imu& imu_msg) {
  imu_msg.header.frame_id = "imu_link";
  imu_msg.orientation.x = 0.0;
  imu_msg.orientation.y = 0.0;
  imu_msg.orientation.z = 0.0;
  imu_msg.orientation.w = 1.0;

  imu_msg.orientation_covariance = {-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  imu_msg.linear_acceleration_covariance = {
      linear_accel_cov_, 0.0, 0.0, 0.0, linear_accel_cov_, 0.0, 0.0, 0.0, linear_accel_cov_};
  imu_msg.angular_velocity_covariance = {
      angular_vel_cov_, 0.0, 0.0, 0.0, angular_vel_cov_, 0.0, 0.0, 0.0, angular_vel_cov_};
}

sensor_msgs::Imu OBCameraNode::createUnitIMUMessage(const IMUData& accel_data,
                                                    const IMUData& gyro_data) {
  sensor_msgs::Imu imu_msg;
  ros::Time timestamp = ros::Time::now();
  imu_msg.header.stamp = timestamp;
  imu_msg.angular_velocity.x = gyro_data.data_.x();
  imu_msg.angular_velocity.y = gyro_data.data_.y();
  imu_msg.angular_velocity.z = gyro_data.data_.z();

  imu_msg.linear_acceleration.x = accel_data.data_.x();
  imu_msg.linear_acceleration.y = accel_data.data_.y();
  imu_msg.linear_acceleration.z = accel_data.data_.z();
  return imu_msg;
}

void OBCameraNode::onNewIMUFrameSyncOutputCallback(const std::shared_ptr<ob::Frame>& accel_frame,
                                                   const std::shared_ptr<ob::Frame>& gyro_frame,
                                                   int64_t arrival_system_us) {
  if (!isInitialized()) {
    ROS_WARN_ONCE("IMU sync output callback called before initialization");
    return;
  }
  const auto record_timestamps = [&](std::optional<int64_t> publish_system_us) {
    if (arrival_system_us != 0 && timestamp_csv_logger_ &&
        timestamp_csv_logger_->syncedImuEnabled()) {
      timestamp_csv_logger_->recordSyncedImu(accel_frame, gyro_frame, arrival_system_us,
                                             publish_system_us);
    }
  };
  if (!imu_gyro_accel_publisher_) {
    record_timestamps(std::nullopt);
    ROS_ERROR_STREAM("stream Accel Gyro publisher not initialized");
    return;
  }
  ROS_INFO_STREAM_ONCE("IMU sync output callback called");
  auto has_subscriber = imu_gyro_accel_publisher_.getNumSubscribers() > 0;
  has_subscriber = has_subscriber || imu_info_publishers_[ACCEL].getNumSubscribers() > 0;
  has_subscriber = has_subscriber || imu_info_publishers_[GYRO].getNumSubscribers() > 0;
  if (!has_subscriber) {
    record_timestamps(std::nullopt);
    return;
  }

  std::this_thread::sleep_for(std::chrono::nanoseconds(1));
  auto imu_msg = sensor_msgs::Imu();
  setDefaultIMUMessage(imu_msg);

  imu_msg.header.frame_id = optical_frame_id_[GYRO];
  auto frame_timestamp = getFrameTimestampUs(accel_frame);
  auto timestamp = fromUsToROSTime(frame_timestamp);
  imu_msg.header.stamp = timestamp;

  auto gyro_info = createIMUInfo(GYRO);
  gyro_info.header = imu_msg.header;
  imu_info_publishers_[GYRO].publish(gyro_info);

  auto accel_info = createIMUInfo(ACCEL);
  imu_msg.header.frame_id = optical_frame_id_[ACCEL];
  accel_info.header = imu_msg.header;
  imu_info_publishers_[ACCEL].publish(accel_info);

  imu_msg.header.frame_id = accel_gyro_frame_id_;

  auto gyro_cast_frame = gyro_frame->as<ob::GyroFrame>();
  auto gyroData = gyro_cast_frame->value();
  imu_msg.angular_velocity.x = gyroData.x - gyro_info.bias[0];
  imu_msg.angular_velocity.y = gyroData.y - gyro_info.bias[1];
  imu_msg.angular_velocity.z = gyroData.z - gyro_info.bias[2];

  auto accel_cast_frame = accel_frame->as<ob::AccelFrame>();
  auto accelData = accel_cast_frame->value();
  imu_msg.linear_acceleration.x = accelData.x - accel_info.bias[0];
  imu_msg.linear_acceleration.y = accelData.y - accel_info.bias[1];
  imu_msg.linear_acceleration.z = accelData.z - accel_info.bias[2];

  const auto publish_system_us = getSystemNowUs();
  recordStreamStatus(stream_name_[GYRO] + "_" + stream_name_[ACCEL] + "/sample",
                     imu_msg.header.stamp);
  imu_gyro_accel_publisher_.publish(imu_msg);
  record_timestamps(publish_system_us);
}

void OBCameraNode::onNewIMUFrameCallback(const std::shared_ptr<ob::Frame>& frame,
                                         const stream_index_pair& stream_index) {
  if (!isInitialized()) {
    ROS_WARN_ONCE("IMU callback called before initialization");
    return;
  }
  const bool log_imu_timestamps =
      timestamp_csv_logger_ && timestamp_csv_logger_->standaloneImuEnabled(stream_index);
  const auto arrival_system_us = log_imu_timestamps ? getSystemNowUs() : 0;
  const auto record_timestamps = [&](std::optional<int64_t> publish_system_us) {
    if (log_imu_timestamps) {
      timestamp_csv_logger_->recordStandaloneImu(stream_index, frame, arrival_system_us,
                                                 publish_system_us);
    }
  };
  if (!imu_publishers_.count(stream_index)) {
    record_timestamps(std::nullopt);
    ROS_ERROR_STREAM("stream " << stream_name_[stream_index] << " publisher not initialized");
    return;
  }
  auto has_subscriber = imu_publishers_[stream_index].getNumSubscribers() > 0;
  has_subscriber = has_subscriber || imu_info_publishers_[stream_index].getNumSubscribers() > 0;
  if (!has_subscriber) {
    record_timestamps(std::nullopt);
    return;
  }
  std::this_thread::sleep_for(std::chrono::nanoseconds(1));

  auto imu_msg = sensor_msgs::Imu();
  setDefaultIMUMessage(imu_msg);
  imu_msg.header.frame_id = optical_frame_id_[stream_index];
  auto frame_timestamp = getFrameTimestampUs(frame);
  auto timestamp = fromUsToROSTime(frame_timestamp);
  imu_msg.header.stamp = timestamp;

  auto imu_info = createIMUInfo(stream_index);
  imu_info.header = imu_msg.header;
  imu_info_publishers_[stream_index].publish(imu_info);

  if (frame->type() == OB_FRAME_GYRO) {
    auto gyro_frame = frame->as<ob::GyroFrame>();
    auto data = gyro_frame->value();
    imu_msg.angular_velocity.x = data.x - imu_info.bias[0];
    imu_msg.angular_velocity.y = data.y - imu_info.bias[1];
    imu_msg.angular_velocity.z = data.z - imu_info.bias[2];
  } else if (frame->type() == OB_FRAME_ACCEL) {
    auto accel_frame = frame->as<ob::AccelFrame>();
    auto data = accel_frame->value();
    imu_msg.linear_acceleration.x = data.x - imu_info.bias[0];
    imu_msg.linear_acceleration.y = data.y - imu_info.bias[1];
    imu_msg.linear_acceleration.z = data.z - imu_info.bias[2];
  } else {
    record_timestamps(std::nullopt);
    ROS_ERROR("Unsupported IMU frame type");
    return;
  }
  const auto publish_system_us = getSystemNowUs();
  recordStreamStatus(stream_name_[stream_index] + "/sample", imu_msg.header.stamp);
  imu_publishers_[stream_index].publish(imu_msg);
  record_timestamps(publish_system_us);
}

bool OBCameraNode::isColorFrameDecodeRequired(const std::shared_ptr<ob::Frame>& frame) const {
  if (!frame) {
    return false;
  }
  const auto format = frame->format();
  return !(format == OB_FORMAT_RGB || format == OB_FORMAT_BGR || format == OB_FORMAT_RGB888 ||
           format == OB_FORMAT_RGBA || format == OB_FORMAT_BGRA || format == OB_FORMAT_Y8 ||
           format == OB_FORMAT_GRAY || format == OB_FORMAT_Y10 || format == OB_FORMAT_Y11 ||
           format == OB_FORMAT_Y12 || format == OB_FORMAT_Y14 || format == OB_FORMAT_Y16 ||
           format == OB_FORMAT_Z16 || format == OB_FORMAT_RW16);
}

bool OBCameraNode::hasRawImageSubscriber(const stream_index_pair& stream_index) const {
  auto raw_it = raw_image_publishers_.find(stream_index);
  if (raw_it != raw_image_publishers_.end()) {
    return raw_it->second.getNumSubscribers() > 0;
  }
  auto it = image_publishers_.find(stream_index);
  if (it == image_publishers_.end()) {
    return false;
  }
  return getStreamStatusSubscriberCount(stream_name_.at(stream_index) + "/image_raw") > 0;
}

bool OBCameraNode::hasCompressedImageSubscriber(const stream_index_pair& stream_index) const {
  auto it = compressed_image_publishers_.find(stream_index);
  if (it != compressed_image_publishers_.end()) {
    return it->second.getNumSubscribers() > 0;
  }
  if (image_publishers_.count(stream_index) == 0) {
    return false;
  }
  return getStreamStatusSubscriberCount(compressedStreamStatusTopic(stream_index)) > 0;
}

bool OBCameraNode::hasImageStreamSubscriber(const stream_index_pair& stream_index) const {
  const auto subscribed = [&](const auto& publishers) {
    const auto it = publishers.find(stream_index);
    return it != publishers.end() && it->second.getNumSubscribers() > 0;
  };
  if (subscribed(image_publishers_) || subscribed(raw_image_publishers_) ||
      subscribed(compressed_image_publishers_) || subscribed(camera_info_publishers_) ||
      subscribed(metadata_publishers_)) {
    return true;
  }
  if (stream_index == DEPTH && (depth_unaligned_publisher_.getNumSubscribers() > 0 ||
                                depth_unaligned_raw_publisher_.getNumSubscribers() > 0 ||
                                depth_cloud_pub_.getNumSubscribers() > 0)) {
    return true;
  }
  return (stream_index == DEPTH || stream_index == COLOR) &&
         depth_registered_cloud_pub_.getNumSubscribers() > 0;
}

bool OBCameraNode::isMjpgColorStream(const stream_index_pair& stream_index) const {
  if (stream_index != COLOR && stream_index != COLOR_LEFT && stream_index != COLOR_RIGHT) {
    return false;
  }
  auto profile_it = stream_profile_.find(stream_index);
  if (profile_it == stream_profile_.end() || !profile_it->second) {
    auto format_it = format_.find(stream_index);
    return format_it != format_.end() && format_it->second == OB_FORMAT_MJPG;
  }
  auto video_profile = profile_it->second->as<ob::VideoStreamProfile>();
  return video_profile && video_profile->format() == OB_FORMAT_MJPG;
}

bool OBCameraNode::hasImagePublisher(const stream_index_pair& stream_index) const {
  return image_publishers_.count(stream_index) > 0 || raw_image_publishers_.count(stream_index) > 0;
}

void OBCameraNode::publishCompressedColorImage(const std::shared_ptr<ob::Frame>& frame,
                                               const stream_index_pair& stream_index,
                                               const ros::Time& timestamp,
                                               const std::string& frame_id) {
  auto it = compressed_image_publishers_.find(stream_index);
  if (it == compressed_image_publishers_.end() || it->second.getNumSubscribers() == 0) {
    return;
  }
  if (!frame || frame->format() != OB_FORMAT_MJPG) {
    return;
  }

  sensor_msgs::CompressedImage msg;
  msg.header.stamp = timestamp;
  msg.header.frame_id = frame_id;
  msg.format = "jpeg";
  const auto* data = static_cast<const uint8_t*>(frame->data());
  msg.data.assign(data, data + frame->dataSize());
  recordStreamStatus(stream_name_.at(stream_index) + "/image_raw/compressed", msg.header.stamp);
  it->second.publish(msg);
}

bool OBCameraNode::decodeColorFrameToBuffer(const std::shared_ptr<ob::Frame>& frame,
                                            uint8_t* dest) {
  if (!frame) {
    return false;
  }
  if (!isColorFrameDecodeRequired(frame)) {
    return true;
  }
  if (!dest) {
    return false;
  }
  if (!rgb_buffer_ && !rgb_buffer_left_ && !rgb_buffer_right_) {
    return false;
  }
  stream_index_pair stream_index = COLOR;
  switch (frame->getType()) {
    case OB_FRAME_COLOR:
      stream_index = COLOR;
      break;
    case OB_FRAME_COLOR_LEFT:
      stream_index = COLOR_LEFT;
      break;
    case OB_FRAME_COLOR_RIGHT:
      stream_index = COLOR_RIGHT;
      break;
    default:
      stream_index = COLOR;
      break;
  }
  bool decode_required = hasRawImageSubscriber(stream_index) || save_images_[stream_index];
  if (image_publishers_.count(stream_index) > 0) {
    decode_required = decode_required || hasCompressedImageSubscriber(stream_index);
  }
  if (frame->getType() == OB_FRAME_COLOR && enable_colored_point_cloud_ &&
      depth_registered_cloud_pub_.getNumSubscribers() > 0) {
    decode_required = true;
  }
  if (!decode_required) {
    return false;
  }
  bool is_decoded = false;
  std::shared_ptr<JPEGDecoder> decoder;
  if (stream_index == COLOR_LEFT) {
    decoder = jpeg_decoder_left_;
  } else if (stream_index == COLOR_RIGHT) {
    decoder = jpeg_decoder_right_;
  } else {
    decoder = mjpeg_decoder_;
  }
#if defined(USE_RK_HW_DECODER) || defined(USE_NV_HW_DECODER)
  if (frame && frame->format() != OB_FORMAT_RGB888) {
    if (frame->format() == OB_FORMAT_MJPG && decoder) {
      CHECK_NOTNULL(decoder.get());
      CHECK_NOTNULL(dest);
      auto video_frame = frame->as<ob::ColorFrame>();
      bool ret = decoder->decode(video_frame, dest);
      if (!ret) {
        ROS_ERROR_STREAM("Decode frame failed");
        is_decoded = false;

      } else {
        is_decoded = true;
      }
    }
  }
#endif
  if (!is_decoded) {
    auto video_frame = softwareDecodeColorFrame(frame);
    if (!video_frame) {
      ROS_ERROR_STREAM("Decode frame failed");
      return false;
    }
    uint8_t** target_buffer = nullptr;
    size_t* target_buffer_size = nullptr;
    if (stream_index == COLOR_LEFT) {
      target_buffer = &rgb_buffer_left_;
      target_buffer_size = &rgb_buffer_left_size_;
    } else if (stream_index == COLOR_RIGHT) {
      target_buffer = &rgb_buffer_right_;
      target_buffer_size = &rgb_buffer_right_size_;
    } else {
      target_buffer = &rgb_buffer_;
      target_buffer_size = &rgb_buffer_size_;
    }
    if (video_frame->dataSize() > *target_buffer_size) {
      delete[] (*target_buffer);
      *target_buffer_size = video_frame->dataSize();
      *target_buffer = new uint8_t[*target_buffer_size];
      dest = *target_buffer;
    }
    CHECK_NOTNULL(dest);
    memcpy(dest, video_frame->data(), video_frame->dataSize());

    return true;
  }
  return true;
}

std::shared_ptr<ob::Frame> OBCameraNode::decodeIRMJPGFrame(
    const std::shared_ptr<ob::Frame>& frame) {
  if (frame->format() == OB_FORMAT_MJPEG &&
      (frame->type() == OB_FRAME_IR || frame->type() == OB_FRAME_IR_LEFT ||
       frame->type() == OB_FRAME_IR_RIGHT)) {
    auto video_frame = frame->as<ob::IRFrame>();

    cv::Mat mjpgMat(1, video_frame->dataSize(), CV_8UC1, video_frame->data());
    cv::Mat irRawMat = cv::imdecode(mjpgMat, cv::IMREAD_GRAYSCALE);

    std::shared_ptr<ob::Frame> irFrame = ob::FrameHelper::createFrame(
        video_frame->type(), video_frame->format(), video_frame->dataSize());

    uint32_t buffer_size = irRawMat.rows * irRawMat.cols * irRawMat.channels();

    if (buffer_size > irFrame->dataSize()) {
      ROS_ERROR_STREAM("Insufficient buffer size allocation,failed to decode ir mjpg frame!");
      return nullptr;
    }

    memcpy(irFrame->data(), irRawMat.data, buffer_size);
    ob::FrameHelper::setFrameDeviceTimestamp(irFrame, video_frame->timeStamp());
    ob::FrameHelper::setFrameDeviceTimestampUs(irFrame, video_frame->timeStampUs());
    ob::FrameHelper::setFrameSystemTimestamp(irFrame, video_frame->systemTimeStamp());
    return irFrame;
  }

  return nullptr;
}

std::shared_ptr<ob::Frame> OBCameraNode::processRightIrFrameFilter(
    std::shared_ptr<ob::Frame>& frame) {
  if (frame == nullptr || frame->getType() != OB_FRAME_IR_RIGHT) {
    return nullptr;
  }
  for (size_t i = 0; i < right_ir_filter_list_.size(); i++) {
    auto filter = right_ir_filter_list_[i];
    CHECK_NOTNULL(filter.get());
    if (filter->isEnabled() && frame != nullptr) {
      frame = filter->process(frame);
      if (frame == nullptr) {
        ROS_ERROR_STREAM("Right Ir filter process failed");
        break;
      }
    }
  }
  return frame;
}
std::shared_ptr<ob::Frame> OBCameraNode::processLeftIrFrameFilter(
    std::shared_ptr<ob::Frame>& frame) {
  if (frame == nullptr || frame->getType() != OB_FRAME_IR_LEFT) {
    return nullptr;
  }
  for (size_t i = 0; i < left_ir_filter_list_.size(); i++) {
    auto filter = left_ir_filter_list_[i];
    CHECK_NOTNULL(filter.get());
    if (filter->isEnabled() && frame != nullptr) {
      frame = filter->process(frame);
      if (frame == nullptr) {
        ROS_ERROR_STREAM("Left Ir filter process failed");
        break;
      }
    }
  }
  return frame;
}

std::shared_ptr<ob::Frame> OBCameraNode::processIrFrameFilter(std::shared_ptr<ob::Frame>& frame) {
  if (frame == nullptr || frame->getType() != OB_FRAME_IR) {
    return nullptr;
  }
  for (size_t i = 0; i < ir_filter_list_.size(); i++) {
    auto filter = ir_filter_list_[i];
    CHECK_NOTNULL(filter.get());
    if (filter->isEnabled() && frame != nullptr) {
      frame = filter->process(frame);
      if (frame == nullptr) {
        ROS_ERROR_STREAM("Ir filter process failed");
        break;
      }
    }
  }
  return frame;
}

std::shared_ptr<ob::Frame> OBCameraNode::processColorFrameFilter(
    std::shared_ptr<ob::Frame>& frame) {
  if (frame == nullptr) {
    return nullptr;
  }
  auto frame_type = frame->type();
  if (frame_type == OB_FRAME_COLOR) {
    for (size_t i = 0; i < color_filter_list_.size(); i++) {
      auto filter = color_filter_list_[i];
      CHECK_NOTNULL(filter.get());
      if (filter->isEnabled() && frame != nullptr) {
        frame = filter->process(frame);
        if (frame == nullptr) {
          ROS_ERROR_STREAM("Color filter process failed");
          break;
        }
      }
    }
    return frame;
  } else if (frame_type == OB_FRAME_COLOR_LEFT) {
    for (size_t i = 0; i < left_color_filter_list_.size(); i++) {
      auto filter = left_color_filter_list_[i];
      CHECK_NOTNULL(filter.get());
      if (filter->isEnabled() && frame != nullptr) {
        frame = filter->process(frame);
        if (frame == nullptr) {
          ROS_ERROR_STREAM("Left Color filter process failed");
          break;
        }
      }
    }
    return frame;
  } else if (frame_type == OB_FRAME_COLOR_RIGHT) {
    for (size_t i = 0; i < right_color_filter_list_.size(); i++) {
      auto filter = right_color_filter_list_[i];
      CHECK_NOTNULL(filter.get());
      if (filter->isEnabled() && frame != nullptr) {
        frame = filter->process(frame);
        if (frame == nullptr) {
          ROS_ERROR_STREAM("Right Color filter process failed");
          break;
        }
      }
    }
    return frame;
  }
  return frame;
}
std::shared_ptr<ob::Frame> OBCameraNode::processDepthFrameFilter(
    std::shared_ptr<ob::Frame>& frame) {
  if (frame == nullptr || frame->type() != OB_FRAME_DEPTH) {
    return nullptr;
  }
  std::lock_guard<std::mutex> depth_filter_lock(depth_filter_mutex_);
  for (size_t i = 0; i < depth_filter_list_.size(); i++) {
    auto filter = depth_filter_list_[i];
    CHECK_NOTNULL(filter.get());
    if (filter->isEnabled() && frame != nullptr) {
      frame = filter->process(frame);
      if (frame == nullptr) {
        ROS_WARN_STREAM("Depth filter process failed, frame is null");
        break;
      }
    }
  }
  return frame;
}

uint64_t OBCameraNode::getFrameTimestampUs(const std::shared_ptr<ob::Frame>& frame) {
  if (frame == nullptr) {
    ROS_WARN_STREAM("getFrameTimestampUs: frame is nullptr, return 0");
    return 0;
  }
  if (time_domain_ == "device") {
    return frame->timeStampUs();
  } else if (time_domain_ == "global") {
    return frame->globalTimeStampUs();
  } else {
    return frame->systemTimeStampUs();
  }
}

void OBCameraNode::onNewFrameSetCallback(std::shared_ptr<ob::FrameSet> frame_set) {
  // The SDK may wait for its frame callback while switching hardware alignment.
  std::shared_lock<std::shared_mutex> frames_lock(stream_toggle_mutex_, std::try_to_lock);
  if (!frames_lock.owns_lock()) {
    return;
  }
  if (!is_running_) {
    ROS_WARN_ONCE("Frame callback called before initialization");
    return;
  }
  if (!isInitialized()) {
    ROS_WARN_ONCE("Frame callback called before initialization");
    return;
  }
  if (frame_set == nullptr) {
    return;
  }
  if (timestamp_csv_logger_ && timestamp_csv_logger_->imageEnabled()) {
    const auto frame_set_arrival_system_us = getSystemNowUs();
    const auto frame_set_arrival_steady_us = getSteadyNowUs();
    auto final_color_frame = frame_set->getFrame(OB_FRAME_COLOR);
    auto final_depth_frame = frame_set->getFrame(OB_FRAME_DEPTH);
    const bool track_color = enable_stream_[COLOR] && static_cast<bool>(final_color_frame);
    const bool track_depth = enable_stream_[DEPTH] && static_cast<bool>(final_depth_frame);
    const bool color_publish_expected = track_color;
    const bool depth_publish_expected = track_depth;

    timestamp_csv_logger_->recordImageFrameSet(
        final_color_frame, final_depth_frame, frame_set_arrival_system_us,
        frame_set_arrival_steady_us, track_color, track_depth, color_publish_expected,
        depth_publish_expected);

    const auto record_side_stream = [&](const stream_index_pair& stream_index,
                                        OBFrameType frame_type) {
      auto frame = frame_set->getFrame(frame_type);
      if (enable_stream_[stream_index] && frame) {
        timestamp_csv_logger_->recordImageFrameArrival(
            stream_index, frame, frame_set_arrival_system_us, frame_set_arrival_steady_us, true);
      }
    };
    record_side_stream(COLOR_LEFT, OB_FRAME_COLOR_LEFT);
    record_side_stream(COLOR_RIGHT, OB_FRAME_COLOR_RIGHT);
    record_side_stream(INFRA1, OB_FRAME_IR_LEFT);
    record_side_stream(INFRA2, OB_FRAME_IR_RIGHT);
  }

  ROS_DEBUG_STREAM_ONCE("Received first frame set");
  try {
    // std::shared_ptr<ob::ColorFrame> color_frame = frame_set->colorFrame();
    auto depth_frame = frame_set->getFrame(OB_FRAME_DEPTH);
    auto depth_frame_for_hw_d2c_undistortion = depth_frame;
    auto color_frame = frame_set->getFrame(OB_FRAME_COLOR);
    auto left_color_frame = frame_set->getFrame(OB_FRAME_COLOR_LEFT);
    auto right_color_frame = frame_set->getFrame(OB_FRAME_COLOR_RIGHT);
    auto ir_frame = frame_set->getFrame(OB_FRAME_IR);
    auto left_ir_frame = frame_set->getFrame(OB_FRAME_IR_LEFT);
    auto right_ir_frame = frame_set->getFrame(OB_FRAME_IR_RIGHT);
    if (depth_frame) {
      setDisparitySearchOffset();
      setDepthAutoExposureROI();
      depth_frame = processDepthFrameFilter(depth_frame);
      if (depth_frame) {
        frame_set->pushFrame(depth_frame);
      }
    }
    if (shouldUseHwD2CColorUndistortion() && color_frame) {
      applyHwD2CColorUndistortion(frame_set, depth_frame_for_hw_d2c_undistortion);
      depth_frame = frame_set->getFrame(OB_FRAME_DEPTH);
      color_frame = frame_set->getFrame(OB_FRAME_COLOR);
    }
    if (color_frame) {
      setColorAutoExposureROI();
      color_frame = processColorFrameFilter(color_frame);
      frame_set->pushFrame(color_frame);
    }
    if (left_color_frame) {
      setColorAutoExposureROI();
      left_color_frame = processColorFrameFilter(left_color_frame);
      frame_set->pushFrame(left_color_frame);
    }
    if (right_color_frame) {
      right_color_frame = processColorFrameFilter(right_color_frame);
      frame_set->pushFrame(right_color_frame);
    }
    if (ir_frame) {
      ir_frame = processIrFrameFilter(ir_frame);
      if (ir_frame) {
        frame_set->pushFrame(ir_frame);
      }
    }
    if (left_ir_frame) {
      left_ir_frame = processLeftIrFrameFilter(left_ir_frame);
      frame_set->pushFrame(left_ir_frame);
    }
    if (right_ir_frame) {
      right_ir_frame = processRightIrFrameFilter(right_ir_frame);
      frame_set->pushFrame(right_ir_frame);
    }

    if (isDepthRegistrationActive() && align_filter_ && depth_frame) {
      if (align_target_stream_ == OB_STREAM_COLOR) {
        publishRawDepthImage(depth_frame);
      }
      if (!color_frame) {
        ROS_DEBUG_STREAM("Software alignment requires a color frame, skip frame set");
        return;
      } else {
        auto align_color_frame = color_frame;
        if (align_target_stream_ == OB_STREAM_DEPTH) {
          ob::FormatConvertFilter align_color_format_convert_filter;
          bool need_convert = true;
          switch (color_frame->format()) {
            case OB_FORMAT_YUYV:
              align_color_format_convert_filter.setFormatConvertType(FORMAT_YUYV_TO_RGB888);
              break;
            case OB_FORMAT_UYVY:
              align_color_format_convert_filter.setFormatConvertType(FORMAT_UYVY_TO_RGB888);
              break;
            case OB_FORMAT_MJPG:
              align_color_format_convert_filter.setFormatConvertType(FORMAT_MJPEG_TO_RGB888);
              break;
            default:
              need_convert = false;
              break;
          }
          if (need_convert) {
            align_color_frame = align_color_format_convert_filter.process(color_frame);
            if (align_color_frame) {
              color_frame = align_color_frame;
              frame_set->pushFrame(color_frame);
            } else {
              ROS_ERROR_STREAM("Failed to convert color frame for C2D alignment");
              return;
            }
          }
        }
        if (align_target_stream_ != OB_STREAM_DEPTH || align_color_frame) {
          if (auto new_frame = align_filter_->process(frame_set)) {
            auto new_frame_set = new_frame->as<ob::FrameSet>();
            CHECK_NOTNULL(new_frame_set.get());
            frame_set = new_frame_set;
            depth_frame = frame_set->getFrame(OB_FRAME_DEPTH);
            color_frame = frame_set->getFrame(OB_FRAME_COLOR);
          } else {
            ROS_ERROR_STREAM("Depth frame alignment failed");
            return;
          }
        }
      }
    }

    if (enable_enhanced_depth_.load()) {
      frame_set = processEnhancedDepthFilter(frame_set);
      depth_frame = frame_set->getFrame(OB_FRAME_DEPTH);
      color_frame = frame_set->getFrame(OB_FRAME_COLOR);
    }

    // Refresh frame from current frameset before logging to reflect post-filter/alignment output.
    for (const auto& stream_index : IMAGE_STREAMS) {
      if (!enable_stream_[stream_index]) {
        continue;
      }
      auto frame_type = STREAM_TYPE_TO_FRAME_TYPE.at(stream_index.first);
      auto updated_frame = frame_set->getFrame(frame_type);
      if (!updated_frame) {
        continue;
      }
      // Check if frame is a video frame
      if (updated_frame->type() != OB_FRAME_COLOR && updated_frame->type() != OB_FRAME_COLOR_LEFT &&
          updated_frame->type() != OB_FRAME_COLOR_RIGHT &&
          updated_frame->type() != OB_FRAME_DEPTH && updated_frame->type() != OB_FRAME_IR &&
          updated_frame->type() != OB_FRAME_IR_LEFT && updated_frame->type() != OB_FRAME_IR_RIGHT) {
        continue;
      }
      auto updated_video = updated_frame->as<ob::VideoFrame>();

      // For D2C, avoid logging an early unaligned depth frame before align target is available.
      if (stream_index == DEPTH && isDepthRegistrationActive()) {
        auto align_target_frame_type = STREAM_TYPE_TO_FRAME_TYPE.at(align_target_stream_);
        auto align_target_frame = frame_set->getFrame(align_target_frame_type);
        if (!align_target_frame) {
          continue;
        }
        auto target_video = align_target_frame->as<ob::VideoFrame>();
        if (updated_video->getWidth() != target_video->getWidth() ||
            updated_video->getHeight() != target_video->getHeight()) {
          continue;
        }
      }

      logFrameInfoOnce(stream_index, updated_video);
    }

    if (enable_stream_[COLOR] && color_frame) {
      enqueueColorFrame(colorFrameQueue_, colorFrameMtx_, colorFrameCV_, colorFrameQueueStats_,
                        color_frame_queue_max_frames_, frame_set, "color");
    } else {
      publishPointCloud(frame_set);
    }
    if (enable_stream_[COLOR_LEFT] && left_color_frame) {
      enqueueColorFrame(leftColorFrameQueue_, leftColorFrameMtx_, leftColorFrameCV_,
                        leftColorFrameQueueStats_, left_color_frame_queue_max_frames_, frame_set,
                        "left_color");
    }
    if (enable_stream_[COLOR_RIGHT] && right_color_frame) {
      enqueueColorFrame(rightColorFrameQueue_, rightColorFrameMtx_, rightColorFrameCV_,
                        rightColorFrameQueueStats_, right_color_frame_queue_max_frames_, frame_set,
                        "right_color");
    }

    for (const auto& stream_index : IMAGE_STREAMS) {
      if (enable_stream_[stream_index]) {
        auto frame_type = STREAM_TYPE_TO_FRAME_TYPE.at(stream_index.first);
        if (frame_type == OB_FRAME_COLOR || frame_type == OB_FRAME_COLOR_LEFT ||
            frame_type == OB_FRAME_COLOR_RIGHT) {
          continue;
        }

        auto frame = frame_set->getFrame(frame_type);
        if (frame == nullptr) {
          ROS_DEBUG_STREAM("frame type " << frame_type << " is null");
          continue;
        }
        if (frame_type == OB_FRAME_DEPTH) {
          frame = frame;
        }

        std::shared_ptr<ob::Frame> irFrame = decodeIRMJPGFrame(frame);
        if (irFrame) {
          onNewFrameCallback(irFrame, stream_index);
        } else {
          onNewFrameCallback(frame, stream_index);
        }
      }
    }
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("onNewFrameSetCallback error: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_ERROR_STREAM("onNewFrameSetCallback error: " << e.what());
  } catch (...) {
    ROS_ERROR_STREAM("onNewFrameSetCallback error: unknown error");
  }
}

void OBCameraNode::logFrameInfoOnce(const stream_index_pair& stream_index,
                                    const std::shared_ptr<ob::VideoFrame>& video_frame) {
  if (!video_frame) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(frame_info_logged_mutex_);
    auto iter = frame_info_logged_.find(stream_index);
    if (iter != frame_info_logged_.end() && iter->second) {
      return;
    }
    frame_info_logged_[stream_index] = true;
  }

  ROS_INFO_STREAM(stream_name_[stream_index] << " Frame - Width: " << video_frame->getWidth()
                                             << " Height: " << video_frame->getHeight()
                                             << " fps: " << fps_[stream_index]
                                             << " Format: " << video_frame->getFormat());
}

void OBCameraNode::onNewColorFrameCallback() {
  while (enable_stream_[COLOR] && ros::ok() && is_running_.load() &&
         !stop_color_frame_threads_.load()) {
    std::shared_ptr<ob::FrameSet> frameSet;
    {
      std::unique_lock<std::mutex> lock(colorFrameMtx_);
      colorFrameCV_.wait(lock, [this]() {
        return !colorFrameQueue_.empty() || !(is_running_.load()) ||
               stop_color_frame_threads_.load();
      });

      if (!ros::ok() || !is_running_.load() || stop_color_frame_threads_.load()) {
        break;
      }
      const auto queued = colorFrameQueue_.front();
      colorFrameQueue_.pop();
      frameSet = queued.frame_set;
      colorFrameQueueStats_.max_queue_wait_ms =
          std::max(colorFrameQueueStats_.max_queue_wait_ms,
                   std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                             queued.enqueue_time)
                       .count());
    }

    rgb_is_decoded_ = decodeColorFrameToBuffer(frameSet->colorFrame(), rgb_buffer_);
    publishPointCloud(frameSet);
    onNewFrameCallback(frameSet->colorFrame(), IMAGE_STREAMS.at(0));
  }

  ROS_DEBUG_STREAM("Color frame thread exited");
}

void OBCameraNode::onNewLeftColorFrameCallback() {
  while (enable_stream_[COLOR_LEFT] && ros::ok() && is_running_.load() &&
         !stop_color_frame_threads_.load()) {
    std::shared_ptr<ob::FrameSet> frameSet;
    {
      std::unique_lock<std::mutex> lock(leftColorFrameMtx_);
      leftColorFrameCV_.wait(lock, [this]() {
        return !leftColorFrameQueue_.empty() || !(is_running_.load()) ||
               stop_color_frame_threads_.load();
      });

      if (!ros::ok() || !is_running_.load() || stop_color_frame_threads_.load()) {
        break;
      }
      const auto queued = leftColorFrameQueue_.front();
      leftColorFrameQueue_.pop();
      frameSet = queued.frame_set;
      leftColorFrameQueueStats_.max_queue_wait_ms =
          std::max(leftColorFrameQueueStats_.max_queue_wait_ms,
                   std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                             queued.enqueue_time)
                       .count());
    }

    rgb_left_is_decoded_ =
        decodeColorFrameToBuffer(frameSet->getFrame(OB_FRAME_COLOR_LEFT), rgb_buffer_left_);
    onNewFrameCallback(frameSet->getFrame(OB_FRAME_COLOR_LEFT), IMAGE_STREAMS.at(1));
  }

  ROS_DEBUG_STREAM("Left color frame thread exited");
}

void OBCameraNode::onNewRightColorFrameCallback() {
  while (enable_stream_[COLOR_RIGHT] && ros::ok() && is_running_.load() &&
         !stop_color_frame_threads_.load()) {
    std::shared_ptr<ob::FrameSet> frameSet;
    {
      std::unique_lock<std::mutex> lock(rightColorFrameMtx_);
      rightColorFrameCV_.wait(lock, [this]() {
        return !rightColorFrameQueue_.empty() || !(is_running_.load()) ||
               stop_color_frame_threads_.load();
      });

      if (!ros::ok() || !is_running_.load() || stop_color_frame_threads_.load()) {
        break;
      }
      const auto queued = rightColorFrameQueue_.front();
      rightColorFrameQueue_.pop();
      frameSet = queued.frame_set;
      rightColorFrameQueueStats_.max_queue_wait_ms =
          std::max(rightColorFrameQueueStats_.max_queue_wait_ms,
                   std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() -
                                                             queued.enqueue_time)
                       .count());
    }

    rgb_right_is_decoded_ =
        decodeColorFrameToBuffer(frameSet->getFrame(OB_FRAME_COLOR_RIGHT), rgb_buffer_right_);
    onNewFrameCallback(frameSet->getFrame(OB_FRAME_COLOR_RIGHT), IMAGE_STREAMS.at(2));
  }

  ROS_DEBUG_STREAM("Right color frame thread exited");
}

void OBCameraNode::onNewStandaloneFrameCallback(std::shared_ptr<ob::Frame> frame,
                                                const stream_index_pair& stream_index) {
  if (!frame) {
    return;
  }
  if (stream_index == COLOR) {
    rgb_is_decoded_ = decodeColorFrameToBuffer(frame, rgb_buffer_);
  } else if (stream_index == COLOR_LEFT) {
    rgb_left_is_decoded_ = decodeColorFrameToBuffer(frame, rgb_buffer_left_);
  } else if (stream_index == COLOR_RIGHT) {
    rgb_right_is_decoded_ = decodeColorFrameToBuffer(frame, rgb_buffer_right_);
  }
  onNewFrameCallback(frame, stream_index);
}

std::shared_ptr<ob::Frame> OBCameraNode::softwareDecodeColorFrame(
    const std::shared_ptr<ob::Frame>& frame) {
  if (frame->format() == OB_FORMAT_RGB || frame->format() == OB_FORMAT_BGR) {
    return frame;
  }
  if (frame->format() == OB_FORMAT_Y16 || frame->format() == OB_FORMAT_Y8) {
    return frame;
  }
  if (frame->format() == OB_FORMAT_RGBA || frame->format() == OB_FORMAT_BGRA) {
    return frame;
  }
  if (!setupFormatConvertType(frame->format())) {
    ROS_ERROR_STREAM("Unsupported color format: " << frame->format());
    return nullptr;
  }
  auto covert_frame = format_convert_filter_.process(frame);
  if (covert_frame == nullptr) {
    ROS_ERROR_STREAM("Format " << frame->format() << " convert to RGB888 failed");
    return nullptr;
  }
  return covert_frame;
}

void OBCameraNode::onNewFrameCallback(std::shared_ptr<ob::Frame> frame,
                                      const stream_index_pair& stream_index) {
  if (frame == nullptr) {
    return;
  }
  const bool log_image_timestamps =
      timestamp_csv_logger_ && timestamp_csv_logger_->imageStreamEnabled(stream_index);
  const auto record_image_publish_skipped = [&]() {
    if (log_image_timestamps) {
      timestamp_csv_logger_->recordImagePublishSkipped(stream_index, frame);
    }
  };
  if (log_image_timestamps && !enable_pipeline_) {
    timestamp_csv_logger_->recordStandaloneImageArrival(stream_index, frame, getSystemNowUs(),
                                                        getSteadyNowUs(), true);
  }

  const bool has_raw_image_subscriber = hasRawImageSubscriber(stream_index);
  const bool has_compressed_image_subscriber = hasCompressedImageSubscriber(stream_index);
  const bool has_image_transport_compressed_subscriber =
      has_compressed_image_subscriber && image_publishers_.count(stream_index) > 0;
  const bool need_raw_image = has_raw_image_subscriber || save_images_[stream_index];
  bool has_subscriber =
      has_raw_image_subscriber || has_compressed_image_subscriber || save_images_[stream_index];
  if (camera_info_publishers_[stream_index].getNumSubscribers() > 0) {
    has_subscriber = true;
  }
  if (metadata_publishers_.count(stream_index) &&
      metadata_publishers_[stream_index].getNumSubscribers() > 0) {
    has_subscriber = true;
  }
  if (!has_subscriber) {
    record_image_publish_skipped();
    return;
  }
  std::shared_ptr<ob::VideoFrame> video_frame;
  if (frame->type() == OB_FRAME_COLOR || frame->type() == OB_FRAME_COLOR_LEFT ||
      frame->type() == OB_FRAME_COLOR_RIGHT) {
    video_frame = frame->as<ob::ColorFrame>();
  } else if (frame->type() == OB_FRAME_DEPTH) {
    video_frame = frame->as<ob::DepthFrame>();
  } else if (frame->type() == OB_FRAME_IR || frame->type() == OB_FRAME_IR_LEFT ||
             frame->type() == OB_FRAME_IR_RIGHT) {
    video_frame = frame->as<ob::IRFrame>();
  } else {
    ROS_ERROR_STREAM("Unsupported frame type: " << frame->type());
    return;
  }
  if (!video_frame) {
    ROS_ERROR_STREAM("Failed to convert frame to video frame");
    record_image_publish_skipped();
    return;
  }
  int width = static_cast<int>(video_frame->width());
  int height = static_cast<int>(video_frame->height());
  auto frame_timestamp = getFrameTimestampUs(frame);
  auto timestamp = fromUsToROSTime(frame_timestamp);
  std::string frame_id = getEffectiveOpticalFrameId(stream_index);

  OBCameraIntrinsic intrinsic;
  OBCameraDistortion distortion;
  auto stream_profile = frame->getStreamProfile();
  CHECK_NOTNULL(stream_profile.get());
  auto video_stream_profile = stream_profile->as<ob::VideoStreamProfile>();
  CHECK_NOTNULL(video_stream_profile);
  intrinsic = video_stream_profile->getIntrinsic();
  distortion = video_stream_profile->getDistortion();

  sensor_msgs::CameraInfo camera_info;
  const bool use_generated_camera_info = shouldUseGeneratedCameraInfo(stream_index);
  if (!use_generated_camera_info && color_camera_info_manager_ &&
      color_camera_info_manager_->isCalibrated() && stream_index == COLOR) {
    camera_info = color_camera_info_manager_->getCameraInfo();
    camera_info.header.stamp = timestamp;
    camera_info.header.frame_id = frame_id;
    camera_info.width = width;
    camera_info.height = height;
  } else if (!use_generated_camera_info && ir_camera_info_manager_ &&
             ir_camera_info_manager_->isCalibrated() &&
             (stream_index == INFRA0 || stream_index == DEPTH)) {
    camera_info = ir_camera_info_manager_->getCameraInfo();
    camera_info.header.stamp = timestamp;
    camera_info.header.frame_id = frame_id;
    camera_info.width = width;
    camera_info.height = height;
  } else {
    camera_info = convertToCameraInfo(intrinsic, distortion, width);
    camera_info.width = width;
    camera_info.height = height;
    camera_info.header.stamp = timestamp;
    camera_info.header.frame_id = frame_id;
  }
  if (frame->type() == OB_FRAME_IR_RIGHT && enable_stream_[INFRA1]) {
    auto left_video_profile = stream_profile_[INFRA1]->as<ob::VideoStreamProfile>();
    CHECK_NOTNULL(left_video_profile.get());
    auto stream_profile = frame->getStreamProfile();
    CHECK_NOTNULL(stream_profile.get());
    auto video_stream_profile = stream_profile->as<ob::VideoStreamProfile>();
    CHECK_NOTNULL(video_stream_profile.get());
    auto ex = video_stream_profile->getExtrinsicTo(left_video_profile);
    double fx = camera_info.K.at(0);
    double fy = camera_info.K.at(4);
    camera_info.P.at(3) = fx * ex.trans[0] / 1000.0 + 0.0;
    camera_info.P.at(7) = fy * ex.trans[1] / 1000.0 + 0.0;
  }

  CHECK(camera_info_publishers_.count(stream_index) > 0);
  camera_info_publishers_[stream_index].publish(camera_info);
  publishMetadata(frame, stream_index, camera_info.header);

  if ((stream_index == COLOR || stream_index == COLOR_LEFT || stream_index == COLOR_RIGHT) &&
      frame->format() == OB_FORMAT_MJPG && has_compressed_image_subscriber) {
    if (!has_raw_image_subscriber && log_image_timestamps) {
      timestamp_csv_logger_->recordImagePrePublish(stream_index, frame, getSystemNowUs(),
                                                   getSteadyNowUs());
    }
    publishCompressedColorImage(frame, stream_index, timestamp, frame_id);
  }

  CHECK(hasImagePublisher(stream_index));
  if (!need_raw_image && !has_image_transport_compressed_subscriber) {
    record_image_publish_skipped();
    return;
  }
  auto& image = images_[stream_index];
  if (image.empty() || image.cols != width || image.rows != height) {
    image.create(height, width, image_format_[stream_index]);
  }
  if (isColorFrameDecodeRequired(frame)) {
    if (frame->type() == OB_FRAME_COLOR && !rgb_is_decoded_) {
      ROS_ERROR("color frame is not decoded");
      record_image_publish_skipped();
      return;
    }
    if (frame->getType() == OB_FRAME_COLOR_LEFT && !rgb_left_is_decoded_) {
      ROS_ERROR_STREAM("left color frame is not decoded");
      record_image_publish_skipped();
      return;
    }
    if (frame->getType() == OB_FRAME_COLOR_RIGHT && !rgb_right_is_decoded_) {
      ROS_ERROR_STREAM("right color frame is not decoded");
      record_image_publish_skipped();
      return;
    }
    if (frame->type() == OB_FRAME_COLOR) {
      memcpy(image.data, rgb_buffer_, width * height * 3);
    } else if (frame->getType() == OB_FRAME_COLOR_LEFT) {
      memcpy(image.data, rgb_buffer_left_, width * height * 3);
    } else if (frame->getType() == OB_FRAME_COLOR_RIGHT) {
      memcpy(image.data, rgb_buffer_right_, width * height * 3);
    }
  } else {
    memcpy(image.data, video_frame->data(), video_frame->dataSize());
  }

  cv::Mat raw_image = image;
  cv::Mat image_to_publish = image;
  std::string image_encoding = encoding_[stream_index];
  uint32_t image_step = width * unit_step_size_[stream_index];
  if (stream_index == DEPTH) {
    auto depth_scale = video_frame->as<ob::DepthFrame>()->getValueScale();
    image = image * depth_scale;
    image_to_publish = image;
    if (colorizer_mode_ != "none") {
      auto colorized_image = colorizeDepthImage(image, colorizer_mode_);
      if (!colorized_image.empty()) {
        image_to_publish = std::move(colorized_image);
        image_encoding = colorizer_mode_ == "gray" ? sensor_msgs::image_encodings::MONO8
                                                   : sensor_msgs::image_encodings::RGB8;
        image_step = static_cast<uint32_t>(image_to_publish.cols * image_to_publish.elemSize());
      }
    }
  }
  auto image_msg =
      cv_bridge::CvImage(std_msgs::Header(), image_encoding, image_to_publish).toImageMsg();
  CHECK_NOTNULL(image_msg.get());
  auto& seq = image_seq_[stream_index];
  image_msg->header.stamp = timestamp;
  image_msg->is_bigendian = false;
  image_msg->step = image_step;
  image_msg->header.frame_id = frame_id;
  image_msg->header.seq = seq++;
  if ((has_raw_image_subscriber || has_image_transport_compressed_subscriber) &&
      log_image_timestamps) {
    timestamp_csv_logger_->recordImagePrePublish(stream_index, frame, getSystemNowUs(),
                                                 getSteadyNowUs());
  }
  saveImageToFile(stream_index, raw_image, image_to_publish, image_msg, frame);
  if (!has_raw_image_subscriber && !has_image_transport_compressed_subscriber) {
    record_image_publish_skipped();
    return;
  }
  if (has_raw_image_subscriber) {
    recordStreamStatus(stream_name_.at(stream_index) + "/image_raw", image_msg->header.stamp);
  }
  if (has_image_transport_compressed_subscriber) {
    recordStreamStatus(compressedStreamStatusTopic(stream_index), image_msg->header.stamp);
  }
  auto raw_pub = raw_image_publishers_.find(stream_index);
  if (raw_pub != raw_image_publishers_.end()) {
    raw_pub->second.publish(image_msg);
  } else {
    image_publishers_[stream_index].publish(image_msg);
  }
}

void OBCameraNode::publishMetadata(const std::shared_ptr<ob::Frame>& frame,
                                   const stream_index_pair& stream_index,
                                   const std_msgs::Header& header) {
  if (metadata_publishers_.count(stream_index) == 0) {
    return;
  }
  auto metadata_publisher = metadata_publishers_[stream_index];
  if (metadata_publisher.getNumSubscribers() == 0) {
    return;
  }
  orbbec_camera::Metadata metadata_msg;
  metadata_msg.header = header;
  metadata_msg.json_data = createFrameMetadataJson(frame);
  metadata_publisher.publish(metadata_msg);
}

std::string OBCameraNode::createFrameMetadataJson(const std::shared_ptr<ob::Frame>& frame) const {
  nlohmann::json json_data;
  if (frame == nullptr) {
    return json_data.dump(2);
  }
  for (int i = 0; i < OB_FRAME_METADATA_TYPE_COUNT; i++) {
    auto meta_data_type = static_cast<OBFrameMetadataType>(i);
    std::string field_name = metaDataTypeToString(meta_data_type);
    if (!frame->hasMetadata(meta_data_type)) {
      continue;
    }
    int64_t value = frame->getMetadataValue(meta_data_type);
    json_data[field_name] = value;
  }
  return json_data.dump(2);
}

void OBCameraNode::saveImageToFile(const stream_index_pair& stream_index, const cv::Mat& raw_image,
                                   const cv::Mat& image_to_save,
                                   const sensor_msgs::ImagePtr& image_msg,
                                   const std::shared_ptr<ob::Frame>& frame) {
  if (save_images_[stream_index].load(std::memory_order_acquire)) {
    int index = 0;
    {
      std::lock_guard<std::mutex> lock(save_images_mutex_);
      if (!save_images_[stream_index].load(std::memory_order_relaxed)) {
        return;
      }
      index = save_images_count_[stream_index]++;
      if (save_images_count_[stream_index] >= max_save_images_count_) {
        save_images_[stream_index].store(false, std::memory_order_release);
      }
    }

    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    auto us =
        std::chrono::duration_cast<std::chrono::microseconds>(now.time_since_epoch()) % 1000000;

    std::tm local_time{};
    if (localtime_r(&in_time_t, &local_time) == nullptr) {
      ROS_ERROR_STREAM("Failed to convert image save timestamp to local time");
      return;
    }
    std::stringstream ss;
    ss << std::put_time(&local_time, "%Y%m%d_%H%M%S");
    ss << "_" << std::setw(6) << std::setfill('0') << us.count();
    const auto output_directory = boost::filesystem::current_path() / "image";
    auto fps = fps_[stream_index];
    const std::string file_name = stream_name_[stream_index] + "_" +
                                  std::to_string(image_msg->width) + "x" +
                                  std::to_string(image_msg->height) + "_" + std::to_string(fps) +
                                  "hz_" + ss.str() + "_" + std::to_string(index);
    if (!boost::filesystem::exists(output_directory)) {
      boost::filesystem::create_directories(output_directory);
    }
    const auto file_stem = (output_directory / file_name).string();
    const auto raw_filename = file_stem + ".raw";
    const auto png_filename = file_stem + ".png";
    const auto metadata_filename = file_stem + ".json";
    ROS_INFO_STREAM("Saving frame files to " << file_stem << " (.raw, .png, .json)");

    const auto* frame_data = frame ? frame->data() : nullptr;
    const auto frame_data_size = frame ? frame->dataSize() : 0;
    std::ofstream ofs(raw_filename, std::ios::out | std::ios::binary);
    if (!ofs.is_open()) {
      ROS_ERROR_STREAM("Failed to open raw file: " << raw_filename);
    } else if (frame_data != nullptr && frame_data_size > 0) {
      ofs.write(reinterpret_cast<const char*>(frame_data),
                static_cast<std::streamsize>(frame_data_size));
      if (!ofs.good()) {
        ROS_ERROR_STREAM("Failed to write raw file: " << raw_filename);
      }
    } else if (!raw_image.empty()) {
      if (raw_image.isContinuous()) {
        ofs.write(reinterpret_cast<const char*>(raw_image.data),
                  static_cast<std::streamsize>(raw_image.total() * raw_image.elemSize()));
      } else {
        const auto row_size = static_cast<std::streamsize>(raw_image.cols * raw_image.elemSize());
        for (int row = 0; row < raw_image.rows; ++row) {
          ofs.write(reinterpret_cast<const char*>(raw_image.ptr<uchar>(row)), row_size);
        }
      }
      if (!ofs.good()) {
        ROS_ERROR_STREAM("Failed to write raw file: " << raw_filename);
      }
    } else {
      ROS_ERROR_STREAM("Failed to save raw image: frame data and image are empty");
    }
    if (ofs.is_open()) {
      ofs.close();
    }

    cv::Mat png_image = image_to_save.empty() ? raw_image : image_to_save;
    if (stream_index == DEPTH && colorizer_mode_ == "none") {
      // Keep the ROS topic raw in none mode, but save a viewable depth preview.
      auto depth_preview = colorizeDepthImage(png_image, "gray");
      if (!depth_preview.empty()) {
        png_image = std::move(depth_preview);
      }
    }
    if (png_image.empty()) {
      ROS_ERROR_STREAM("Failed to save PNG image: image is empty");
    } else {
      cv::Mat converted_png_image;
      if (image_msg->encoding == sensor_msgs::image_encodings::RGB8 && png_image.channels() == 3) {
        cv::cvtColor(png_image, converted_png_image, cv::COLOR_RGB2BGR);
        png_image = converted_png_image;
      } else if (image_msg->encoding == sensor_msgs::image_encodings::RGBA8 &&
                 png_image.channels() == 4) {
        cv::cvtColor(png_image, converted_png_image, cv::COLOR_RGBA2BGRA);
        png_image = converted_png_image;
      }
      try {
        if (!cv::imwrite(png_filename, png_image)) {
          ROS_ERROR_STREAM("Failed to write PNG file: " << png_filename);
        }
      } catch (const cv::Exception& exception) {
        ROS_ERROR_STREAM("Failed to write PNG file " << png_filename << ": " << exception.what());
      }
    }

    std::ofstream metadata_ofs(metadata_filename);
    if (!metadata_ofs.is_open()) {
      ROS_ERROR_STREAM("Failed to open metadata file: " << metadata_filename);
    } else {
      metadata_ofs << createFrameMetadataJson(frame) << '\n';
      if (!metadata_ofs.good()) {
        ROS_ERROR_STREAM("Failed to write metadata file: " << metadata_filename);
      }
      metadata_ofs.close();
    }
  }
}

void OBCameraNode::updateImageTransportSubscriberCount(
    const stream_index_pair& stream_index,
    const image_transport::SingleSubscriberPublisher& subscriber, bool connected) {
  (void)stream_index;
  (void)subscriber;
  (void)connected;
  refreshImageTransportSubscriberCounts();
}

void OBCameraNode::refreshImageTransportSubscriberCounts() {
  std::lock_guard<decltype(device_lock_)> device_lock(device_lock_);
  if (!is_running_.load()) {
    return;
  }
  std::map<std::string, std::string> resolved_topics;
  for (const auto& [stream_index, publisher] : image_publishers_) {
    const auto raw_topic = stream_name_.at(stream_index) + "/image_raw";
    const auto compressed_topic = compressedStreamStatusTopic(stream_index);
    // A nodelet's NodeHandle namespace need not match camera_name_. Query the
    // actual advertised topic, including remappings, when counting subscribers.
    resolved_topics[publisher.getTopic()] = raw_topic;
    resolved_topics[publisher.getTopic() +
                    (stream_index == DEPTH ? "/compressedDepth" : "/compressed")] =
        compressed_topic;
  }
  if (resolved_topics.empty()) {
    return;
  }

  XmlRpc::XmlRpcValue request;
  request.setSize(1);
  request[0] = ros::this_node::getName();
  XmlRpc::XmlRpcValue response;
  XmlRpc::XmlRpcValue payload;
  if (!ros::master::execute("getSystemState", request, response, payload, false) ||
      payload.getType() != XmlRpc::XmlRpcValue::TypeArray || payload.size() < 2) {
    return;
  }

  const auto& subscribers = payload[1];
  if (subscribers.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    return;
  }

  std::map<std::string, size_t> subscriber_counts;
  for (const auto& [resolved_topic, status_topic] : resolved_topics) {
    (void)resolved_topic;
    subscriber_counts[status_topic] = 0;
  }
  for (int index = 0; index < subscribers.size(); ++index) {
    const auto& subscriber = subscribers[index];
    if (subscriber.getType() != XmlRpc::XmlRpcValue::TypeArray || subscriber.size() < 2 ||
        subscriber[0].getType() != XmlRpc::XmlRpcValue::TypeString ||
        subscriber[1].getType() != XmlRpc::XmlRpcValue::TypeArray) {
      continue;
    }
    const auto topic_it = resolved_topics.find(static_cast<std::string>(subscriber[0]));
    if (topic_it != resolved_topics.end()) {
      subscriber_counts[topic_it->second] = static_cast<size_t>(subscriber[1].size());
    }
  }

  std::lock_guard<std::mutex> lock(stream_status_mutex_);
  for (const auto& [topic_name, count] : subscriber_counts) {
    image_transport_subscriber_counts_[topic_name] = count;
  }
}

size_t OBCameraNode::getStreamStatusSubscriberCount(const std::string& topic_name) const {
  std::lock_guard<std::mutex> lock(stream_status_mutex_);
  const auto count_it = image_transport_subscriber_counts_.find(topic_name);
  return count_it == image_transport_subscriber_counts_.end() ? 0 : count_it->second;
}

void OBCameraNode::imageTransportSubscribedCallback(
    const stream_index_pair& stream_index,
    const image_transport::SingleSubscriberPublisher& subscriber) {
  updateImageTransportSubscriberCount(stream_index, subscriber, true);
  imageSubscribedCallback(stream_index);
}

void OBCameraNode::imageTransportUnsubscribedCallback(
    const stream_index_pair& stream_index,
    const image_transport::SingleSubscriberPublisher& subscriber) {
  updateImageTransportSubscriberCount(stream_index, subscriber, false);
  imageUnsubscribedCallback(stream_index);
}

void OBCameraNode::imageSubscribedCallback(const stream_index_pair& stream_index) {
  // Add thread safety and bounds checking
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);

  if (!device_ || !device_info_ || !is_initialized_ || !is_running_.load()) {
    ROS_WARN_STREAM("Device not ready yet, ignoring subscription callback");
    return;
  }

  ROS_DEBUG_STREAM("Image stream " << stream_name_[stream_index] << " subscribed");
  if (enable_pipeline_) {
    if (pipeline_started_) {
      ROS_DEBUG_STREAM("pipeline already started");
      return;
    }
    try {
      startStreams();
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to start streams: " << orbbec_camera::formatObErrorWithStatus(e));
      return;
    } catch (const std::exception& e) {
      ROS_ERROR_STREAM("Failed to start streams: " << e.what());
      return;
    }
  } else {
    if (stream_started_[stream_index]) {
      ROS_INFO_STREAM("Stream " << stream_name_[stream_index] << " is already started.");
      return;
    }
    startStream(stream_index);
  }
}

void OBCameraNode::imuSubscribedCallback(const orbbec_camera::stream_index_pair& stream_index) {
  ROS_DEBUG_STREAM("IMU stream " << stream_name_[stream_index] << " subscribed");
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    if (enable_sync_output_accel_gyro_) {
      if (imu_sync_output_start_) {
        ROS_INFO_STREAM("IMU stream accel and gyro are already started.");
        return;
      }
    } else {
      if (imu_started_[stream_index]) {
        ROS_INFO_STREAM("IMU stream " << stream_name_[stream_index] << " is already started.");
        return;
      }
    }

    startIMU(stream_index);
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to start streams: " << orbbec_camera::formatObErrorWithStatus(e));
    return;
  } catch (const std::exception& e) {
    ROS_ERROR_STREAM("Failed to start streams: " << e.what());
    return;
  }
}

void OBCameraNode::imageUnsubscribedCallback(const stream_index_pair& stream_index) {
  ROS_DEBUG_STREAM("Image stream " << stream_name_[stream_index] << " unsubscribed");
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  if (enable_pipeline_) {
    if (!pipeline_started_) {
      ROS_DEBUG_STREAM("pipeline not started or not exist, skip stop pipeline");
      return;
    }
    const bool all_stream_no_subscriber = std::none_of(
        IMAGE_STREAMS.begin(), IMAGE_STREAMS.end(),
        [this](const auto& stream_index) { return hasImageStreamSubscriber(stream_index); });
    if (all_stream_no_subscriber) {
      stopStreams();
    }
  } else {
    if (!stream_started_[stream_index]) {
      ROS_INFO_STREAM("Stream " << stream_name_[stream_index] << " is not started.");
      return;
    }
    if (!hasImageStreamSubscriber(stream_index)) {
      stopStream(stream_index);
    }
  }
}

void OBCameraNode::imuUnsubscribedCallback(const stream_index_pair& stream_index) {
  if (enable_sync_output_accel_gyro_) {
    ROS_INFO_STREAM("IMU stream accel and gyro unsubscribed");
  } else {
    ROS_INFO_STREAM("IMU stream " << stream_name_[stream_index] << " unsubscribed");
  }
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  if (enable_sync_output_accel_gyro_) {
    if (imu_gyro_accel_publisher_.getNumSubscribers() > 0 ||
        imu_info_publishers_[ACCEL].getNumSubscribers() > 0 ||
        imu_info_publishers_[GYRO].getNumSubscribers() > 0) {
      return;
    }
    stopIMU();
    return;
  }
  if (imu_publishers_.count(stream_index) > 0) {
    auto subscriber_count = imu_publishers_[stream_index].getNumSubscribers();
    if (subscriber_count > 0) {
      return;
    }
  }
  if (imu_gyro_accel_publisher_.getNumSubscribers() > 0) {
    return;
  }
  if (imu_info_publishers_.count(stream_index) > 0) {
    auto subscriber_count = imu_info_publishers_[stream_index].getNumSubscribers();
    if (subscriber_count > 0) {
      return;
    }
  }
  stopIMU(stream_index);
}

void OBCameraNode::pointCloudSubscribedCallback() {
  ROS_DEBUG_STREAM("point cloud subscribed");
  imageSubscribedCallback(DEPTH);
}

void OBCameraNode::pointCloudUnsubscribedCallback() {
  ROS_DEBUG_STREAM("point cloud unsubscribed");
  if (depth_cloud_pub_.getNumSubscribers() > 0) {
    return;
  }
  imageUnsubscribedCallback(DEPTH);
}

void OBCameraNode::coloredPointCloudSubscribedCallback() {
  ROS_DEBUG_STREAM("rgb point cloud subscribed");
  imageSubscribedCallback(DEPTH);
  imageSubscribedCallback(COLOR);
}

void OBCameraNode::coloredPointCloudUnsubscribedCallback() {
  ROS_INFO_STREAM("point cloud unsubscribed");
  if (depth_registered_cloud_pub_.getNumSubscribers() > 0) {
    return;
  }
  imageUnsubscribedCallback(DEPTH);
  imageUnsubscribedCallback(COLOR);
}

boost::optional<OBCameraParam> OBCameraNode::getCameraParam() {
  auto camera_params = device_->getCalibrationCameraParamList();
  for (size_t i = 0; i < camera_params->count(); i++) {
    auto param = camera_params->getCameraParam(i);
    int depth_w = param.depthIntrinsic.width;
    int depth_h = param.depthIntrinsic.height;
    int color_w = param.rgbIntrinsic.width;
    int color_h = param.rgbIntrinsic.height;
    if ((depth_w * height_[DEPTH] == depth_h * width_[DEPTH]) &&
        (color_w * height_[COLOR] == color_h * width_[COLOR])) {
      return param;
    }
  }
  return {};
}

boost::optional<OBCameraParam> OBCameraNode::getCameraDepthParam() {
  auto camera_params = device_->getCalibrationCameraParamList();
  for (size_t i = 0; i < camera_params->count(); i++) {
    auto param = camera_params->getCameraParam(i);
    int depth_w = param.depthIntrinsic.width;
    int depth_h = param.depthIntrinsic.height;
    if (depth_w == width_[DEPTH] && depth_h == height_[DEPTH]) {
      ROS_INFO_STREAM("getCameraDepthParam w=" << depth_w << ", h=" << depth_h);
      return param;
    }
  }

  for (size_t i = 0; i < camera_params->count(); i++) {
    auto param = camera_params->getCameraParam(i);
    int depth_w = param.depthIntrinsic.width;
    int depth_h = param.depthIntrinsic.height;
    if (depth_w * height_[DEPTH] == depth_h * width_[DEPTH]) {
      ROS_INFO_STREAM("getCameraDepthParam w=" << depth_w << ", h=" << depth_h);
      return param;
    }
  }
  return {};
}

boost::optional<OBCameraParam> OBCameraNode::getCameraColorParam() {
  auto camera_params = device_->getCalibrationCameraParamList();
  for (size_t i = 0; i < camera_params->count(); i++) {
    auto param = camera_params->getCameraParam(i);
    int color_w = param.rgbIntrinsic.width;
    int color_h = param.rgbIntrinsic.height;
    if (color_w == width_[COLOR] && color_h == height_[COLOR]) {
      ROS_INFO_STREAM("getCameraColorParam w=" << color_w << ", h=" << color_h);
      return param;
    }
  }

  for (size_t i = 0; i < camera_params->count(); i++) {
    auto param = camera_params->getCameraParam(i);
    int color_w = param.rgbIntrinsic.width;
    int color_h = param.rgbIntrinsic.height;
    if (color_w * height_[COLOR] == color_h * width_[COLOR]) {
      ROS_INFO_STREAM("getCameraColorParam w=" << color_w << ", h=" << color_h);
      return param;
    }
  }
  return {};
}

int OBCameraNode::getCameraParamIndex() {
  auto camera_params = device_->getCalibrationCameraParamList();
  for (size_t i = 0; i < camera_params->count(); i++) {
    auto param = camera_params->getCameraParam(i);
    int depth_w = param.depthIntrinsic.width;
    int depth_h = param.depthIntrinsic.height;
    int color_w = param.rgbIntrinsic.width;
    int color_h = param.rgbIntrinsic.height;
    if ((depth_w * height_[DEPTH] == depth_h * width_[DEPTH]) &&
        (color_w * height_[COLOR] == color_h * width_[COLOR])) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

void OBCameraNode::publishStaticTF(const ros::Time& t, const tf2::Vector3& trans,
                                   const tf2::Quaternion& q, const std::string& from,
                                   const std::string& to) {
  geometry_msgs::TransformStamped msg;
  msg.header.stamp = t;
  msg.header.frame_id = from;
  msg.child_frame_id = to;
  msg.transform.translation.x = trans[2] / 1000.0;
  msg.transform.translation.y = -trans[0] / 1000.0;
  msg.transform.translation.z = -trans[1] / 1000.0;
  msg.transform.rotation.x = q.getX();
  msg.transform.rotation.y = q.getY();
  msg.transform.rotation.z = q.getZ();
  msg.transform.rotation.w = q.getW();
  static_tf_msgs_.push_back(msg);
}

void OBCameraNode::calcAndPublishStaticTransform() {
  tf2::Quaternion quaternion_optical, zero_rot;
  zero_rot.setRPY(0.0, 0.0, 0.0);
  quaternion_optical.setRPY(-M_PI / 2, 0.0, -M_PI / 2);
  tf2::Vector3 zero_trans(0, 0, 0);
  if (!stream_profile_.count(base_stream_)) {
    ROS_ERROR_STREAM("Base stream is not available");
    return;
  }
  auto base_stream_profile = stream_profile_[base_stream_];
  CHECK_NOTNULL(base_stream_profile.get());
  for (const auto& item : stream_profile_) {
    auto stream_index = item.first;
    auto stream_profile = item.second;
    if (!stream_profile) {
      continue;
    }
    OBExtrinsic ex;
    try {
      ex = stream_profile->getExtrinsicTo(base_stream_profile);
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to get " << stream_name_[stream_index] << " extrinsic: "
                                        << orbbec_camera::formatObErrorWithStatus(e));
      ex = OBExtrinsic({{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
    }

    auto Q = rotationMatrixToQuaternion(ex.rot);
    Q = quaternion_optical * Q * quaternion_optical.inverse();
    Q = Q.normalize();
    tf2::Vector3 trans(ex.trans[0], ex.trans[1], ex.trans[2]);

    auto timestamp = ros::Time::now();
    if (stream_index.first != base_stream_.first) {
      if (stream_index.first == OB_STREAM_IR_RIGHT && base_stream_.first == OB_STREAM_DEPTH) {
        trans[0] = std::abs(trans[0]);  // because left and right ir calibration is error
      }
      publishStaticTF(timestamp, trans, Q, frame_id_[base_stream_], frame_id_[stream_index]);
    }
    publishStaticTF(timestamp, zero_trans, quaternion_optical, frame_id_[stream_index],
                    optical_frame_id_[stream_index]);
    ROS_DEBUG_STREAM("Publishing static transform from " << stream_name_[stream_index] << " to "
                                                         << stream_name_[base_stream_]);
    ROS_DEBUG_STREAM("Translation " << trans[0] << ", " << trans[1] << ", " << trans[2]);
    ROS_DEBUG_STREAM("Rotation " << Q.getX() << ", " << Q.getY() << ", " << Q.getZ() << ", "
                                 << Q.getW());
  }
  auto device_info = device_->getDeviceInfo();
  CHECK_NOTNULL(device_info);
  auto pid = device_info->pid();
  if ((pid == FEMTO_BOLT_PID || pid == FEMTO_MEGA_PID) && enable_stream_[DEPTH] &&
      enable_stream_[COLOR]) {
    // calc depth to color
    CHECK_NOTNULL(stream_profile_[COLOR]);
    auto depth_to_color_extrinsics = base_stream_profile->getExtrinsicTo(stream_profile_[COLOR]);
    auto Q = rotationMatrixToQuaternion(depth_to_color_extrinsics.rot);
    Q = quaternion_optical * Q * quaternion_optical.inverse();
    Q = Q.normalize();
    publishStaticTF(ros::Time::now(), zero_trans, Q, camera_link_frame_id_,
                    frame_id_[base_stream_]);
  } else {
    publishStaticTF(ros::Time::now(), zero_trans, zero_rot, camera_link_frame_id_,
                    frame_id_[base_stream_]);
  }
  if (enable_sync_output_accel_gyro_) {
    zero_rot.setRPY(0.0, 0.0, 0.0);
    publishStaticTF(ros::Time::now(), zero_trans, zero_rot, optical_frame_id_[GYRO],
                    accel_gyro_frame_id_);
  }
}

void OBCameraNode::publishDynamicTransforms() {
  ROS_WARN("Publishing dynamic camera transforms (/tf) at %g Hz", tf_publish_rate_);
  static std::mutex mu;
  std::unique_lock<std::mutex> lock(mu);
  while (ros::ok() && is_running_) {
    tf_cv_.wait_for(lock, std::chrono::milliseconds((int)(1000.0 / tf_publish_rate_)),
                    [this] { return (!(is_running_)); });
    {
      ros::Time t = ros::Time::now();
      for (auto& msg : static_tf_msgs_) {
        msg.header.stamp = t;
      }
      CHECK_NOTNULL(dynamic_tf_broadcaster_.get());
      dynamic_tf_broadcaster_->sendTransform(static_tf_msgs_);
    }
  }
}

void OBCameraNode::publishStaticTransforms() {
  static_tf_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>();
  dynamic_tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>();
  auto base_stream_profile = stream_profile_[base_stream_];
  if (enable_stream_[DEPTH] && enable_stream_[COLOR]) {
    static const char* frame_id = "depth_to_color_extrinsics";
    OBExtrinsic ex;
    try {
      ex = base_stream_profile->getExtrinsicTo(stream_profile_[COLOR]);
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to get "
                       << frame_id << " extrinsic: " << orbbec_camera::formatObErrorWithStatus(e));
      ex = OBExtrinsic({{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
    }
    depth_to_other_extrinsics_[COLOR] = ex;
    auto ex_msg = obExtrinsicsToMsg(ex, frame_id);
    depth_to_other_extrinsics_publishers_[COLOR].publish(ex_msg);
  }
  if (enable_stream_[DEPTH] && enable_stream_[INFRA0]) {
    static const char* frame_id = "depth_to_ir_extrinsics";
    OBExtrinsic ex;
    try {
      ex = base_stream_profile->getExtrinsicTo(stream_profile_[INFRA0]);
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to get "
                       << frame_id << " extrinsic: " << orbbec_camera::formatObErrorWithStatus(e));
      ex = OBExtrinsic({{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
    }
    depth_to_other_extrinsics_[INFRA0] = ex;
    auto ex_msg = obExtrinsicsToMsg(ex, frame_id);
    depth_to_other_extrinsics_publishers_[INFRA0].publish(ex_msg);
  }
  if (enable_stream_[DEPTH] && enable_stream_[INFRA1]) {
    static const char* frame_id = "depth_to_left_ir_extrinsics";
    OBExtrinsic ex;
    try {
      ex = base_stream_profile->getExtrinsicTo(stream_profile_[INFRA1]);
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to get "
                       << frame_id << " extrinsic: " << orbbec_camera::formatObErrorWithStatus(e));
      ex = OBExtrinsic({{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
    }
    depth_to_other_extrinsics_[INFRA1] = ex;
    auto ex_msg = obExtrinsicsToMsg(ex, frame_id);
    depth_to_other_extrinsics_publishers_[INFRA1].publish(ex_msg);
  }
  if (enable_stream_[DEPTH] && enable_stream_[INFRA2]) {
    static const char* frame_id = "depth_to_right_ir_extrinsics";
    OBExtrinsic ex;
    try {
      ex = base_stream_profile->getExtrinsicTo(stream_profile_[INFRA2]);
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to get "
                       << frame_id << " extrinsic: " << orbbec_camera::formatObErrorWithStatus(e));
      ex = OBExtrinsic({{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
    }
    depth_to_other_extrinsics_[INFRA2] = ex;
    auto ex_msg = obExtrinsicsToMsg(ex, frame_id);
    depth_to_other_extrinsics_publishers_[INFRA2].publish(ex_msg);
  }
  if (enable_stream_[DEPTH] && enable_stream_[ACCEL]) {
    static const char* frame_id = "depth_to_accel_extrinsics";
    OBExtrinsic ex;
    try {
      ex = base_stream_profile->getExtrinsicTo(stream_profile_[ACCEL]);
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to get "
                       << frame_id << " extrinsic: " << orbbec_camera::formatObErrorWithStatus(e));
      ex = OBExtrinsic({{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
    }
    depth_to_other_extrinsics_[ACCEL] = ex;
    auto ex_msg = obExtrinsicsToMsg(ex, frame_id);
    depth_to_other_extrinsics_publishers_[ACCEL].publish(ex_msg);
  }
  if (enable_stream_[DEPTH] && enable_stream_[GYRO]) {
    static const char* frame_id = "depth_to_gyro_extrinsics";
    OBExtrinsic ex;
    try {
      ex = base_stream_profile->getExtrinsicTo(stream_profile_[GYRO]);
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to get "
                       << frame_id << " extrinsic: " << orbbec_camera::formatObErrorWithStatus(e));
      ex = OBExtrinsic({{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0, 0, 0}});
    }
    depth_to_other_extrinsics_[GYRO] = ex;
    auto ex_msg = obExtrinsicsToMsg(ex, frame_id);
    depth_to_other_extrinsics_publishers_[GYRO].publish(ex_msg);
  }
  calcAndPublishStaticTransform();
  if (tf_publish_rate_ > 0) {
    tf_thread_ = std::make_shared<std::thread>([this]() { publishDynamicTransforms(); });
  } else {
    CHECK_NOTNULL(static_tf_broadcaster_.get());
    static_tf_broadcaster_->sendTransform(static_tf_msgs_);
  }
}

bool OBCameraNode::isGemini435LePID(uint32_t pid) {
  const uint16_t GEMINI_435Le_PID = 0x815;  // Gemini 435Le
  return pid == GEMINI_435Le_PID;
}

bool OBCameraNode::isPublishMetaData(uint32_t pid) {
  return isGemini330SeriesPID(pid) || isGemini435LePID(pid) || isGemini301SeriesPID(pid);
}

bool OBCameraNode::isDabaiASeriesForHwD2C(uint32_t pid) {
  return pid == DABAI_A_PID || pid == DABAI_AL_PID || pid == GEMINI_345_PID ||
         pid == GEMINI_345LG_PID;
}

bool OBCameraNode::isLingBotSupportedPID(uint32_t pid) {
  return isGemini330SeriesPID(pid) || isDabaiASeriesForHwD2C(pid);
}
}  // namespace orbbec_camera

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

#pragma once

#include "types.h"
#include "utils.h"
#include "ros_sensor.h"
#include "timestamp_csv_logger.h"
#include "callback_context.hpp"
#include "ros/ros.h"
#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/distortion_models.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Int32.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <queue>
#include <stdexcept>
#include <thread>
#include <atomic>
#include <mutex>
#include <shared_mutex>
#include <map>
#include <set>
#include <camera_info_manager/camera_info_manager.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Empty.h>
#include "orbbec_camera/d2c_viewer.h"
#include "orbbec_camera/GetCameraParams.h"
#include "orbbec_camera/GetAwbGain.h"
#include "orbbec_camera/SetStreamProfile.h"
#include "orbbec_camera/SetAwbGain.h"
#include <boost/optional.hpp>
#include <image_transport/image_transport.h>
#include <orbbec_camera/Metadata.h>
#include <orbbec_camera/IMUInfo.h>
#include <orbbec_camera/DeviceStatus.h>
#include "orbbec_camera/stream_status.hpp"

#include "jpeg_decoder.h"

#include <diagnostic_updater/diagnostic_updater.h>

namespace orbbec_camera {
class StreamConfigurationError : public std::runtime_error {
 public:
  explicit StreamConfigurationError(const std::string &message) : std::runtime_error(message) {}
};

class OBCameraNode {
 public:
  OBCameraNode(ros::NodeHandle &nh, ros::NodeHandle &nh_private, std::shared_ptr<ob::Device> device,
               bool is_playback_device = false);

  OBCameraNode(const OBCameraNode &) = delete;

  OBCameraNode &operator=(const OBCameraNode &) = delete;

  OBCameraNode(OBCameraNode &&) = delete;

  OBCameraNode &operator=(OBCameraNode &&) = delete;

  ~OBCameraNode() noexcept;

  bool isInitialized() const;

  void rebootDevice();

  void clean();

  void restartPlaybackStreams();

  // Safely expose the lock
  template <typename Func>
  auto withDeviceLock(Func &&func) -> decltype(func()) {
    std::lock_guard<std::recursive_mutex> lock(device_lock_);
    return func();
  }

  // Static method for global resource cleanup (called at process termination)
  static void forceCleanupGlobalResources();
  bool isParamCalibrated() const {
    return (color_camera_info_manager_ && color_camera_info_manager_->isCalibrated() &&
            ir_camera_info_manager_ && ir_camera_info_manager_->isCalibrated());
  }

  void fillStreamStatus(orbbec_camera::DeviceStatus &status_msg);

 private:
  struct IMUData {
    IMUData() = default;

    IMUData(stream_index_pair stream, Eigen::Vector3d data, double timestamp)
        : stream_(std::move(stream)), data_(std::move(data)), timestamp_(timestamp) {}

    bool isSet() const { return timestamp_ >= 0; }

    stream_index_pair stream_{};
    Eigen::Vector3d data_{};
    double timestamp_ = -1;  // in nanoseconds
  };

  struct PendingStreamProfile {
    stream_index_pair stream_index;
    int requested_width = 0;
    int requested_height = 0;
    int requested_fps = 0;
    std::shared_ptr<ob::VideoStreamProfile> profile;
  };

  void init();

  void setupCameraCtrlServices();

  // ROS queue removal does not drain callbacks already executing. Share the
  // same generation guard as publisher callbacks before touching camera state.
  template <typename Request, typename Response, typename Callback>
  ros::ServiceServer advertiseCameraService(const std::string &name, Callback callback) {
    return nh_.advertiseService<Request, Response>(
        name, [context = callback_context_, callback](Request &request, Response &response) {
          bool result = false;
          context->invoke([&](OBCameraNode &node) {
            std::lock_guard<std::recursive_mutex> lock(node.device_lock_);
            result = callback(request, response);
          });
          return result;
        });
  }

  template <typename Callback>
  ros::TimerCallback bindTimerCallback(Callback callback) {
    return [context = callback_context_, callback](const ros::TimerEvent &event) {
      context->invoke([&](OBCameraNode &node) {
        std::lock_guard<std::recursive_mutex> lock(node.device_lock_);
        callback(event);
      });
    };
  }

  bool getColorQueueStatsCallback(std_srvs::SetBoolRequest &request,
                                  std_srvs::SetBoolResponse &response);

  void setupConfig();

  void getParameters();

  void loadConfigJson();

  bool exportConfigJsonToFile(const std::string &file_path, std::string &message);

  void exportConfigJsonIfRequested();

  void captureInitialRosParameters();

  bool isConfigJsonLoaded() const;

  bool isLaunchParamProvided(const std::string &param_name) const;

  void syncConfigJsonApplicationConfig();

  void syncApplicationSensorConfigForExport();

  void syncApplicationPointCloudConfigForExport();

  void syncApplicationHdrMergeConfigForExport();

  void syncConfigJsonDeviceSettings();

  void syncConfigJsonFilterSettings(const std::vector<std::shared_ptr<ob::Filter>> &filters,
                                    const std::string &sensor_name);

  void setupDevices();

  void selectBaseStream();

  void setupDepthPostProcessFilter();

  void setupColorPostProcessFilter();

  void setupRightIrPostProcessFilter();

  void setupLeftIrPostProcessFilter();

  void setupIrPostProcessFilter();

  void setupUndistortionFilters();

  bool shouldUseHwD2CColorUndistortion() const;

  bool isHwD2CProfileSupported() const;

  bool shouldUseGeneratedCameraInfo(const stream_index_pair &stream_index) const;

  std::string getEffectiveOpticalFrameId(const stream_index_pair &stream_index) const;

  void configureHwD2CColorUndistortion(const std::shared_ptr<ob::Frame> &depth_frame);

  void applyHwD2CColorUndistortion(std::shared_ptr<ob::FrameSet> &frame_set,
                                   const std::shared_ptr<ob::Frame> &depth_frame);

  void setupFrameCallback();

  void readDefaultGain();

  void readDefaultExposure();

  void readDefaultWhiteBalance();

  std::shared_ptr<ob::Frame> softwareDecodeColorFrame(const std::shared_ptr<ob::Frame> &frame);

  void onNewFrameCallback(std::shared_ptr<ob::Frame> frame, const stream_index_pair &stream_index);

  void onNewStandaloneFrameCallback(std::shared_ptr<ob::Frame> frame,
                                    const stream_index_pair &stream_index);

  void setupFrameTimestampCsvLogger();

  void logFrameInfoOnce(const stream_index_pair &stream_index,
                        const std::shared_ptr<ob::VideoFrame> &video_frame);

  void publishMetadata(const std::shared_ptr<ob::Frame> &frame,
                       const stream_index_pair &stream_index, const std_msgs::Header &header);

  std::string createFrameMetadataJson(const std::shared_ptr<ob::Frame> &frame) const;

  void onNewIMUFrameSyncOutputCallback(const std::shared_ptr<ob::Frame> &accel_frame,
                                       const std::shared_ptr<ob::Frame> &gyro_frame,
                                       int64_t arrival_system_us);

  void onNewIMUFrameCallback(const std::shared_ptr<ob::Frame> &frame,
                             const stream_index_pair &stream_index);

  bool decodeColorFrameToBuffer(const std::shared_ptr<ob::Frame> &frame, uint8_t *dest);

  bool isColorFrameDecodeRequired(const std::shared_ptr<ob::Frame> &frame) const;

  bool hasRawImageSubscriber(const stream_index_pair &stream_index) const;

  bool hasCompressedImageSubscriber(const stream_index_pair &stream_index) const;
  bool hasImageStreamSubscriber(const stream_index_pair &stream_index) const;

  bool isMjpgColorStream(const stream_index_pair &stream_index) const;

  bool hasImagePublisher(const stream_index_pair &stream_index) const;

  void publishCompressedColorImage(const std::shared_ptr<ob::Frame> &frame,
                                   const stream_index_pair &stream_index,
                                   const ros::Time &timestamp, const std::string &frame_id);

  std::shared_ptr<ob::Frame> decodeIRMJPGFrame(const std::shared_ptr<ob::Frame> &frame);

  void onNewFrameSetCallback(std::shared_ptr<ob::FrameSet> frame_set);

  std::shared_ptr<ob::Frame> processDepthFrameFilter(std::shared_ptr<ob::Frame> &frame);

  std::shared_ptr<ob::Frame> processColorFrameFilter(std::shared_ptr<ob::Frame> &frame);

  std::shared_ptr<ob::Frame> processRightIrFrameFilter(std::shared_ptr<ob::Frame> &frame);

  std::shared_ptr<ob::Frame> processLeftIrFrameFilter(std::shared_ptr<ob::Frame> &frame);

  std::shared_ptr<ob::Frame> processIrFrameFilter(std::shared_ptr<ob::Frame> &frame);

  uint64_t getFrameTimestampUs(const std::shared_ptr<ob::Frame> &frame);

  void onNewColorFrameCallback();

  void onNewLeftColorFrameCallback();

  void onNewRightColorFrameCallback();

  void publishPointCloud(const std::shared_ptr<ob::FrameSet> &frame_set);

  void publishDepthPointCloud(const std::shared_ptr<ob::FrameSet> &frame_set);

  void publishColoredPointCloud(const std::shared_ptr<ob::FrameSet> &frame_set);

  void publishRawDepthImage(const std::shared_ptr<ob::Frame> &depth_frame);

  cv::Mat colorizeDepthImage(const cv::Mat &depth_image, const std::string &colorizer_mode);

  bool setupFormatConvertType(OBFormat type);

  void setupProfiles();

  std::shared_ptr<ob::VideoStreamProfile> selectVideoStreamProfile(
      const stream_index_pair &stream_index, int width, int height, int fps, OBFormat format);

  boost::optional<stream_index_pair> getImageStreamByName(const std::string &stream_name) const;

  bool validateStreamProfileRequest(const SetStreamProfileRequest &request,
                                    std::vector<PendingStreamProfile> &pending_profiles,
                                    std::string &message);

  bool applyStreamProfiles(const std::vector<PendingStreamProfile> &pending_profiles,
                           std::string &message);

  void clearColorFrameQueues();

  void startColorFrameThreads();
  void stopColorFrameThreads();

  void setupImageBuffers();

  void updateImageConfig(const stream_index_pair &stream_index,
                         const std::shared_ptr<ob::VideoStreamProfile> &selected_profile);

  void setupImagePublisher(const stream_index_pair &stream_index);
  static void printProfiles(const std::shared_ptr<ob::Sensor> &sensor);

  bool validate301SeriesStreamFrameRates(const std::map<stream_index_pair, int> &fps,
                                         std::string &message) const;

  void setupTopics();

  std::shared_ptr<ob::Config> buildPipelineConfig(const std::map<stream_index_pair, bool> &enabled,
                                                  bool configure_align_filter);
  bool isDepthRegistrationActive() const;
  void validateFrameAggregation(const std::map<stream_index_pair, bool> &enabled) const;

  void setupPublishers();

  void registerStreamStatus(const std::string &topic_name,
                            StreamStatusTracker::SubscriberCountFn subscriber_count);
  void removeStreamStatus(const std::string &topic_name);
  void recordStreamStatus(const std::string &topic_name, const ros::Time &stamp);
  std::string resolveStreamStatusTopic(const std::string &topic_name) const;
  std::string compressedStreamStatusTopic(const stream_index_pair &stream_index) const;

  void imageTransportSubscribedCallback(
      const stream_index_pair &stream_index,
      const image_transport::SingleSubscriberPublisher &subscriber);
  void imageTransportUnsubscribedCallback(
      const stream_index_pair &stream_index,
      const image_transport::SingleSubscriberPublisher &subscriber);
  void updateImageTransportSubscriberCount(
      const stream_index_pair &stream_index,
      const image_transport::SingleSubscriberPublisher &subscriber, bool connected);
  void refreshImageTransportSubscriberCounts();
  size_t getStreamStatusSubscriberCount(const std::string &topic_name) const;

  void publishDepthFiltersStatus();

  void publishLrmObstacleDistance(const ros::TimerEvent &event);

  orbbec_camera::DepthFilterState buildDepthFilterState(
      const std::string &filter_name, bool enabled,
      const std::shared_ptr<ob::Filter> &filter) const;
  orbbec_camera::DepthFilterState buildEnhancedDepthFilterState() const;

  static std::string normalizeDepthFilterName(const std::string &filter_name);

  static void appendDepthFilterParam(orbbec_camera::DepthFilterState &filter_state,
                                     const std::string &name, const std::string &value);

  void updateDepthFilterEnabledCache(const std::string &filter_name, bool enabled);

  bool applyNamedDepthFilterConfig(const std::string &filter_name, bool enabled,
                                   const std::vector<orbbec_camera::DepthFilterParam> &params,
                                   std::string &message);
  bool applyEnhancedDepthFilterConfig(bool enabled, const std::vector<float> &positional_params,
                                      const std::vector<orbbec_camera::DepthFilterParam> &params,
                                      std::string &message);
  bool validateEnhancedDepthFilterConfig(std::string &message) const;
  bool ensureEnhancedDepthFilter(std::string &message);
  void applyEnhancedDepthConfidenceThreshold();
  std::shared_ptr<ob::FrameSet> processEnhancedDepthFilter(
      const std::shared_ptr<ob::FrameSet> &frame_set);
  bool convertEnhancedDepthColorFrame(const std::shared_ptr<ob::FrameSet> &frame_set);
  void setupConfidencePublishers();
  void publishConfidenceFrame(const std::shared_ptr<ob::Frame> &confidence_frame);

  void syncSoftwareAlignment();

  // Global publisher management methods
  template <typename Method, typename... Args>
  auto bindSubscriberCallback(Method method, Args... args) {
    return [context = callback_context_, method, args...](const auto &) {
      context->invoke([&](OBCameraNode &node) { (node.*method)(args...); });
    };
  }
  image_transport::SubscriberStatusCallback bindImageTransportCallback(
      const stream_index_pair &stream_index, bool connected);
  void restoreSubscriberStreams();

  static image_transport::Publisher getGlobalImagePublisher(
      const std::string &topic_name, const image_transport::SubscriberStatusCallback &connect_cb,
      const image_transport::SubscriberStatusCallback &disconnect_cb,
      const ros::NodeHandle *publisher_nh = nullptr, const std::string &owner_namespace = "");
  static void releaseGlobalImagePublisher(const std::string &topic_name,
                                          const std::string &owner_namespace = "");
  static void initializeGlobalImageTransport();

  void setupDiagnosticUpdater();

  void diagnosticTemperature(diagnostic_updater::DiagnosticStatusWrapper &stat);

  void publishStaticTF(const ros::Time &t, const tf2::Vector3 &trans, const tf2::Quaternion &q,
                       const std::string &from, const std::string &to);

  void startStreams();

  void startIMUSyncStream();

  void startAccel();

  void startGyro();

  void startIMU(const stream_index_pair &stream_index);

  void stopStreams();

  void stopIMU(const stream_index_pair &stream_index);

  void stopIMU();

  void setDefaultIMUMessage(sensor_msgs::Imu &imu_msg);

  IMUInfo createIMUInfo(const stream_index_pair &stream_index);

  sensor_msgs::Imu createUnitIMUMessage(const IMUData &accel_data, const IMUData &gyro_data);

  void startStream(const stream_index_pair &stream_index);

  void stopStream(const stream_index_pair &stream_index);

  void imageSubscribedCallback(const stream_index_pair &stream_index);

  void imuSubscribedCallback(const stream_index_pair &stream_index);

  void imageUnsubscribedCallback(const stream_index_pair &stream_index);

  void imuUnsubscribedCallback(const stream_index_pair &stream_index);

  void pointCloudSubscribedCallback();

  void pointCloudUnsubscribedCallback();

  void coloredPointCloudSubscribedCallback();

  void coloredPointCloudUnsubscribedCallback();

  void calcAndPublishStaticTransform();

  void publishDynamicTransforms();

  void publishStaticTransforms();

  bool isGemini435LePID(uint32_t pid);

  bool isPublishMetaData(uint32_t pid);

  static bool isDabaiASeriesForHwD2C(uint32_t pid);

  static bool isLingBotSupportedPID(uint32_t pid);

  boost::optional<OBCameraParam> getCameraParam();

  boost::optional<OBCameraParam> getCameraDepthParam();

  boost::optional<OBCameraParam> getCameraColorParam();

  int getCameraParamIndex();

  void setupCameraInfo();

  // camera control services
  bool setMirrorCallback(std_srvs::SetBoolRequest &request, std_srvs::SetBoolResponse &response,
                         const stream_index_pair &stream_index);

  bool setFlipCallback(std_srvs::SetBoolRequest &request, std_srvs::SetBoolResponse &response,
                       const stream_index_pair &stream_index);

  bool setRotationCallback(SetInt32Request &request, SetInt32Response &response,
                           const stream_index_pair &stream_index);

  bool getExposureCallback(GetInt32Request &request, GetInt32Response &response,
                           const stream_index_pair &stream_index);

  bool setExposureCallback(SetInt32Request &request, SetInt32Response &response,
                           const stream_index_pair &stream_index);

  bool getGainCallback(GetInt32Request &request, GetInt32Response &response,
                       const stream_index_pair &stream_index);

  bool setAeRoiCallback(SetArraysRequest &request, SetArraysResponse &response,
                        const stream_index_pair &stream_index);

  bool setGainCallback(SetInt32Request &request, SetInt32Response &response,
                       const stream_index_pair &stream_index);

  bool getAutoWhiteBalanceCallback(GetInt32Request &request, GetInt32Response &response);

  bool setAutoWhiteBalanceCallback(SetInt32Request &request, SetInt32Response &response);

  bool getWhiteBalanceCallback(GetInt32Request &request, GetInt32Response &response);

  bool setWhiteBalanceCallback(SetInt32Request &request, SetInt32Response &response);

  bool getColorWbCtrlCallback(GetInt32Request &request, GetInt32Response &response);

  bool setColorWbCtrlCallback(SetInt32Request &request, SetInt32Response &response);

  bool getAeAwbStatusCallback(GetInt32Request &request, GetInt32Response &response);

  bool getAwbGainCallback(GetAwbGainRequest &request, GetAwbGainResponse &response);

  bool setAwbGainCallback(SetAwbGainRequest &request, SetAwbGainResponse &response);

  bool setAutoExposureCallback(std_srvs::SetBoolRequest &request,
                               std_srvs::SetBoolResponse &response,
                               const stream_index_pair &stream_index);

  bool getAutoExposureCallback(GetBoolRequest &request, GetBoolResponse &response,
                               const stream_index_pair &stream_index);

  bool setLaserCallback(std_srvs::SetBoolRequest &request, std_srvs::SetBoolResponse &response);

  bool setLdpEnableCallback(std_srvs::SetBoolRequest &request, std_srvs::SetBoolResponse &response);

  bool getLdpStatusCallback(GetBoolRequest &request, GetBoolResponse &response);

  bool setPtpConfigCallback(std_srvs::SetBoolRequest &request, std_srvs::SetBoolResponse &response);

  bool getPtpConfigCallback(GetBoolRequest &request, GetBoolResponse &response);

  bool sendSoftwareTriggerCallback(std_srvs::SetBoolRequest &request,
                                   std_srvs::SetBoolResponse &response);

  bool setFanWorkModeCallback(std_srvs::SetBoolRequest &request,
                              std_srvs::SetBoolResponse &response);

  bool setFloodCallback(std_srvs::SetBoolRequest &request, std_srvs::SetBoolResponse &response);

  bool getDeviceInfoCallback(GetDeviceInfoRequest &request, GetDeviceInfoResponse &response);

  bool getDeviceConfigCallback(GetDeviceConfigRequest &request, GetDeviceConfigResponse &response);

  bool getActionConfigCallback(GetActionConfigRequest &request, GetActionConfigResponse &response);

  bool setActionConfigCallback(SetActionConfigRequest &request, SetActionConfigResponse &response);

  bool getSDKVersionCallback(GetStringRequest &request, GetStringResponse &response);

  bool toggleSensorCallback(std_srvs::SetBoolRequest &request, std_srvs::SetBoolResponse &response,
                            const stream_index_pair &stream_index);

  bool saveImagesCallback(std_srvs::EmptyRequest &request, std_srvs::EmptyResponse &response);

  void saveImageToFile(const stream_index_pair &stream_index, const cv::Mat &raw_image,
                       const cv::Mat &image_to_save, const sensor_msgs::ImagePtr &image_msg,
                       const std::shared_ptr<ob::Frame> &frame);

  bool savePointCloudCallback(std_srvs::EmptyRequest &request, std_srvs::EmptyResponse &response);

  bool exportConfigJsonCallback(SetStringRequest &request, SetStringResponse &response);

  bool toggleSensor(const stream_index_pair &stream_index, bool enabled, std::string &msg);

  bool getCameraParamsCallback(orbbec_camera::GetCameraParamsRequest &request,
                               orbbec_camera::GetCameraParamsResponse &response);

  bool getSerialNumberCallback(GetStringRequest &request, GetStringResponse &response);

  bool getDeviceTypeCallback(GetStringRequest &request, GetStringResponse &response);

  bool getLrmMeasureDistanceCallback(GetInt32Request &request, GetInt32Response &response);

  bool getCameraInfoCallback(GetCameraInfoRequest &request, GetCameraInfoResponse &response,
                             const stream_index_pair &stream_index);

  bool resetCameraGainCallback(std_srvs::EmptyRequest &request, std_srvs::EmptyResponse &response,
                               const stream_index_pair &stream_index);

  bool resetCameraExposureCallback(std_srvs::EmptyRequest &request,
                                   std_srvs::EmptyResponse &response,
                                   const stream_index_pair &stream_index);

  bool resetCameraWhiteBalanceCallback(std_srvs::EmptyRequest &request,
                                       std_srvs::EmptyResponse &response);

  bool switchIRModeCallback(SetInt32Request &request, SetInt32Response &response);

  bool switchIRDataSourceChannelCallback(SetStringRequest &request, SetStringResponse &response);

  bool setFilterCallback(SetFilterRequest &request, SetFilterResponse &response);

  bool setWriteCustomerData(SetStringRequest &request, SetStringResponse &response);

  bool setReadCustomerData(GetStringRequest &request, GetStringResponse &response);

  bool getLaserStatusCallback(GetBoolRequest &request, GetBoolResponse &response);

  bool setPointCloudDecimationCallback(SetInt32Request &request, SetInt32Response &response);

  bool getPointCloudDecimationCallback(GetInt32Request &request, GetInt32Response &response);

  bool setDisparityRangeModeCallback(SetInt32Request &request, SetInt32Response &response);

  bool setDisparitySearchOffsetCallback(SetInt32Request &request, SetInt32Response &response);

  bool setSyncIoVoltageLevelCallback(SetInt32Request &request, SetInt32Response &response);

  void setAEReferenceStreamCallback(const SetStringRequest &request, SetStringResponse &response);

  void setAEStrategyCallback(const SetStringRequest &request, SetStringResponse &response);

  bool setStreamProfileCallback(SetStreamProfileRequest &request,
                                SetStreamProfileResponse &response);
  bool setImageRegistrationModeCallback(SetStringRequest &request, SetStringResponse &response);

  // Set ROI
  void setColorAutoExposureROI();
  void setDepthAutoExposureROI();

  void setDisparitySearchOffset();

  // interleave AE
  void init_interleave_mode();
  int init_interleave_hdr_param();
  int init_interleave_laser_param();

 private:
  ros::NodeHandle nh_;
  ros::NodeHandle nh_private_;
  ros::NodeHandle nh_rgb_;
  ros::NodeHandle nh_ir_;
  std::shared_ptr<ob::Device> device_ = nullptr;
  std::shared_ptr<ob::DeviceInfo> device_info_ = nullptr;
  std::atomic_bool is_running_{false};
  std::map<stream_index_pair, std::shared_ptr<ROSOBSensor>> sensors_;
  std::map<stream_index_pair, int> width_;
  std::map<stream_index_pair, int> height_;
  std::map<stream_index_pair, int> fps_;
  std::map<stream_index_pair, ob_format> format_;  // for open stream
  std::map<stream_index_pair, std::string> encoding_;
  std::map<stream_index_pair, cv::Mat> images_;
  std::map<stream_index_pair, int> image_format_;  // for cv_bridge
  std::map<stream_index_pair, int> unit_step_size_;
  std::map<stream_index_pair, bool> enable_stream_;
  bool enable_image_transport_plugins_ = true;
  std::map<stream_index_pair, std::shared_ptr<ob::StreamProfile>> stream_profile_;
  std::map<stream_index_pair, std::shared_ptr<ob::StreamProfileList>> supported_profiles_;
  std::map<stream_index_pair, std::string> stream_name_;
  std::map<stream_index_pair, std::atomic_bool> save_images_;
  std::map<stream_index_pair, int> save_images_count_;
  std::mutex save_images_mutex_;
  int max_save_images_count_ = 10;
  std::map<stream_index_pair, image_transport::Publisher> image_publishers_;
  std::map<stream_index_pair, ros::Publisher> raw_image_publishers_;
  std::map<stream_index_pair, ros::Publisher> compressed_image_publishers_;
  std::map<stream_index_pair, uint32_t> image_seq_;
  std::map<stream_index_pair, ros::Publisher> camera_info_publishers_;
  std::map<stream_index_pair, bool> frame_info_logged_;
  std::mutex frame_info_logged_mutex_;
  std::map<stream_index_pair, ob::Sensor::FrameCallback> frame_callback_;
  std::map<stream_index_pair, sensor_msgs::CameraInfo> camera_infos_;
  std::map<stream_index_pair, ros::Publisher> metadata_publishers_;
  std::map<std::string, std::shared_ptr<StreamStatusTracker>> stream_status_trackers_;
  std::map<std::string, size_t> image_transport_subscriber_counts_;
  mutable std::mutex stream_status_mutex_;

  // Persistent publisher cache to prevent plugin reloading
  struct ImagePublisherCallbacks {
    std::mutex mutex;
    image_transport::SubscriberStatusCallback connect;
    image_transport::SubscriberStatusCallback disconnect;

    void dispatch(const image_transport::SingleSubscriberPublisher &subscriber, bool connected);
  };
  struct CachedImagePublisher {
    // Scoped transports preserve the original NodeHandle's remappings and queue
    // across reconnects. Declare before publisher so it is destroyed last.
    std::shared_ptr<image_transport::ImageTransport> transport;
    image_transport::Publisher publisher;
    std::shared_ptr<ImagePublisherCallbacks> callbacks;
  };
  // Key: owner private namespace and original topic argument. A nodelet's local
  // remappings may differ even when its base topic is shared.
  using ImagePublisherKey = std::pair<std::string, std::string>;
  static std::map<ImagePublisherKey, CachedImagePublisher> global_image_publishers_;
  // Each camera generation has its own context. A callback copied before
  // rebinding cannot call the destroyed camera or its replacement.
  std::shared_ptr<CallbackContext<OBCameraNode>> callback_context_ =
      std::make_shared<CallbackContext<OBCameraNode>>();
  static std::shared_ptr<image_transport::ImageTransport> global_image_transport_;
  static std::shared_ptr<ros::NodeHandle> global_nh_;
  static std::mutex global_publisher_mutex_;
  std::map<stream_index_pair, ros::Publisher> imu_info_publishers_;
  std::map<stream_index_pair, ros::Publisher> depth_to_other_extrinsics_publishers_;
  std::map<stream_index_pair, OBExtrinsic> depth_to_other_extrinsics_;
  std::map<stream_index_pair, bool> image_flip_;
  std::map<stream_index_pair, bool> image_mirror_;
  std::map<stream_index_pair, bool> stream_started_;
  std::vector<int> compression_params_;
  ob::FormatConvertFilter format_convert_filter_;

  std::map<stream_index_pair, std::string> format_str_;
  std::map<stream_index_pair, std::string> frame_id_;
  std::map<stream_index_pair, std::string> optical_frame_id_;
  std::map<stream_index_pair, std::string> depth_aligned_frame_id_;
  std::map<stream_index_pair, int> default_gain_;
  std::map<stream_index_pair, int> default_exposure_;
  stream_index_pair base_stream_ = DEPTH;
  int default_white_balance_ = 0;
  std::string camera_link_frame_id_ = "camera_link";
  std::string camera_name_ = "camera";
  std::string accel_gyro_frame_id_ = "camera_accel_gyro_optical_frame";
  const std::string imu_frame_id_ = "camera_gyro_frame";
  std::map<stream_index_pair, ros::ServiceServer> get_exposure_srv_;
  std::map<stream_index_pair, ros::ServiceServer> set_exposure_srv_;
  std::map<stream_index_pair, ros::ServiceServer> set_ae_roi_srv_;
  std::map<stream_index_pair, ros::ServiceServer> reset_exposure_srv_;
  std::map<stream_index_pair, ros::ServiceServer> get_gain_srv_;
  std::map<stream_index_pair, ros::ServiceServer> set_gain_srv_;
  std::map<stream_index_pair, ros::ServiceServer> reset_gain_srv_;
  std::map<stream_index_pair, ros::ServiceServer> set_mirror_srv_;
  std::map<stream_index_pair, ros::ServiceServer> set_flip_srv_;
  std::map<stream_index_pair, ros::ServiceServer> set_rotation_srv_;
  std::map<stream_index_pair, ros::ServiceServer> toggle_sensor_srv_;
  std::map<stream_index_pair, ros::ServiceServer> set_auto_exposure_srv_;
  std::map<stream_index_pair, ros::ServiceServer> get_auto_exposure_srv_;
  std::map<stream_index_pair, ros::ServiceServer> get_camera_info_srv_;
  ros::ServiceServer get_sdk_version_srv_;
  ros::ServiceServer get_device_config_srv_;
  ros::ServiceServer get_action_config_srv_;
  ros::ServiceServer set_action_config_srv_;
  ros::ServiceServer get_device_info_srv_;
  ros::ServiceServer set_laser_srv_;
  ros::ServiceServer set_flood_srv_;
  ros::ServiceServer set_ldp_srv_;
  ros::ServiceServer get_ldp_status_srv_;
  ros::ServiceServer set_fan_work_mode_srv_;
  ros::ServiceServer get_auto_white_balance_srv_;
  ros::ServiceServer set_auto_white_balance_srv_;
  ros::ServiceServer get_white_balance_srv_;
  ros::ServiceServer set_white_balance_srv_;
  ros::ServiceServer get_color_wb_ctrl_srv_;
  ros::ServiceServer set_color_wb_ctrl_srv_;
  ros::ServiceServer reset_white_balance_srv_;
  ros::ServiceServer get_ae_awb_status_srv_;
  ros::ServiceServer get_awb_gain_srv_;
  ros::ServiceServer set_awb_gain_srv_;
  ros::ServiceServer get_serial_number_srv_;
  ros::ServiceServer get_camera_params_srv_;
  ros::ServiceServer get_device_type_srv_;
  ros::ServiceServer save_point_cloud_srv_;
  ros::ServiceServer save_images_srv_;
  ros::ServiceServer export_config_json_srv_;
  ros::ServiceServer switch_ir_mode_srv_;
  ros::ServiceServer switch_ir_data_source_channel_srv_;
  ros::ServiceServer get_lrm_measure_distance_srv_;
  ros::ServiceServer set_filter_srv_;
  ros::ServiceServer get_user_id_srv_;
  ros::ServiceServer set_user_id_srv_;
  ros::ServiceServer set_write_customerdata_srv_;
  ros::ServiceServer set_read_customerdata_srv_;
  ros::ServiceServer set_ptp_config_srv_;
  ros::ServiceServer get_ptp_config_srv_;
  ros::ServiceServer send_software_trigger_srv_;
  ros::ServiceServer get_laser_status_srv_;
  ros::ServiceServer set_point_cloud_decimation_srv_;
  ros::ServiceServer get_point_cloud_decimation_srv_;
  ros::ServiceServer set_disparity_range_mode_srv_;
  ros::ServiceServer set_disparity_search_offset_srv_;
  ros::ServiceServer set_sync_io_voltage_level_srv_;
  ros::ServiceServer set_ae_reference_stream_srv_;
  ros::ServiceServer set_ae_strategy_srv_;
  ros::ServiceServer set_stream_profile_srv_;
  ros::ServiceServer set_image_registration_mode_srv_;
  ros::ServiceServer get_color_queue_stats_srv_;

  bool publish_tf_ = true;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_ = nullptr;
  std::shared_ptr<tf2_ros::TransformBroadcaster> dynamic_tf_broadcaster_ = nullptr;
  std::vector<geometry_msgs::TransformStamped> static_tf_msgs_;
  std::shared_ptr<std::thread> tf_thread_ = nullptr;
  std::condition_variable tf_cv_;
  double tf_publish_rate_ = 10.0;
  bool depth_registration_ = false;
  bool enable_frame_sync_ = false;
  std::recursive_mutex device_lock_;
  std::shared_mutex stream_toggle_mutex_;
  std::mutex depth_filter_mutex_;
  std::shared_ptr<camera_info_manager::CameraInfoManager> color_camera_info_manager_ = nullptr;
  std::shared_ptr<camera_info_manager::CameraInfoManager> ir_camera_info_manager_ = nullptr;
  std::vector<std::shared_ptr<ob::Filter>> depth_filter_list_;
  std::vector<std::shared_ptr<ob::Filter>> color_filter_list_;
  std::vector<std::shared_ptr<ob::Filter>> left_color_filter_list_;
  std::vector<std::shared_ptr<ob::Filter>> right_color_filter_list_;
  std::vector<std::shared_ptr<ob::Filter>> ir_filter_list_;
  std::vector<std::shared_ptr<ob::Filter>> left_ir_filter_list_;
  std::vector<std::shared_ptr<ob::Filter>> right_ir_filter_list_;
  std::string ir_info_uri_;
  std::string color_info_uri_;
  std::string colorizer_mode_ = "none";
  bool enable_d2c_viewer_ = false;
  std::shared_ptr<D2CViewer> d2c_viewer_ = nullptr;
  bool enable_pipeline_ = false;
  std::shared_ptr<ob::Pipeline> pipeline_ = nullptr;
  std::shared_ptr<ob::Config> pipeline_config_ = nullptr;
  ros::Publisher depth_cloud_pub_;
  ros::Publisher depth_registered_cloud_pub_;
  image_transport::Publisher depth_unaligned_publisher_;
  ros::Publisher depth_unaligned_raw_publisher_;
  sensor_msgs::PointCloud2 cloud_msg_;
  std::recursive_mutex cloud_mutex_;
  std::atomic_bool pipeline_started_{false};
  bool enable_point_cloud_ = false;
  bool enable_colored_point_cloud_ = false;
  int point_cloud_decimation_filter_factor_ = 1;
  std::atomic_bool save_point_cloud_{false};
  std::atomic_bool save_colored_point_cloud_{false};
  boost::optional<OBCameraParam> camera_params_;
  bool is_initialized_ = false;
  bool enable_soft_filter_ = true;
  bool enable_color_auto_exposure_ = true;
  bool enable_color_auto_exposure_priority_ = false;
  bool color_anti_flicker_ = false;
  bool enable_color_auto_white_balance_ = true;
  int color_backlight_compensation_ = false;
  std::string color_powerline_freq_;
  bool enable_color_decimation_filter_ = false;
  int color_decimation_filter_scale_ = -1;
  bool enable_left_color_decimation_filter_ = false;
  int left_color_decimation_filter_scale_ = -1;
  bool enable_right_color_decimation_filter_ = false;
  int right_color_decimation_filter_scale_ = -1;
  // color ae roi
  int color_ae_roi_left_ = -1;
  int color_ae_roi_top_ = -1;
  int color_ae_roi_right_ = -1;
  int color_ae_roi_bottom_ = -1;
  int color_ae_roi_last_width_ = -1;
  int color_ae_roi_last_height_ = -1;
  int color_exposure_ = -1;
  int color_gain_ = -1;
  int color_mjpeg_quality_ = -1;
  int color_brightness_ = -1;
  int color_roi_brightness_ = -1;
  int color_sharpness_ = -1;
  int color_gamma_ = -1;
  int color_white_balance_ = -1;
  int color_saturation_ = -1;
  int color_contrast_ = -1;
  int color_hue_ = -1;
  int color_ae_max_exposure_ = -1;
  int color_ae_max_gain_ = -1;
  int color_denoising_level_ = -1;
  bool enable_ir_auto_exposure_ = true;
  bool enable_depth_scale_ = true;
  bool enable_depth_auto_exposure_priority_ = false;
  // depth ae roi
  int depth_ae_roi_left_ = -1;
  int depth_ae_roi_top_ = -1;
  int depth_ae_roi_right_ = -1;
  int depth_ae_roi_bottom_ = -1;
  int depth_ae_roi_last_width_ = -1;
  int depth_ae_roi_last_height_ = -1;
  int mean_intensity_set_point_ = -1;
  int depth_brightness_ = -1;
  int depth_exposure_ = -1;
  int depth_gain_ = -1;
  int ir_exposure_ = -1;
  int ir_gain_ = -1;
  int ir_brightness_ = -1;
  bool enable_right_ir_sequence_id_filter_ = false;
  int right_ir_sequence_id_filter_id_ = -1;
  bool enable_left_ir_sequence_id_filter_ = false;
  int left_ir_sequence_id_filter_id_ = -1;
  int ir_ae_max_exposure_ = -1;
  bool enable_ir_long_exposure_ = false;
  std::string depth_filter_config_;
  bool enable_depth_filter_ = false;

  // Only for Gemini2 device
  std::string disparity_to_depth_mode_;
  std::string depth_work_mode_;
  std::string preset_resolution_config_;
  OBMultiDeviceSyncMode sync_mode_ = OB_MULTI_DEVICE_SYNC_MODE_STANDALONE;
  std::string sync_mode_str_;
  int depth_delay_us_ = 0;
  int color_delay_us_ = 0;
  int trigger2image_delay_us_ = 0;
  int trigger_out_delay_us_ = 0;
  bool trigger_out_enabled_ = false;
  bool software_trigger_enabled_ = false;
  bool enable_ptp_config_ = false;
  int frames_per_trigger_ = 1;
  int software_trigger_period_ = 33;
  std::string depth_precision_str_;
  OB_DEPTH_PRECISION_LEVEL depth_precision_level_ = OB_PRECISION_1MM;
  // IMU
  std::map<stream_index_pair, ros::Publisher> imu_publishers_;
  std::map<stream_index_pair, std::string> imu_rate_;
  std::map<stream_index_pair, std::string> imu_range_;
  std::map<stream_index_pair, std::string> imu_qos_;
  std::map<stream_index_pair, bool> imu_started_;
  std::map<stream_index_pair, std::shared_ptr<ob::Sensor>> imu_sensor_;
  double linear_accel_cov_ = 0.0001;
  double angular_vel_cov_ = 0.0001;
  std::deque<IMUData> imu_history_;
  IMUData accel_data_{ACCEL, {0, 0, 0}, -1.0};
  bool enable_accel_data_correction_ = true;
  bool enable_gyro_data_correction_ = true;

  int imu_max_frames_per_packet_ = -1;
  bool enable_sync_output_accel_gyro_ = false;
  std::shared_ptr<ob::Pipeline> imuPipeline_ = nullptr;
  ros::Publisher imu_gyro_accel_publisher_;
  bool imu_sync_output_start_ = false;

  // mjpeg decoder
  std::shared_ptr<JPEGDecoder> mjpeg_decoder_ = nullptr;
  std::shared_ptr<JPEGDecoder> jpeg_decoder_left_ = nullptr;
  std::shared_ptr<JPEGDecoder> jpeg_decoder_right_ = nullptr;
  uint8_t *rgb_buffer_ = nullptr;
  uint8_t *rgb_buffer_left_ = nullptr;
  uint8_t *rgb_buffer_right_ = nullptr;
  size_t rgb_buffer_size_ = 0;
  size_t rgb_buffer_left_size_ = 0;
  size_t rgb_buffer_right_size_ = 0;
  std::atomic_bool rgb_is_decoded_{false};
  std::atomic_bool rgb_left_is_decoded_{false};
  std::atomic_bool rgb_right_is_decoded_{false};

  struct QueuedColorFrame {
    std::shared_ptr<ob::FrameSet> frame_set;
    std::chrono::steady_clock::time_point enqueue_time;
  };
  struct ColorQueueStats {
    size_t max_queue_size = 0;
    uint64_t overflow_count = 0;
    double max_queue_wait_ms = 0.0;
  };
  struct ColorQueueStatsSnapshot {
    int capacity_frames = 0;
    size_t queue_size = 0;
    size_t max_queue_size = 0;
    uint64_t overflow_count = 0;
    double oldest_queue_wait_ms = 0.0;
    double max_queue_wait_ms = 0.0;
  };
  using ColorFrameQueue = std::queue<QueuedColorFrame>;
  void enqueueColorFrame(ColorFrameQueue &queue, std::mutex &mutex,
                         std::condition_variable &condition_variable, ColorQueueStats &stats,
                         int capacity_frames, const std::shared_ptr<ob::FrameSet> &frame_set,
                         const char *queue_name);
  ColorQueueStatsSnapshot getColorQueueStats(ColorFrameQueue &queue, std::mutex &mutex,
                                             ColorQueueStats &stats, int capacity_frames,
                                             bool reset);

  // For color
  ColorFrameQueue colorFrameQueue_;
  ColorQueueStats colorFrameQueueStats_;
  int color_frame_queue_max_frames_ = 1;
  std::shared_ptr<std::thread> colorFrameThread_ = nullptr;
  std::atomic_bool stop_color_frame_threads_{false};
  std::mutex colorFrameMtx_;
  std::condition_variable colorFrameCV_;
  // For left color
  ColorFrameQueue leftColorFrameQueue_;
  ColorQueueStats leftColorFrameQueueStats_;
  int left_color_frame_queue_max_frames_ = 1;
  std::shared_ptr<std::thread> leftColorFrameThread_ = nullptr;
  std::mutex leftColorFrameMtx_;
  std::condition_variable leftColorFrameCV_;
  // For right color
  ColorFrameQueue rightColorFrameQueue_;
  ColorQueueStats rightColorFrameQueueStats_;
  int right_color_frame_queue_max_frames_ = 1;
  std::shared_ptr<std::thread> rightColorFrameThread_ = nullptr;
  std::mutex rightColorFrameMtx_;
  std::condition_variable rightColorFrameCV_;
  // ordered point cloud
  bool ordered_pc_ = false;
  std::string device_preset_ = "";
  std::string device_preset_version_ = "";
  std::string color_preset_ = "";
  // filter switch
  bool enable_decimation_filter_ = false;
  bool enable_hdr_merge_ = false;
  bool enable_sequenced_filter_ = false;
  bool enable_disparity_to_depth_ = true;
  bool enable_threshold_filter_ = false;
  bool enable_hardware_noise_removal_filter_ = true;
  bool enable_noise_removal_filter_ = true;
  bool enable_spatial_filter_ = true;
  bool enable_temporal_filter_ = false;
  bool enable_hole_filling_filter_ = false;
  bool enable_spatial_fast_filter_ = false;
  bool enable_spatial_moderate_filter_ = false;
  bool enable_edge_noise_removal_filter_ = false;
  bool enable_false_positive_filter_ = false;
  bool enable_mgc_noise_removal_filter_ = false;
  bool enable_lut_noise_removal_filter_ = false;
  bool enable_disp_outliers_filter_ = false;
  // filter params
  int disp_outliers_filter_search_mode_ = -1;
  int decimation_filter_scale_range_ = -1;
  int sequence_id_filter_id_ = -1;
  int threshold_filter_max_ = -1;
  int threshold_filter_min_ = -1;
  float hardware_noise_removal_filter_threshold_ = -1.0;
  int noise_removal_filter_min_diff_ = -1;
  int noise_removal_filter_max_size_ = -1;
  float spatial_filter_alpha_ = -1.0;
  int spatial_filter_diff_threshold_ = -1;
  int spatial_filter_magnitude_ = -1;
  int spatial_filter_radius_ = -1;
  float temporal_filter_diff_threshold_ = -1.0;
  float temporal_filter_weight_ = -1.0;
  int hdr_merge_exposure_1_ = -1;
  int hdr_merge_gain_1_ = -1;
  int hdr_merge_exposure_2_ = -1;
  int hdr_merge_gain_2_ = -1;
  int spatial_fast_filter_radius_ = -1;
  int spatial_moderate_filter_diff_threshold_ = -1;
  int spatial_moderate_filter_magnitude_ = -1;
  int spatial_moderate_filter_radius_ = -1;
  std::string hole_filling_filter_mode_;
  ros::Publisher depth_filters_status_pub_;
  nlohmann::json filter_status_;
  ros::Timer lrm_obstacle_distance_timer_;
  ros::Publisher lrm_obstacle_distance_pub_;
  std::shared_ptr<diagnostic_updater::Updater> diagnostic_updater_ = nullptr;
  double diagnostics_frequency_ = 0.0;
  std::shared_ptr<std::thread> diagnostics_thread_ = nullptr;
  bool enable_laser_ = true;
  std::string align_mode_ = "HW";
  std::shared_ptr<ob::Align> align_filter_ = nullptr;
  std::shared_ptr<ob::EnhancedDepthFilter> enhanced_depth_filter_ = nullptr;
  ob::FormatConvertFilter enhanced_depth_format_convert_filter_;
  std::mutex enhanced_depth_filter_mutex_;
  std::atomic_bool enable_enhanced_depth_{false};
  std::string enhanced_depth_model_path_;
  int enhanced_depth_confidence_threshold_ = -1;
  ros::Publisher confidence_image_publisher_;
  cv::Mat confidence_image_;
  OBStreamType align_target_stream_ = OB_STREAM_COLOR;
  bool retry_on_usb3_detection_failure_ = false;
  bool enable_color_hdr_ = false;
  int laser_energy_level_ = -1;
  bool enable_ldp_ = true;
  bool enable_lrm_obstacle_distance_publish_ = false;
  double lrm_obstacle_distance_publish_rate_ = 10.0;
  ob::PointCloudFilter depth_point_cloud_filter_;
  ob::PointCloudFilter color_point_cloud_filter_;
  boost::optional<OBCalibrationParam> calibration_param_;
  boost::optional<OBXYTables> xy_tables_;
  float *xy_table_data_ = nullptr;
  uint32_t xy_table_data_size_ = 0;
  uint8_t *rgb_point_cloud_buffer_ = nullptr;
  uint32_t rgb_point_cloud_buffer_size_ = 0;
  ros::Publisher sdk_version_pub_;
  bool enable_heartbeat_ = false;
  bool enable_firmware_log_ = false;
  int monitor_poll_interval_sec_ = -1;
  bool enable_fps_boost_ = false;
  std::map<stream_index_pair, bool> enable_undistortion_;
  std::shared_ptr<ob::UnDistortionFilter> hw_d2c_color_undistortion_filter_;
  bool hw_d2c_color_undistortion_configured_ = false;
  bool has_first_color_frame_ = false;
  // rotation degree
  std::map<stream_index_pair, int> image_rotation_;
  std::string time_domain_ = "global";
  std::string exposure_range_mode_;
  std::string load_config_json_file_path_ = "";
  std::string export_config_json_file_path_ = "";
  bool config_json_loaded_ = false;
  std::set<std::string> initial_ros_params_;
  bool enable_sync_host_time_ = true;
  bool is_playback_device_ = false;
  ros::Timer sync_host_time_timer_;
  ros::Timer software_trigger_timer_;

  int disparity_range_mode_ = -1;
  int disparity_search_offset_ = -1;
  bool disparity_offset_config_ = false;
  int offset_index0_ = -1;
  int offset_index1_ = -1;
  int sync_io_voltage_level_ = -1;

  // interleave AE
  std::string interleave_ae_mode_;  // hdr or laser
  bool interleave_frame_enable_ = false;
  bool interleave_skip_enable_ = false;
  int interleave_skip_index_ = -1;

  // hdr and laser interleave params
  int hdr_index1_laser_control_ = -1;
  int hdr_index1_depth_exposure_ = -1;
  int hdr_index1_depth_gain_ = -1;
  int hdr_index1_ir_brightness_ = -1;
  int hdr_index1_ir_ae_max_exposure_ = -1;
  int hdr_index0_laser_control_ = -1;
  int hdr_index0_depth_exposure_ = -1;
  int hdr_index0_depth_gain_ = -1;
  int hdr_index0_ir_brightness_ = -1;
  int hdr_index0_ir_ae_max_exposure_ = -1;

  int laser_index1_laser_control_ = -1;
  int laser_index1_depth_exposure_ = -1;
  int laser_index1_depth_gain_ = -1;
  int laser_index1_ir_brightness_ = -1;
  int laser_index1_ir_ae_max_exposure_ = -1;
  int laser_index0_laser_control_ = -1;
  int laser_index0_depth_exposure_ = -1;
  int laser_index0_depth_gain_ = -1;
  int laser_index0_ir_brightness_ = -1;
  int laser_index0_ir_ae_max_exposure_ = -1;

  std::string frame_aggregate_mode_;
  bool is_cleaned_ = false;

  bool enable_frame_drop_log_ = false;
  std::string frame_timestamp_csv_file_;
  std::unique_ptr<TimestampCsvLogger> timestamp_csv_logger_{nullptr};

  std::string intra_camera_sync_reference_ = "";
  std::string ae_reference_stream_;
  std::string ae_strategy_;

  int depth_decimation_factor_ = 1;
  int left_ir_decimation_factor_ = 1;
  int right_ir_decimation_factor_ = 1;
};

}  // namespace orbbec_camera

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
#include <algorithm>
#include <boost/locale/encoding_utf.hpp>
#include <cctype>

namespace orbbec_camera {

namespace {

// The legacy SDK read API copies the complete record and only reports its size afterwards.
constexpr size_t kMaxCustomerDataSize = 65532;

std::string readCustomerData(const std::shared_ptr<ob::Device>& device) {
  std::string data(kMaxCustomerDataSize, '\0');
  uint32_t size = 0;
  device->readCustomerData(data.data(), &size);
  if (size > data.size()) {
    throw std::runtime_error("Invalid customer data length");
  }
  data.resize(size);
  return data;
}

bool isGemini330SeriesForDisparity(uint32_t pid) {
  return pid == GEMINI_335_PID || pid == GEMINI_336_PID || pid == GEMINI_330_PID ||
         pid == GEMINI_335L_PID || pid == GEMINI_336L_PID || pid == GEMINI_330L_PID ||
         pid == GEMINI_335LG_PID || pid == GEMINI_335LE_PID || pid == GEMINI_338_PID ||
         pid == GEMINI_338L_PID || pid == GEMINI_338LE_PID || pid == GEMINI_338LG_PID ||
         pid == GEMINI_331L_PID;
}

bool isSupportedDisparityResolutionForPid(uint32_t pid, int width, int height) {
  if (pid == GEMINI_335LE_PID || pid == GEMINI_338LE_PID) {
    return (width == 1280 && height == 800) || (width == 640 && height == 400) ||
           (width == 424 && height == 266) || (width == 320 && height == 200);
  }

  return (width == 1280 && height == 800) || (width == 1280 && height == 720) ||
         (width == 640 && height == 400) || (width == 424 && height == 266);
}

std::string getDisparityResolutionHintByPid(uint32_t pid) {
  if (pid == GEMINI_335LE_PID || pid == GEMINI_338LE_PID) {
    return "Supported resolutions for the current device: 1280x800/640x400/424x266/320x200";
  }

  return "Supported resolutions for the current device: "
         "1280x800/1280x720/640x400/424x266";
}

bool setDisparityServiceFailure(SetInt32Response& response, const std::string& message) {
  response.success = false;
  response.message = message;
  ROS_INFO_STREAM(message);
  return true;
}

std::string alignTargetStreamToString(OBStreamType stream_type) {
  switch (stream_type) {
    case OB_STREAM_COLOR:
      return "COLOR";
    case OB_STREAM_DEPTH:
      return "DEPTH";
    default:
      return "UNKNOWN";
  }
}

std::string disparityToDepthModeToString(bool hardware_enabled, bool software_enabled) {
  if (hardware_enabled) {
    return "HW";
  }
  if (software_enabled) {
    return "SW";
  }
  return "disable";
}

bool isPropertySupported(const std::shared_ptr<ob::Device>& device, OBPropertyID property_id,
                         OBPermissionType permission) {
  if (!device) {
    return false;
  }
  try {
    return device->isPropertySupported(property_id, permission);
  } catch (...) {
    return false;
  }
}

bool isPropertyReadable(const std::shared_ptr<ob::Device>& device, OBPropertyID property_id) {
  return isPropertySupported(device, property_id, OB_PERMISSION_READ) ||
         isPropertySupported(device, property_id, OB_PERMISSION_READ_WRITE);
}

bool isPropertyWritable(const std::shared_ptr<ob::Device>& device, OBPropertyID property_id) {
  return isPropertySupported(device, property_id, OB_PERMISSION_WRITE) ||
         isPropertySupported(device, property_id, OB_PERMISSION_READ_WRITE);
}

}  // namespace

void OBCameraNode::setupCameraCtrlServices() {
  using std_srvs::SetBool;
  get_color_queue_stats_srv_ =
      advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
          "/" + camera_name_ + "/get_color_queue_stats",
          [this](std_srvs::SetBoolRequest& request, std_srvs::SetBoolResponse& response) {
            return this->getColorQueueStatsCallback(request, response);
          });
  for (const auto& stream_index : IMAGE_STREAMS) {
    if (!enable_stream_[stream_index]) {
      ROS_DEBUG_STREAM("Stream " << stream_name_[stream_index] << " is disabled.");
      continue;
    }
    auto stream_name = stream_name_[stream_index];
    std::string service_name = "/" + camera_name_ + "/" + "get_" + stream_name + "_exposure";
    get_exposure_srv_[stream_index] = advertiseCameraService<GetInt32Request, GetInt32Response>(
        service_name, [this, stream_index](GetInt32Request& request, GetInt32Response& response) {
          response.success = this->getExposureCallback(request, response, stream_index);
          return response.success;
        });
    service_name = "/" + camera_name_ + "/" + "set_" + stream_name + "_exposure";
    set_exposure_srv_[stream_index] = advertiseCameraService<SetInt32Request, SetInt32Response>(
        service_name, [this, stream_index](SetInt32Request& request, SetInt32Response& response) {
          response.success = this->setExposureCallback(request, response, stream_index);
          return response.success;
        });
    service_name = "/" + camera_name_ + "/" + "set_" + stream_name + "_ae_roi";
    set_ae_roi_srv_[stream_index] = advertiseCameraService<SetArraysRequest, SetArraysResponse>(
        service_name, [this, stream_index](SetArraysRequest& request, SetArraysResponse& response) {
          this->setAeRoiCallback(request, response, stream_index);
          return true;
        });
    service_name = "/" + camera_name_ + "/" + "reset_" + stream_name + "_exposure";
    reset_exposure_srv_[stream_index] =
        advertiseCameraService<std_srvs::EmptyRequest, std_srvs::EmptyResponse>(
            service_name, [this, stream_index](std_srvs::EmptyRequest& request,
                                               std_srvs::EmptyResponse& response) {
              return this->resetCameraExposureCallback(request, response, stream_index);
            });
    service_name = "/" + camera_name_ + "/" + "get_" + stream_name + "_gain";
    get_gain_srv_[stream_index] = advertiseCameraService<GetInt32Request, GetInt32Response>(
        service_name, [this, stream_index](GetInt32Request& request, GetInt32Response& response) {
          response.success = this->getGainCallback(request, response, stream_index);
          return response.success;
        });
    service_name = "/" + camera_name_ + "/" + "set_" + stream_name + "_gain";
    set_gain_srv_[stream_index] = advertiseCameraService<SetInt32Request, SetInt32Response>(
        service_name, [this, stream_index](SetInt32Request& request, SetInt32Response& response) {
          response.success = this->setGainCallback(request, response, stream_index);
          return response.success;
        });
    service_name = "/" + camera_name_ + "/" + "reset_" + stream_name + "_gain";
    reset_gain_srv_[stream_index] =
        advertiseCameraService<std_srvs::EmptyRequest, std_srvs::EmptyResponse>(
            service_name, [this, stream_index](std_srvs::EmptyRequest& request,
                                               std_srvs::EmptyResponse& response) {
              return this->resetCameraGainCallback(request, response, stream_index);
            });
    service_name = "/" + camera_name_ + "/" + "set_" + stream_name + "_mirror";
    set_mirror_srv_[stream_index] =
        advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
            service_name, [this, stream_index](std_srvs::SetBoolRequest& request,
                                               std_srvs::SetBoolResponse& response) {
              response.success = this->setMirrorCallback(request, response, stream_index);
              return response.success;
            });
    service_name = "/" + camera_name_ + "/" + "set_" + stream_name + "_flip";
    set_flip_srv_[stream_index] =
        advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
            service_name, [this, stream_index](std_srvs::SetBoolRequest& request,
                                               std_srvs::SetBoolResponse& response) {
              response.success = this->setFlipCallback(request, response, stream_index);
              return response.success;
            });
    service_name = "/" + camera_name_ + "/" + "set_" + stream_name + "_rotation";
    set_rotation_srv_[stream_index] = advertiseCameraService<SetInt32Request, SetInt32Response>(
        service_name, [this, stream_index](SetInt32Request& request, SetInt32Response& response) {
          response.success = this->setRotationCallback(request, response, stream_index);
          return response.success;
        });
    service_name = "/" + camera_name_ + "/" + "set_" + stream_name + "_auto_exposure";
    set_auto_exposure_srv_[stream_index] =
        advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
            service_name, [this, stream_index](std_srvs::SetBoolRequest& request,
                                               std_srvs::SetBoolResponse& response) {
              response.success = this->setAutoExposureCallback(request, response, stream_index);
              return response.success;
            });
    service_name = "/" + camera_name_ + "/" + "get_" + stream_name + "_auto_exposure";
    get_auto_exposure_srv_[stream_index] = advertiseCameraService<GetBoolRequest, GetBoolResponse>(
        service_name, [this, stream_index](GetBoolRequest& request, GetBoolResponse& response) {
          response.success = this->getAutoExposureCallback(request, response, stream_index);
          return response.success;
        });
    service_name = "/" + camera_name_ + "/" + "toggle_" + stream_name;
    toggle_sensor_srv_[stream_index] =
        advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
            service_name, [this, stream_index](std_srvs::SetBoolRequest& request,
                                               std_srvs::SetBoolResponse& response) {
              return this->toggleSensorCallback(request, response, stream_index);
            });
    service_name = "/" + camera_name_ + "/" + "get_" + stream_name + "_camera_info";
    get_camera_info_srv_[stream_index] =
        advertiseCameraService<GetCameraInfoRequest, GetCameraInfoResponse>(
            service_name,
            [this, stream_index](GetCameraInfoRequest& request, GetCameraInfoResponse& response) {
              response.success = this->getCameraInfoCallback(request, response, stream_index);
              return response.success;
            });
  }
  get_auto_white_balance_srv_ = advertiseCameraService<GetInt32Request, GetInt32Response>(
      "/" + camera_name_ + "/" + "get_auto_white_balance",
      [this](GetInt32Request& request, GetInt32Response& response) {
        response.success = this->getAutoWhiteBalanceCallback(request, response);
        return response.success;
      });
  set_auto_white_balance_srv_ = advertiseCameraService<SetInt32Request, SetInt32Response>(
      "/" + camera_name_ + "/" + "set_auto_white_balance",
      [this](SetInt32Request& request, SetInt32Response& response) {
        response.success = this->setAutoWhiteBalanceCallback(request, response);
        return response.success;
      });
  get_white_balance_srv_ = advertiseCameraService<GetInt32Request, GetInt32Response>(
      "/" + camera_name_ + "/" + "get_white_balance",
      [this](GetInt32Request& request, GetInt32Response& response) {
        response.success = this->getWhiteBalanceCallback(request, response);
        return response.success;
      });
  set_white_balance_srv_ = advertiseCameraService<SetInt32Request, SetInt32Response>(
      "/" + camera_name_ + "/" + "set_white_balance",
      [this](SetInt32Request& request, SetInt32Response& response) {
        response.success = this->setWhiteBalanceCallback(request, response);
        return response.success;
      });
  if (isPropertyReadable(device_, OB_PROP_COLOR_WB_CTRL_INT)) {
    get_color_wb_ctrl_srv_ = advertiseCameraService<GetInt32Request, GetInt32Response>(
        "/" + camera_name_ + "/get_color_wb_ctrl",
        [this](GetInt32Request& request, GetInt32Response& response) {
          return this->getColorWbCtrlCallback(request, response);
        });
  }
  if (isPropertyWritable(device_, OB_PROP_COLOR_WB_CTRL_INT)) {
    set_color_wb_ctrl_srv_ = advertiseCameraService<SetInt32Request, SetInt32Response>(
        "/" + camera_name_ + "/set_color_wb_ctrl",
        [this](SetInt32Request& request, SetInt32Response& response) {
          return this->setColorWbCtrlCallback(request, response);
        });
  }
  if (isPropertyReadable(device_, OB_PROP_COLOR_AE_AWB_STAT_INT)) {
    get_ae_awb_status_srv_ = advertiseCameraService<GetInt32Request, GetInt32Response>(
        "/" + camera_name_ + "/" + "get_color_ae_awb_status",
        [this](GetInt32Request& request, GetInt32Response& response) {
          response.success = this->getAeAwbStatusCallback(request, response);
          return response.success;
        });
  }
  if (isPropertyReadable(device_, OB_STRUCT_COLOR_AWB_GAIN)) {
    get_awb_gain_srv_ = advertiseCameraService<GetAwbGainRequest, GetAwbGainResponse>(
        "/" + camera_name_ + "/" + "get_color_awb_gain",
        [this](GetAwbGainRequest& request, GetAwbGainResponse& response) {
          response.success = this->getAwbGainCallback(request, response);
          return response.success;
        });
  }
  if (isPropertyWritable(device_, OB_STRUCT_COLOR_AWB_GAIN)) {
    set_awb_gain_srv_ = advertiseCameraService<SetAwbGainRequest, SetAwbGainResponse>(
        "/" + camera_name_ + "/" + "set_color_awb_gain",
        [this](SetAwbGainRequest& request, SetAwbGainResponse& response) {
          response.success = this->setAwbGainCallback(request, response);
          return response.success;
        });
  }
  reset_white_balance_srv_ =
      advertiseCameraService<std_srvs::EmptyRequest, std_srvs::EmptyResponse>(
          "/" + camera_name_ + "/" + "reset_white_balance",
          [this](std_srvs::EmptyRequest& request, std_srvs::EmptyResponse& response) {
            return this->resetCameraWhiteBalanceCallback(request, response);
          });
  if (isPropertyReadable(device_, OB_DEVICE_PTP_CLOCK_SYNC_ENABLE_BOOL) &&
      isPropertyWritable(device_, OB_DEVICE_PTP_CLOCK_SYNC_ENABLE_BOOL)) {
    set_ptp_config_srv_ =
        advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
            "/" + camera_name_ + "/" + "set_ptp_config",
            [this](std_srvs::SetBoolRequest& request, std_srvs::SetBoolResponse& response) {
              response.success = this->setPtpConfigCallback(request, response);
              return response.success;
            });
  }
  if (isPropertyReadable(device_, OB_DEVICE_PTP_CLOCK_SYNC_ENABLE_BOOL)) {
    get_ptp_config_srv_ = advertiseCameraService<GetBoolRequest, GetBoolResponse>(
        "/" + camera_name_ + "/" + "get_ptp_config",
        [this](GetBoolRequest& request, GetBoolResponse& response) {
          response.success = this->getPtpConfigCallback(request, response);
          return response.success;
        });
  }
  send_software_trigger_srv_ =
      advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
          "/" + camera_name_ + "/" + "send_software_trigger",
          [this](std_srvs::SetBoolRequest& request, std_srvs::SetBoolResponse& response) {
            return this->sendSoftwareTriggerCallback(request, response);
          });
  if (isPropertyWritable(device_, OB_PROP_FAN_WORK_MODE_INT)) {
    set_fan_work_mode_srv_ =
        advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
            "/" + camera_name_ + "/" + "set_fan_work_mode",
            [this](std_srvs::SetBoolRequest& request, std_srvs::SetBoolResponse& response) {
              response.success = this->setFanWorkModeCallback(request, response);
              return response.success;
            });
  }
  if (isPropertyWritable(device_, OB_PROP_FLOOD_BOOL)) {
    set_flood_srv_ = advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
        "/" + camera_name_ + "/" + "set_flood",
        [this](std_srvs::SetBoolRequest& request, std_srvs::SetBoolResponse& response) {
          response.success = this->setFloodCallback(request, response);
          return response.success;
        });
  }
  if (isPropertyWritable(device_, OB_PROP_LASER_CONTROL_INT) ||
      isPropertyWritable(device_, OB_PROP_LASER_BOOL)) {
    set_laser_srv_ = advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
        "/" + camera_name_ + "/" + "set_laser",
        [this](std_srvs::SetBoolRequest& request, std_srvs::SetBoolResponse& response) {
          response.success = this->setLaserCallback(request, response);
          return response.success;
        });
  }
  if (isPropertyWritable(device_, OB_PROP_LDP_BOOL) &&
      ((isPropertyReadable(device_, OB_PROP_LASER_CONTROL_INT) &&
        isPropertyWritable(device_, OB_PROP_LASER_CONTROL_INT)) ||
       (isPropertyReadable(device_, OB_PROP_LASER_BOOL) &&
        isPropertyWritable(device_, OB_PROP_LASER_BOOL)))) {
    set_ldp_srv_ = advertiseCameraService<std_srvs::SetBoolRequest, std_srvs::SetBoolResponse>(
        "/" + camera_name_ + "/" + "set_ldp",
        [this](std_srvs::SetBoolRequest& request, std_srvs::SetBoolResponse& response) {
          response.success = this->setLdpEnableCallback(request, response);
          return response.success;
        });
  }
  if (isPropertyReadable(device_, OB_PROP_LDP_BOOL) &&
      isPropertyReadable(device_, OB_PROP_LDP_STATUS_BOOL)) {
    get_ldp_status_srv_ = advertiseCameraService<GetBoolRequest, GetBoolResponse>(
        "/" + camera_name_ + "/" + "get_ldp_status",
        [this](GetBoolRequest& request, GetBoolResponse& response) {
          response.success = this->getLdpStatusCallback(request, response);
          return response.success;
        });
  }
  get_device_info_srv_ = advertiseCameraService<GetDeviceInfoRequest, GetDeviceInfoResponse>(
      "/" + camera_name_ + "/" + "get_device_info",
      [this](GetDeviceInfoRequest& request, GetDeviceInfoResponse& response) {
        response.success = this->getDeviceInfoCallback(request, response);
        return response.success;
      });
  get_device_config_srv_ = advertiseCameraService<GetDeviceConfigRequest, GetDeviceConfigResponse>(
      "/" + camera_name_ + "/" + "get_device_config",
      [this](GetDeviceConfigRequest& request, GetDeviceConfigResponse& response) {
        response.success = this->getDeviceConfigCallback(request, response);
        return response.success;
      });
  if (isPropertyReadable(device_, OB_PROP_ACTION_SIGNAL_COUNT_INT) &&
      isPropertyReadable(device_, OB_PROP_ACTION_DEVICE_KEY_INT) &&
      isPropertyWritable(device_, OB_PROP_ACTION_SELECTOR_INT) &&
      isPropertyReadable(device_, OB_PROP_ACTION_GROUP_KEY_INT) &&
      isPropertyReadable(device_, OB_PROP_ACTION_GROUP_MASK_INT)) {
    get_action_config_srv_ =
        advertiseCameraService<GetActionConfigRequest, GetActionConfigResponse>(
            "/" + camera_name_ + "/get_action_config",
            [this](GetActionConfigRequest& request, GetActionConfigResponse& response) {
              return this->getActionConfigCallback(request, response);
            });
  }
  if (isPropertyReadable(device_, OB_PROP_ACTION_SIGNAL_COUNT_INT) &&
      isPropertyWritable(device_, OB_PROP_ACTION_DEVICE_KEY_INT) &&
      isPropertyWritable(device_, OB_PROP_ACTION_SELECTOR_INT) &&
      isPropertyWritable(device_, OB_PROP_ACTION_GROUP_KEY_INT) &&
      isPropertyWritable(device_, OB_PROP_ACTION_GROUP_MASK_INT)) {
    set_action_config_srv_ =
        advertiseCameraService<SetActionConfigRequest, SetActionConfigResponse>(
            "/" + camera_name_ + "/set_action_config",
            [this](SetActionConfigRequest& request, SetActionConfigResponse& response) {
              return this->setActionConfigCallback(request, response);
            });
  }
  get_serial_number_srv_ = advertiseCameraService<GetStringRequest, GetStringResponse>(
      "/" + camera_name_ + "/" + "get_serial",
      [this](GetStringRequest& request, GetStringResponse& response) {
        response.success = this->getSerialNumberCallback(request, response);
        return response.success;
      });
  get_camera_params_srv_ = advertiseCameraService<GetCameraParamsRequest, GetCameraParamsResponse>(
      "/" + camera_name_ + "/" + "get_camera_params",
      [this](GetCameraParamsRequest& request, GetCameraParamsResponse& response) {
        response.success = this->getCameraParamsCallback(request, response);
        return response.success;
      });

  get_sdk_version_srv_ = advertiseCameraService<GetStringRequest, GetStringResponse>(
      "/" + camera_name_ + "/" + "get_sdk_version",
      [this](GetStringRequest& request, GetStringResponse& response) {
        response.success = this->getSDKVersionCallback(request, response);
        return response.success;
      });
  get_device_type_srv_ = advertiseCameraService<GetStringRequest, GetStringResponse>(
      "/" + camera_name_ + "/" + "get_device_type",
      [this](GetStringRequest& request, GetStringResponse& response) {
        response.success = this->getDeviceTypeCallback(request, response);
        return response.success;
      });
  save_point_cloud_srv_ = advertiseCameraService<std_srvs::EmptyRequest, std_srvs::EmptyResponse>(
      "/" + camera_name_ + "/" + "save_point_cloud",
      [this](std_srvs::EmptyRequest& request, std_srvs::EmptyResponse& response) {
        return this->savePointCloudCallback(request, response);
      });
  save_images_srv_ = advertiseCameraService<std_srvs::EmptyRequest, std_srvs::EmptyResponse>(
      "/" + camera_name_ + "/" + "save_images",
      [this](std_srvs::EmptyRequest& request, std_srvs::EmptyResponse& response) {
        return this->saveImagesCallback(request, response);
      });
  export_config_json_srv_ = advertiseCameraService<SetStringRequest, SetStringResponse>(
      "/" + camera_name_ + "/" + "export_config_json",
      [this](SetStringRequest& request, SetStringResponse& response) {
        return this->exportConfigJsonCallback(request, response);
      });
  switch_ir_mode_srv_ = advertiseCameraService<SetInt32Request, SetInt32Response>(
      "/" + camera_name_ + "/" + "switch_ir_mode",
      [this](SetInt32Request& request, SetInt32Response& response) {
        response.success = this->switchIRModeCallback(request, response);
        return response.success;
      });
  if (isPropertyWritable(device_, OB_PROP_IR_CHANNEL_DATA_SOURCE_INT)) {
    switch_ir_data_source_channel_srv_ =
        advertiseCameraService<SetStringRequest, SetStringResponse>(
            "/" + camera_name_ + "/" + "switch_ir",
            [this](SetStringRequest& request, SetStringResponse& response) {
              response.success = this->switchIRDataSourceChannelCallback(request, response);
              return response.success;
            });
  }
  if (isPropertyReadable(device_, OB_PROP_LDP_MEASURE_DISTANCE_INT)) {
    get_lrm_measure_distance_srv_ = advertiseCameraService<GetInt32Request, GetInt32Response>(
        "/" + camera_name_ + "/" + "get_lrm_measure_distance",
        [this](GetInt32Request& request, GetInt32Response& response) {
          response.success = this->getLrmMeasureDistanceCallback(request, response);
          return response.success;
        });
  }
  set_stream_profile_srv_ =
      advertiseCameraService<SetStreamProfileRequest, SetStreamProfileResponse>(
          "/" + camera_name_ + "/" + "set_stream_profile",
          [this](SetStreamProfileRequest& request, SetStreamProfileResponse& response) {
            response.success = this->setStreamProfileCallback(request, response);
            return true;
          });
  set_image_registration_mode_srv_ = advertiseCameraService<SetStringRequest, SetStringResponse>(
      "/" + camera_name_ + "/" + "set_image_registration_mode",
      [this](SetStringRequest& request, SetStringResponse& response) {
        response.success = this->setImageRegistrationModeCallback(request, response);
        return true;
      });

  if (isGemini435LePID(device_info_->pid())) {
    get_user_id_srv_ = advertiseCameraService<GetStringRequest, GetStringResponse>(
        "/" + camera_name_ + "/get_user_id",
        [this](GetStringRequest&, GetStringResponse& response) {
          try {
            response.data = device_->readDeviceUserId();
            response.success = true;
          } catch (const ob::Error& e) {
            response.message = formatObErrorWithStatus(e);
          }
          return true;
        });
    set_user_id_srv_ = advertiseCameraService<SetStringRequest, SetStringResponse>(
        "/" + camera_name_ + "/set_user_id",
        [this](SetStringRequest& request, SetStringResponse& response) {
          const auto& id = request.data;
          if (id.empty() || id.size() > 16 ||
              !std::all_of(id.begin(), id.end(),
                           [](unsigned char c) { return c >= 0x20 && c <= 0x7e; })) {
            response.message = "User ID must contain 1 to 16 printable ASCII bytes";
            return true;
          }
          try {
            // The legacy customer data service and User ID share the same device storage.
            device_->writeDeviceUserId(id);
            response.success = device_->readDeviceUserId() == id;
            if (!response.success) {
              response.message = "User ID readback mismatch";
            }
          } catch (const ob::Error& e) {
            response.message = formatObErrorWithStatus(e);
          }
          return true;
        });
  }
  set_write_customerdata_srv_ = advertiseCameraService<SetStringRequest, SetStringResponse>(
      "/" + camera_name_ + "/" + "set_write_customer_data",
      [this](SetStringRequest& request, SetStringResponse& response) {
        response.success = this->setWriteCustomerData(request, response);
        return true;
      });
  set_read_customerdata_srv_ = advertiseCameraService<GetStringRequest, GetStringResponse>(
      "/" + camera_name_ + "/" + "set_read_customer_data",
      [this](GetStringRequest& request, GetStringResponse& response) {
        response.success = this->setReadCustomerData(request, response);
        return true;
      });
  if (isPropertyReadable(device_, OB_PROP_LASER_CONTROL_INT) ||
      isPropertyReadable(device_, OB_PROP_LASER_BOOL)) {
    get_laser_status_srv_ = advertiseCameraService<GetBoolRequest, GetBoolResponse>(
        "/" + camera_name_ + "/" + "get_laser_status",
        [this](GetBoolRequest& request, GetBoolResponse& response) {
          response.success = this->getLaserStatusCallback(request, response);
          return response.success;
        });
  }
  set_point_cloud_decimation_srv_ = advertiseCameraService<SetInt32Request, SetInt32Response>(
      "/" + camera_name_ + "/" + "set_point_cloud_decimation",
      [this](SetInt32Request& request, SetInt32Response& response) {
        response.success = this->setPointCloudDecimationCallback(request, response);
        return response.success;
      });
  get_point_cloud_decimation_srv_ = advertiseCameraService<GetInt32Request, GetInt32Response>(
      "/" + camera_name_ + "/" + "get_point_cloud_decimation",
      [this](GetInt32Request& request, GetInt32Response& response) {
        response.success = this->getPointCloudDecimationCallback(request, response);
        return response.success;
      });
  if (isPropertyWritable(device_, OB_PROP_DISP_SEARCH_RANGE_MODE_INT)) {
    set_disparity_range_mode_srv_ = advertiseCameraService<SetInt32Request, SetInt32Response>(
        "/" + camera_name_ + "/" + "set_disparity_range_mode",
        [this](SetInt32Request& request, SetInt32Response& response) {
          return this->setDisparityRangeModeCallback(request, response);
        });
  }
  if (isPropertyWritable(device_, OB_PROP_DISP_SEARCH_OFFSET_INT)) {
    set_disparity_search_offset_srv_ = advertiseCameraService<SetInt32Request, SetInt32Response>(
        "/" + camera_name_ + "/" + "set_disparity_search_offset",
        [this](SetInt32Request& request, SetInt32Response& response) {
          return this->setDisparitySearchOffsetCallback(request, response);
        });
  }
  if (isPropertyWritable(device_, OB_PROP_USB_SYNC_VOLTAGE_LEVEL_INT)) {
    set_sync_io_voltage_level_srv_ = advertiseCameraService<SetInt32Request, SetInt32Response>(
        "/" + camera_name_ + "/" + "set_sync_io_voltage_level",
        [this](SetInt32Request& request, SetInt32Response& response) {
          return this->setSyncIoVoltageLevelCallback(request, response);
        });
  }
  set_ae_reference_stream_srv_ = advertiseCameraService<SetString::Request, SetString::Response>(
      "/" + camera_name_ + "/" + "set_ae_reference_stream",
      [this](const SetStringRequest& request, SetStringResponse& response) {
        this->setAEReferenceStreamCallback(request, response);
        return true;
      });

  set_ae_strategy_srv_ = advertiseCameraService<SetString::Request, SetString::Response>(
      "/" + camera_name_ + "/" + "set_ae_strategy",
      [this](const SetStringRequest& request, SetStringResponse& response) {
        this->setAEStrategyCallback(request, response);
        return true;
      });
}

bool OBCameraNode::getColorQueueStatsCallback(std_srvs::SetBoolRequest& request,
                                              std_srvs::SetBoolResponse& response) {
  try {
    const auto to_json = [](const ColorQueueStatsSnapshot& stats) {
      return nlohmann::json{
          {"capacity_frames", stats.capacity_frames},
          {"queue_size", stats.queue_size},
          {"max_queue_size", stats.max_queue_size},
          {"overflow_count", stats.overflow_count},
          {"oldest_queue_wait_ms", stats.oldest_queue_wait_ms},
          {"max_queue_wait_ms", stats.max_queue_wait_ms},
      };
    };

    nlohmann::json queues = nlohmann::json::object();
    uint64_t overflow_count = 0;
    const bool reset = request.data;
    if (enable_stream_[COLOR] || reset) {
      const auto stats = getColorQueueStats(colorFrameQueue_, colorFrameMtx_, colorFrameQueueStats_,
                                            color_frame_queue_max_frames_, reset);
      if (enable_stream_[COLOR]) {
        queues["color"] = to_json(stats);
        overflow_count += stats.overflow_count;
      }
    }
    if (enable_stream_[COLOR_LEFT] || reset) {
      const auto stats =
          getColorQueueStats(leftColorFrameQueue_, leftColorFrameMtx_, leftColorFrameQueueStats_,
                             left_color_frame_queue_max_frames_, reset);
      if (enable_stream_[COLOR_LEFT]) {
        queues["left_color"] = to_json(stats);
        overflow_count += stats.overflow_count;
      }
    }
    if (enable_stream_[COLOR_RIGHT] || reset) {
      const auto stats =
          getColorQueueStats(rightColorFrameQueue_, rightColorFrameMtx_, rightColorFrameQueueStats_,
                             right_color_frame_queue_max_frames_, reset);
      if (enable_stream_[COLOR_RIGHT]) {
        queues["right_color"] = to_json(stats);
        overflow_count += stats.overflow_count;
      }
    }
    response.success = true;
    response.message = nlohmann::json{
        {"namespace", nh_.getNamespace()},
        {"overflow_count", overflow_count},
        {"statistics_reset", reset},
        {"queues", queues}}.dump();
    if (queues.empty()) {
      ROS_WARN_STREAM("No enabled color streams; color queue statistics are empty");
    }
  } catch (const std::exception& error) {
    response.success = false;
    response.message = error.what();
  }
  return true;
}

bool OBCameraNode::setMirrorCallback(std_srvs::SetBoolRequest& request,
                                     std_srvs::SetBoolResponse& response,
                                     const stream_index_pair& stream_index) {
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return response.success;
  }
  auto stream = stream_index.first;
  try {
    switch (stream) {
      case OB_STREAM_IR_RIGHT:
        device_->setBoolProperty(OB_PROP_IR_RIGHT_MIRROR_BOOL, request.data);
        break;
      case OB_STREAM_IR_LEFT:
      case OB_STREAM_IR:
        device_->setBoolProperty(OB_PROP_IR_MIRROR_BOOL, request.data);
        break;
      case OB_STREAM_DEPTH:
        device_->setBoolProperty(OB_PROP_DEPTH_MIRROR_BOOL, request.data);
        break;
      case OB_STREAM_COLOR:
        device_->setBoolProperty(OB_PROP_COLOR_MIRROR_BOOL, request.data);
        break;
      case OB_STREAM_COLOR_LEFT:
        device_->setBoolProperty(OB_PROP_COLOR_LEFT_MIRROR_BOOL, request.data);
        break;
      case OB_STREAM_COLOR_RIGHT:
        device_->setBoolProperty(OB_PROP_COLOR_RIGHT_MIRROR_BOOL, request.data);
        break;
      default:
        ROS_ERROR_STREAM(" NOT a video stream" << __FUNCTION__);
        return false;
        break;
    }
    image_mirror_[stream_index] = request.data;
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set mirror mode: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return response.success;
  }
  return true;
}

bool OBCameraNode::setFlipCallback(std_srvs::SetBoolRequest& request,
                                   std_srvs::SetBoolResponse& response,
                                   const stream_index_pair& stream_index) {
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return response.success;
  }
  auto stream = stream_index.first;
  try {
    switch (stream) {
      case OB_STREAM_IR_RIGHT:
        device_->setBoolProperty(OB_PROP_IR_RIGHT_FLIP_BOOL, request.data);
        break;
      case OB_STREAM_IR_LEFT:
        device_->setBoolProperty(OB_PROP_IR_FLIP_BOOL, request.data);
        break;
      case OB_STREAM_IR:
        device_->setBoolProperty(OB_PROP_IR_FLIP_BOOL, request.data);
        break;
      case OB_STREAM_DEPTH:
        device_->setBoolProperty(OB_PROP_DEPTH_FLIP_BOOL, request.data);
        break;
      case OB_STREAM_COLOR:
        device_->setBoolProperty(OB_PROP_COLOR_FLIP_BOOL, request.data);
        break;
      case OB_STREAM_COLOR_LEFT:
        device_->setBoolProperty(OB_PROP_COLOR_LEFT_FLIP_BOOL, request.data);
        break;
      case OB_STREAM_COLOR_RIGHT:
        device_->setBoolProperty(OB_PROP_COLOR_RIGHT_FLIP_BOOL, request.data);
        break;
      default:
        ROS_ERROR_STREAM(" NOT a video stream" << __FUNCTION__);
        return false;
        break;
    }
    image_flip_[stream_index] = request.data;
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set flip mode: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return response.success;
  }
  return true;
}

bool OBCameraNode::setRotationCallback(SetInt32Request& request, SetInt32Response& response,
                                       const stream_index_pair& stream_index) {
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto stream = stream_index.first;
  try {
    switch (stream) {
      case OB_STREAM_IR_RIGHT:
        device_->setIntProperty(OB_PROP_IR_RIGHT_ROTATE_INT, request.data);
        break;
      case OB_STREAM_IR_LEFT:
        device_->setIntProperty(OB_PROP_IR_ROTATE_INT, request.data);
        break;
      case OB_STREAM_IR:
        device_->setIntProperty(OB_PROP_IR_ROTATE_INT, request.data);
        break;
      case OB_STREAM_DEPTH:
        device_->setIntProperty(OB_PROP_DEPTH_ROTATE_INT, request.data);
        break;
      case OB_STREAM_COLOR:
        device_->setIntProperty(OB_PROP_COLOR_ROTATE_INT, request.data);
        break;
      case OB_STREAM_COLOR_LEFT:
        device_->setIntProperty(OB_PROP_COLOR_LEFT_ROTATE_INT, request.data);
        break;
      case OB_STREAM_COLOR_RIGHT:
        device_->setIntProperty(OB_PROP_COLOR_RIGHT_ROTATE_INT, request.data);
        break;
      default:
        ROS_ERROR_STREAM(" NOT a video stream" << __FUNCTION__);
        return false;
        break;
    }
    image_rotation_[stream_index] = request.data;
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set rotation mode: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::getExposureCallback(GetInt32Request& request, GetInt32Response& response,
                                       const stream_index_pair& stream_index) {
  (void)request;
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[stream_index];
  try {
    response.data = sensor->getExposure();
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get exposure: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::setExposureCallback(SetInt32Request& request, SetInt32Response& response,
                                       const stream_index_pair& stream_index) {
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[stream_index];
  try {
    auto range = sensor->getExposureRange();
    if (request.data < range.min || request.data > range.max) {
      ROS_ERROR_STREAM("Exposure value " << request.data << " out of range" << range.min << " - "
                                         << range.max);
      response.success = false;
      return false;
    }
    sensor->setExposure(request.data);
    if (stream_index == COLOR) {
      color_exposure_ = request.data;
    } else if (stream_index == DEPTH) {
      depth_exposure_ = request.data;
    } else if (stream_index == INFRA0 || stream_index == INFRA1 || stream_index == INFRA2) {
      ir_exposure_ = request.data;
    }
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set exposure: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::setAeRoiCallback(SetArraysRequest& request, SetArraysResponse& response,
                                    const stream_index_pair& stream_index) {
  auto stream = stream_index.first;
  if (isGemini301SeriesPID(device_->getDeviceInfo()->pid()) &&
      (stream != OB_STREAM_COLOR && ae_reference_stream_ == "color")) {
    response.success = false;
    response.message = "AE Reference Stream is color, other sensors setting is not supported";
    ROS_ERROR_STREAM(response.message);
    return true;
  }
  if (isGemini301SeriesPID(device_->getDeviceInfo()->pid()) &&
      (stream != OB_STREAM_DEPTH && ae_reference_stream_ == "depth")) {
    response.success = false;
    response.message = "AE Reference Stream is depth, other sensors setting is not supported";
    ROS_ERROR_STREAM(response.message);
    return true;
  }
  auto config = OBRegionOfInterest();
  uint32_t data_size = sizeof(config);
  try {
    switch (stream) {
      case OB_STREAM_IR_LEFT:
      case OB_STREAM_IR_RIGHT:
      case OB_STREAM_IR:
      case OB_STREAM_DEPTH:
        config.x0_left = (static_cast<short int>(request.data_param[0]) < 0)
                             ? 0
                             : static_cast<short int>(request.data_param[0]);
        config.x0_left = (static_cast<short int>(request.data_param[0]) > width_[DEPTH] - 1)
                             ? width_[DEPTH] - 1
                             : config.x0_left;
        config.y0_top = (static_cast<short int>(request.data_param[2]) < 0)
                            ? 0
                            : static_cast<short int>(request.data_param[2]);
        config.y0_top = (static_cast<short int>(request.data_param[2]) > height_[DEPTH] - 1)
                            ? height_[DEPTH] - 1
                            : config.y0_top;
        config.x1_right = (static_cast<short int>(request.data_param[1]) < 0)
                              ? 0
                              : static_cast<short int>(request.data_param[1]);
        config.x1_right = (static_cast<short int>(request.data_param[1]) > width_[DEPTH] - 1)
                              ? width_[DEPTH] - 1
                              : config.x1_right;
        config.y1_bottom = (static_cast<short int>(request.data_param[3]) < 0)
                               ? 0
                               : static_cast<short int>(request.data_param[3]);
        config.y1_bottom = (static_cast<short int>(request.data_param[3]) > height_[DEPTH] - 1)
                               ? height_[DEPTH] - 1
                               : config.y1_bottom;
        device_->setStructuredData(OB_STRUCT_DEPTH_AE_ROI,
                                   reinterpret_cast<const uint8_t*>(&config), sizeof(config));
        device_->getStructuredData(OB_STRUCT_DEPTH_AE_ROI, reinterpret_cast<uint8_t*>(&config),
                                   &data_size);
        ROS_INFO_STREAM("set depth AE ROI : " << "[Left: " << config.x0_left << ", Right: "
                                              << config.x1_right << ", Top: " << config.y0_top
                                              << ", Bottom: " << config.y1_bottom << " ]");
        depth_ae_roi_left_ = config.x0_left;
        depth_ae_roi_right_ = config.x1_right;
        depth_ae_roi_top_ = config.y0_top;
        depth_ae_roi_bottom_ = config.y1_bottom;
        break;
      case OB_STREAM_COLOR:
      case OB_STREAM_COLOR_LEFT:
      case OB_STREAM_COLOR_RIGHT:
        config.x0_left = (static_cast<short int>(request.data_param[0]) < 0)
                             ? 0
                             : static_cast<short int>(request.data_param[0]);
        config.x0_left = (static_cast<short int>(request.data_param[0]) > width_[COLOR] - 1)
                             ? width_[COLOR] - 1
                             : config.x0_left;
        config.y0_top = (static_cast<short int>(request.data_param[2]) < 0)
                            ? 0
                            : static_cast<short int>(request.data_param[2]);
        config.y0_top = (static_cast<short int>(request.data_param[2]) > height_[COLOR] - 1)
                            ? height_[COLOR] - 1
                            : config.y0_top;
        config.x1_right = (static_cast<short int>(request.data_param[1]) < 0)
                              ? 0
                              : static_cast<short int>(request.data_param[1]);
        config.x1_right = (static_cast<short int>(request.data_param[1]) > width_[COLOR] - 1)
                              ? width_[COLOR] - 1
                              : config.x1_right;
        config.y1_bottom = (static_cast<short int>(request.data_param[3]) < 0)
                               ? 0
                               : static_cast<short int>(request.data_param[3]);
        config.y1_bottom = (static_cast<short int>(request.data_param[3]) > height_[COLOR] - 1)
                               ? height_[COLOR] - 1
                               : config.y1_bottom;
        device_->setStructuredData(OB_STRUCT_COLOR_AE_ROI,
                                   reinterpret_cast<const uint8_t*>(&config), sizeof(config));
        device_->getStructuredData(OB_STRUCT_COLOR_AE_ROI, reinterpret_cast<uint8_t*>(&config),
                                   &data_size);
        ROS_INFO_STREAM("set color AE ROI : " << "[Left: " << config.x0_left << ", Right: "
                                              << config.x1_right << ", Top: " << config.y0_top
                                              << ", Bottom: " << config.y1_bottom << " ]");
        color_ae_roi_left_ = config.x0_left;
        color_ae_roi_right_ = config.x1_right;
        color_ae_roi_top_ = config.y0_top;
        color_ae_roi_bottom_ = config.y1_bottom;
        break;
      default:
        ROS_ERROR_STREAM(" NOT a video stream" << __FUNCTION__);
        response.success = false;
        response.message = "NOT a video stream";
        return true;
    }
    response.success = true;
    response.message = "set AE ROI success";
    return true;
  } catch (const ob::Error& e) {
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    response.success = false;
    ROS_ERROR_STREAM("Failed to set AE ROI: " << orbbec_camera::formatObErrorWithStatus(e));
    return true;
  } catch (const std::exception& e) {
    response.message = e.what();
    response.success = false;
    ROS_ERROR_STREAM("Failed to set AE ROI: " << response.message);
    return true;
  } catch (...) {
    response.message = "unknown error";
    response.success = false;
    ROS_ERROR_STREAM("Failed to set AE ROI: " << response.message);
    return true;
  }
}

bool OBCameraNode::getGainCallback(GetInt32Request& request, GetInt32Response& response,
                                   const stream_index_pair& stream_index) {
  (void)request;
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[stream_index];
  try {
    response.data = sensor->getGain();
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get gain: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::setGainCallback(SetInt32Request& request, SetInt32Response& response,
                                   const stream_index_pair& stream_index) {
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[stream_index];
  try {
    auto range = sensor->getGainRange();
    if (request.data < range.min || request.data > range.max) {
      ROS_ERROR_STREAM("Gain value " << request.data << " out of range" << range.min << " - "
                                     << range.max);
      response.success = false;
      return false;
    }
    sensor->setGain(request.data);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    auto gain = sensor->getGain();
    if (stream_index == COLOR) {
      color_gain_ = gain;
    } else if (stream_index == DEPTH) {
      depth_gain_ = gain;
    } else if (stream_index == INFRA0 || stream_index == INFRA1 || stream_index == INFRA2) {
      ir_gain_ = gain;
    }
    ROS_INFO_STREAM("After set gain: " << gain);
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set gain: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::getAutoWhiteBalanceCallback(GetInt32Request& request,
                                               GetInt32Response& response) {
  (void)request;
  if (!enable_stream_[COLOR]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[COLOR] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[COLOR];
  try {
    response.data = sensor->getAutoWhiteBalance();
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM(
        "Failed to get auto white balance: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::setAutoWhiteBalanceCallback(SetInt32Request& request,
                                               SetInt32Response& response) {
  if (!enable_stream_[COLOR]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[COLOR] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[COLOR];
  try {
    auto result = sensor->getAutoWhiteBalance();
    ROS_INFO_STREAM("Current auto white balance: " << result);
    sensor->setAutoWhiteBalance(request.data);
    ROS_INFO_STREAM("Set auto white balance to: " << request.data);
    result = sensor->getAutoWhiteBalance();
    enable_color_auto_white_balance_ = result;
    ROS_INFO_STREAM("After set auto white balance: " << result);
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM(
        "Failed to set auto white balance: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::getWhiteBalanceCallback(GetInt32Request& request, GetInt32Response& response) {
  (void)request;
  if (!enable_stream_[COLOR]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[COLOR] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[COLOR];
  try {
    response.data = sensor->getWhiteBalance();
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get white balance: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::setWhiteBalanceCallback(SetInt32Request& request, SetInt32Response& response) {
  if (!enable_stream_[COLOR]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[COLOR] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[COLOR];
  try {
    auto range = sensor->getWhiteBalanceRange();
    if (request.data < range.min || request.data > range.max) {
      ROS_ERROR_STREAM("White balance value " << request.data << " out of range" << range.min
                                              << " - " << range.max);
      response.success = false;
      return false;
    }
    bool is_auto_white_balance = sensor->getAutoWhiteBalance();
    if (is_auto_white_balance) {
      ROS_ERROR_STREAM("Auto white balance is enabled, please disable it first.");
      response.success = false;
      return false;
    }
    sensor->setWhiteBalance(request.data);
    color_white_balance_ = request.data;
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set white balance: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::getColorWbCtrlCallback(GetInt32Request& request, GetInt32Response& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    response.data = device_->getIntProperty(OB_PROP_COLOR_WB_CTRL_INT);
    response.success = true;
    response.message = "OK";
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
  }
  return true;
}

bool OBCameraNode::setColorWbCtrlCallback(SetInt32Request& request, SetInt32Response& response) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    const auto range = device_->getIntPropertyRange(OB_PROP_COLOR_WB_CTRL_INT);
    if (request.data < range.min || request.data > range.max) {
      response.success = false;
      response.message = "value out of range [" + std::to_string(range.min) + ", " +
                         std::to_string(range.max) + "]";
      return true;
    }

    device_->setIntProperty(OB_PROP_COLOR_WB_CTRL_INT, request.data);
    response.success = true;
    response.message = "OK";
    if (isPropertyReadable(device_, OB_PROP_COLOR_WB_CTRL_INT)) {
      const auto current_value = device_->getIntProperty(OB_PROP_COLOR_WB_CTRL_INT);
      response.success = current_value == request.data;
      if (!response.success) {
        response.message = "device reported " + std::to_string(current_value) + " after setting " +
                           std::to_string(request.data);
      }
    }
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
  }
  return true;
}

bool OBCameraNode::getAeAwbStatusCallback(GetInt32Request& request, GetInt32Response& response) {
  (void)request;
  try {
    response.data = device_->getIntProperty(OB_PROP_COLOR_AE_AWB_STAT_INT);
    response.success = true;
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
    return false;
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
    return false;
  }
  return true;
}

bool OBCameraNode::getAwbGainCallback(GetAwbGainRequest& request, GetAwbGainResponse& response) {
  (void)request;
  try {
    OBAwbGainParams gain{};
    uint32_t size = sizeof(gain);
    device_->getStructuredData(OB_STRUCT_COLOR_AWB_GAIN, reinterpret_cast<uint8_t*>(&gain), &size);
    response.r_gain = gain.rGain;
    response.b_gain = gain.bGain;
    response.g_gain = gain.gGain;
    response.success = true;
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
    return false;
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
    return false;
  }
  return true;
}

bool OBCameraNode::setAwbGainCallback(SetAwbGainRequest& request, SetAwbGainResponse& response) {
  try {
    if (device_->getBoolProperty(OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL)) {
      response.success = false;
      response.message = "auto white balance is enabled";
      return false;
    }

    OBAwbGainParams gain{};
    gain.rGain = request.r_gain;
    gain.bGain = request.b_gain;
    gain.gGain = request.g_gain;
    device_->setStructuredData(OB_STRUCT_COLOR_AWB_GAIN, reinterpret_cast<const uint8_t*>(&gain),
                               sizeof(gain));
    response.success = true;
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
    return false;
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
    return false;
  }
  return true;
}

bool OBCameraNode::setAutoExposureCallback(std_srvs::SetBoolRequest& request,
                                           std_srvs::SetBoolResponse& response,
                                           const stream_index_pair& stream_index) {
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[stream_index];
  try {
    sensor->setAutoExposure(request.data);
    if (stream_index == COLOR) {
      enable_color_auto_exposure_ = request.data;
    } else if (stream_index == DEPTH || stream_index == INFRA0 || stream_index == INFRA1 ||
               stream_index == INFRA2) {
      enable_ir_auto_exposure_ = request.data;
    }
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set auto exposure: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::getAutoExposureCallback(GetBoolRequest& request, GetBoolResponse& response,
                                           const stream_index_pair& stream_index) {
  (void)request;
  if (!enable_stream_[stream_index]) {
    ROS_ERROR_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    response.success = false;
    return false;
  }
  auto sensor = sensors_[stream_index];
  try {
    response.data = sensor->getAutoExposure();
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get auto exposure: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::setLaserCallback(std_srvs::SetBoolRequest& request,
                                    std_srvs::SetBoolResponse& response) {
  (void)response;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    int data = request.data ? 1 : 0;
    bool cache_updated = false;
    if (isPropertyWritable(device_, OB_PROP_LASER_CONTROL_INT)) {
      device_->setIntProperty(OB_PROP_LASER_CONTROL_INT, data);
      cache_updated = true;
    } else if (isPropertyWritable(device_, OB_PROP_LASER_BOOL)) {
      device_->setBoolProperty(OB_PROP_LASER_BOOL, data);
      cache_updated = true;
    }
    if (cache_updated) {
      enable_laser_ = request.data;
    }
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set laser: " << orbbec_camera::formatObErrorWithStatus(e));
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  }
  return true;
}

bool OBCameraNode::setPtpConfigCallback(std_srvs::SetBoolRequest& request,
                                        std_srvs::SetBoolResponse& response) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    if (!isPropertyReadable(device_, OB_DEVICE_PTP_CLOCK_SYNC_ENABLE_BOOL) ||
        !isPropertyWritable(device_, OB_DEVICE_PTP_CLOCK_SYNC_ENABLE_BOOL)) {
      response.message = "PTP clock sync property is not supported or not writable";
      return false;
    }
    device_->setBoolProperty(OB_DEVICE_PTP_CLOCK_SYNC_ENABLE_BOOL, request.data);
    enable_ptp_config_ = request.data;
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("set ptp config failed: " << orbbec_camera::formatObErrorWithStatus(e));
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  }
  return true;
}

bool OBCameraNode::getPtpConfigCallback(GetBoolRequest& request, GetBoolResponse& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    if (!isPropertyReadable(device_, OB_DEVICE_PTP_CLOCK_SYNC_ENABLE_BOOL)) {
      response.message = "PTP clock sync property is not supported or not readable";
      response.success = false;
      return false;
    }
    response.data = device_->getBoolProperty(OB_DEVICE_PTP_CLOCK_SYNC_ENABLE_BOOL);
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM(
        "Failed to get config sync status: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::sendSoftwareTriggerCallback(std_srvs::SetBoolRequest& request,
                                               std_srvs::SetBoolResponse& response) {
  try {
    if (request.data) {
      device_->triggerCapture();
    }
    response.success = true;
  } catch (const ob::Error& e) {
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    response.success = false;
  } catch (const std::exception& e) {
    response.message = e.what();
    response.success = false;
  } catch (...) {
    response.message = "unknown error";
    response.success = false;
  }
  return true;
}

bool OBCameraNode::setLdpEnableCallback(std_srvs::SetBoolRequest& request,
                                        std_srvs::SetBoolResponse& response) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  bool ldp_enable = request.data;
  try {
    bool cache_updated = false;
    if (!isPropertyWritable(device_, OB_PROP_LDP_BOOL)) {
      response.message = "LDP property is not supported";
      return false;
    }
    if (isPropertyReadable(device_, OB_PROP_LASER_CONTROL_INT) &&
        isPropertyWritable(device_, OB_PROP_LASER_CONTROL_INT)) {
      auto laser_enable = device_->getIntProperty(OB_PROP_LASER_CONTROL_INT);
      device_->setBoolProperty(OB_PROP_LDP_BOOL, ldp_enable);
      device_->setIntProperty(OB_PROP_LASER_CONTROL_INT, laser_enable);
      cache_updated = true;
    } else if (isPropertyReadable(device_, OB_PROP_LASER_BOOL) &&
               isPropertyWritable(device_, OB_PROP_LASER_BOOL)) {
      if (!ldp_enable) {
        auto laser_enable = device_->getBoolProperty(OB_PROP_LASER_BOOL);
        device_->setBoolProperty(OB_PROP_LDP_BOOL, ldp_enable);
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
        device_->setBoolProperty(OB_PROP_LASER_BOOL, laser_enable);
      } else {
        device_->setBoolProperty(OB_PROP_LDP_BOOL, ldp_enable);
      }
      cache_updated = true;
    }
    if (cache_updated) {
      enable_ldp_ = ldp_enable;
    } else {
      response.message = "Laser property is not supported";
      return false;
    }
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to set LDP: " << orbbec_camera::formatObErrorWithStatus(e));
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  }
  return true;
}

bool OBCameraNode::getLdpStatusCallback(GetBoolRequest& request, GetBoolResponse& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    if (!isPropertyReadable(device_, OB_PROP_LDP_BOOL) ||
        !isPropertyReadable(device_, OB_PROP_LDP_STATUS_BOOL)) {
      response.message = "LDP property is not supported";
      response.success = false;
      return false;
    }
    response.data = device_->getBoolProperty(OB_PROP_LDP_BOOL) &&
                    device_->getBoolProperty(OB_PROP_LDP_STATUS_BOOL);
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get LDP status: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::setFanWorkModeCallback(std_srvs::SetBoolRequest& request,
                                          std_srvs::SetBoolResponse& response) {
  (void)response;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    device_->setBoolProperty(OB_PROP_FAN_WORK_MODE_INT, request.data);
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("set fan failed: " << orbbec_camera::formatObErrorWithStatus(e));
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  }
  return true;
}

bool OBCameraNode::setFloodCallback(std_srvs::SetBoolRequest& request,
                                    std_srvs::SetBoolResponse& response) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    device_->setBoolProperty(OB_PROP_FLOOD_BOOL, request.data);
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("set flood failed: " << orbbec_camera::formatObErrorWithStatus(e));
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  }
  return true;
}

bool OBCameraNode::getDeviceInfoCallback(GetDeviceInfoRequest& request,
                                         GetDeviceInfoResponse& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  auto device_info = device_->getDeviceInfo();
  response.info.name = device_info->name();
  response.info.serial_number = device_info->serialNumber();
  response.info.firmware_version = device_info->firmwareVersion();
  response.info.supported_min_sdk_version = device_info->supportedMinSdkVersion();
  response.success = true;
  return true;
}

bool OBCameraNode::getActionConfigCallback(GetActionConfigRequest& request,
                                           GetActionConfigResponse& response) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    const int action_signal_count = device_->getIntProperty(OB_PROP_ACTION_SIGNAL_COUNT_INT);
    if (action_signal_count <= 0 ||
        request.selector >= static_cast<uint32_t>(action_signal_count)) {
      response.success = false;
      response.message = "selector must be less than action signal count " +
                         std::to_string(std::max(action_signal_count, 0));
      return true;
    }

    device_->setIntProperty(OB_PROP_ACTION_SELECTOR_INT, static_cast<int32_t>(request.selector));
    response.action_signal_count = static_cast<uint32_t>(action_signal_count);
    response.device_key =
        static_cast<uint32_t>(device_->getIntProperty(OB_PROP_ACTION_DEVICE_KEY_INT));
    response.group_key =
        static_cast<uint32_t>(device_->getIntProperty(OB_PROP_ACTION_GROUP_KEY_INT));
    response.group_mask =
        static_cast<uint32_t>(device_->getIntProperty(OB_PROP_ACTION_GROUP_MASK_INT));
    response.success = true;
    response.message = "OK";
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
  }
  return true;
}

bool OBCameraNode::setActionConfigCallback(SetActionConfigRequest& request,
                                           SetActionConfigResponse& response) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    const int action_signal_count = device_->getIntProperty(OB_PROP_ACTION_SIGNAL_COUNT_INT);
    if (action_signal_count <= 0 ||
        request.selector >= static_cast<uint32_t>(action_signal_count)) {
      response.success = false;
      response.message = "selector must be less than action signal count " +
                         std::to_string(std::max(action_signal_count, 0));
      return true;
    }

    device_->setIntProperty(OB_PROP_ACTION_DEVICE_KEY_INT,
                            static_cast<int32_t>(request.device_key));
    device_->setIntProperty(OB_PROP_ACTION_SELECTOR_INT, static_cast<int32_t>(request.selector));
    device_->setIntProperty(OB_PROP_ACTION_GROUP_KEY_INT, static_cast<int32_t>(request.group_key));
    device_->setIntProperty(OB_PROP_ACTION_GROUP_MASK_INT,
                            static_cast<int32_t>(request.group_mask));
    response.success = true;
    response.message = "OK";
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
  }
  return true;
}

bool OBCameraNode::getDeviceConfigCallback(GetDeviceConfigRequest& request,
                                           GetDeviceConfigResponse& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  response.schema_version = "1";
  response.color_preset = color_preset_;
  response.align_mode = align_mode_;
  response.align_target_stream = alignTargetStreamToString(align_target_stream_);
  response.time_domain = time_domain_;
  response.frame_aggregate_mode = frame_aggregate_mode_;
  response.disparity_to_depth_mode = disparity_to_depth_mode_;
  response.sync_mode = OBSyncModeToString(sync_mode_);
  response.depth_precision = depth_precision_str_;
  response.enable_frame_sync = enable_frame_sync_;
  response.depth_registration = depth_registration_;
  response.exposure_range_mode = exposure_range_mode_;
  response.intra_camera_sync_reference = intra_camera_sync_reference_;
  response.data_json = "";

  auto can_read = [this](OBPropertyID property_id) {
    return device_->isPropertySupported(property_id, OB_PERMISSION_READ) ||
           device_->isPropertySupported(property_id, OB_PERMISSION_READ_WRITE);
  };

  try {
    if (can_read(OB_PROP_DISPARITY_TO_DEPTH_BOOL) &&
        can_read(OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL)) {
      response.disparity_to_depth_mode = disparityToDepthModeToString(
          device_->getBoolProperty(OB_PROP_DISPARITY_TO_DEPTH_BOOL),
          device_->getBoolProperty(OB_PROP_SDK_DISPARITY_TO_DEPTH_BOOL));
    }
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM(
        "Failed to get disparity to depth mode: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get disparity to depth mode: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get disparity to depth mode");
  }

  try {
    if (can_read(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL)) {
      const bool hardware_align_enabled =
          device_->getBoolProperty(OB_PROP_DEPTH_ALIGN_HARDWARE_BOOL);
      if (hardware_align_enabled) {
        response.align_mode = "HW";
        response.align_target_stream = "COLOR";
        response.depth_registration = true;
      } else if (align_mode_ == "HW") {
        response.depth_registration = false;
      }
    }
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM("Failed to get hardware depth alignment status: "
                     << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get hardware depth alignment status: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get hardware depth alignment status");
  }

  try {
    response.sync_mode = OBSyncModeToString(device_->getMultiDeviceSyncConfig().syncMode);
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM(
        "Failed to get multi-device sync mode: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get multi-device sync mode: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get multi-device sync mode");
  }

  try {
    if (can_read(OB_PROP_DEPTH_PRECISION_LEVEL_INT)) {
      response.depth_precision =
          depthPrecisionLevelToString(device_->getIntProperty(OB_PROP_DEPTH_PRECISION_LEVEL_INT));
    } else if (can_read(OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT)) {
      response.depth_precision =
          std::to_string(device_->getFloatProperty(OB_PROP_DEPTH_UNIT_FLEXIBLE_ADJUSTMENT_FLOAT)) +
          "mm";
    }
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM(
        "Failed to get depth precision: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get depth precision: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get depth precision");
  }

  try {
    if (can_read(OB_PROP_DEVICE_PERFORMANCE_MODE_INT)) {
      response.exposure_range_mode =
          exposureRangeModeToString(device_->getIntProperty(OB_PROP_DEVICE_PERFORMANCE_MODE_INT));
    }
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM(
        "Failed to get exposure range mode: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get exposure range mode: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get exposure range mode");
  }

  try {
    if (can_read(OB_PROP_INTRA_CAMERA_SYNC_REFERENCE_INT)) {
      response.intra_camera_sync_reference = intraCameraSyncReferenceToString(
          device_->getIntProperty(OB_PROP_INTRA_CAMERA_SYNC_REFERENCE_INT));
    }
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM(
        "Failed to get intra-camera sync reference: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get intra-camera sync reference: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get intra-camera sync reference");
  }

  try {
    response.device_preset = device_->getCurrentPresetName();
    if (response.device_preset == "Custom") {
      try {
        const char* current_depth_mode_name = device_->getCurrentDepthModeName();
        if (current_depth_mode_name != nullptr) {
          std::string current_depth_mode(current_depth_mode_name);
          if (!current_depth_mode.empty()) {
            response.device_preset = "Custom(from " + current_depth_mode + ")";
          }
        }
      } catch (const ob::Error& e) {
        ROS_DEBUG_STREAM(
            "Failed to get current depth mode name: " << orbbec_camera::formatObErrorWithStatus(e));
      } catch (const std::exception& e) {
        ROS_DEBUG_STREAM("Failed to get current depth mode name: " << e.what());
      } catch (...) {
        ROS_DEBUG_STREAM("Failed to get current depth mode name");
      }
    }
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM("Failed to get current preset: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get current preset: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get current preset");
  }

  try {
    const char* version = device_->getCurrentPresetDepthWorkModeVersion();
    if (version != nullptr) {
      response.preset_depth_work_mode_version = version;
    }
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM("Failed to get current preset depth work mode version: "
                     << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get current preset depth work mode version: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get current preset depth work mode version");
  }

  try {
    if (device_->isColorPresetSupported()) {
      const char* color_preset_name = device_->getCurrentColorPresetName();
      if (color_preset_name != nullptr && color_preset_name[0] != '\0') {
        response.color_preset = color_preset_name;
      }
    }
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM("Failed to get color preset: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get color preset: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get color preset");
  }

  try {
    response.preset_version = device_->getExtensionInfo("PresetVer");
  } catch (const ob::Error& e) {
    ROS_DEBUG_STREAM("Failed to get preset version: " << orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    ROS_DEBUG_STREAM("Failed to get preset version: " << e.what());
  } catch (...) {
    ROS_DEBUG_STREAM("Failed to get preset version");
  }

  response.success = true;
  response.message = "OK";
  return true;
}

bool OBCameraNode::getSDKVersionCallback(GetStringRequest& request, GetStringResponse& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  auto device_info = device_->getDeviceInfo();
  nlohmann::json data;
  data["firmware_version"] = device_info->firmwareVersion();
  data["supported_min_sdk_version"] = device_info->supportedMinSdkVersion();
  data["ros_sdk_version"] = OB_ROS_VERSION_STR;
  std::string major = std::to_string(ob::Version::getMajor());
  std::string minor = std::to_string(ob::Version::getMinor());
  std::string patch = std::to_string(ob::Version::getPatch());
  std::string version = major + "." + minor + "." + patch;
  data["ob_sdk_version"] = version;
  response.data = data.dump(2);
  response.success = true;
  return true;
}

bool OBCameraNode::toggleSensorCallback(std_srvs::SetBoolRequest& request,
                                        std_srvs::SetBoolResponse& response,
                                        const stream_index_pair& stream_index) {
  std::string msg;
  bool current_state = enable_stream_[stream_index];
  bool target_state = request.data;

  if (target_state == current_state && (!target_state || !enable_pipeline_ || pipeline_started_)) {
    msg = stream_name_[stream_index] + (target_state ? " Already ON" : " Already OFF");
    ROS_INFO_STREAM(msg);
    response.success = true;
    response.message = msg;
    return true;
  }
  ROS_INFO_STREAM("Toggling sensor " << stream_name_[stream_index]
                                     << (target_state ? " ON" : " OFF"));

  response.success = toggleSensor(stream_index, target_state, response.message);
  return true;
}

bool OBCameraNode::toggleSensor(const stream_index_pair& stream_index, bool enabled,
                                std::string& msg) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  const bool was_running = pipeline_started_;
  const bool was_enabled = enable_stream_.at(stream_index);
  auto requested = enable_stream_;
  requested[stream_index] = enabled;
  const bool any_video = std::any_of(IMAGE_STREAMS.begin(), IMAGE_STREAMS.end(),
                                     [&](const auto& index) { return requested.at(index); });
  bool transition_started = false;
  try {
    validateFrameAggregation(requested);
    if (enabled && !stream_profile_.at(stream_index)) {
      throw StreamConfigurationError("Missing stream profile for " + stream_name_.at(stream_index));
    }
    if (enable_pipeline_ && was_running && any_video && !interleave_frame_enable_) {
      auto next = buildPipelineConfig(requested, false);
      const bool changes_geometry =
          depth_registration_ && (stream_index == COLOR || stream_index == DEPTH);
      transition_started = true;
      // Let unrelated streams publish during the SDK call unless alignment changes frame geometry.
      if (!changes_geometry) {
        pipeline_->switchConfig(next);
      }
      std::unique_lock<std::shared_mutex> frames_lock(stream_toggle_mutex_);
      stopColorFrameThreads();
      clearColorFrameQueues();
      if (changes_geometry) {
        pipeline_->switchConfig(next);
      }
      enable_stream_[stream_index] = enabled;
      pipeline_config_ = next;
      startColorFrameThreads();
    } else {
      // Keep the existing standalone sensor and interleave startup sequences.
      transition_started = true;
      stopStreams();
      stopColorFrameThreads();
      clearColorFrameQueues();
      enable_stream_[stream_index] = enabled;
      if (any_video) {
        startStreams();
      }
    }
    msg = "Toggling sensor " + stream_name_[stream_index] + (enabled ? " on" : " off");
    return true;
  } catch (const ob::Error& e) {
    msg = formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    msg = e.what();
  }
  if (transition_started) {
    // A failed switch can leave some sensors running with the requested configuration.
    try {
      if (enable_pipeline_) {
        TRY_EXECUTE_BLOCK(pipeline_->stop());
        pipeline_started_ = false;
      } else {
        stopStreams();
      }
      stopColorFrameThreads();
      clearColorFrameQueues();
      enable_stream_[stream_index] = was_enabled;
      if (was_running || !enable_pipeline_) {
        startStreams();
      }
    } catch (const std::exception& e) {
      msg += std::string(". Failed to restore streams: ") + e.what();
    }
  }
  msg = "Failed to toggle " + stream_name_[stream_index] + ": " + msg;
  ROS_ERROR_STREAM(msg);
  return false;
}

bool OBCameraNode::setStreamProfileCallback(SetStreamProfileRequest& request,
                                            SetStreamProfileResponse& response) {
  try {
    std::vector<PendingStreamProfile> pending_profiles;
    std::string message;
    if (!validateStreamProfileRequest(request, pending_profiles, message)) {
      response.success = false;
      response.message = message;
      return false;
    }
    if (!applyStreamProfiles(pending_profiles, message)) {
      response.success = false;
      response.message = message;
      return false;
    }
    response.success = true;
    response.message = message;
    return true;
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
  }
  return false;
}

bool OBCameraNode::saveImagesCallback(std_srvs::EmptyRequest& request,
                                      std_srvs::EmptyResponse& response) {
  (void)request;
  (void)response;
  std::lock_guard<std::mutex> lock(save_images_mutex_);
  for (const auto& stream_index : IMAGE_STREAMS) {
    if (enable_stream_[stream_index]) {
      save_images_count_[stream_index] = 0;
      save_images_[stream_index].store(true, std::memory_order_release);
    } else {
      ROS_WARN_STREAM("Camera " << stream_name_[stream_index] << " is not enabled.");
    }
  }
  return true;
}

bool OBCameraNode::savePointCloudCallback(std_srvs::EmptyRequest& request,
                                          std_srvs::EmptyResponse& response) {
  (void)request;
  (void)response;
  save_point_cloud_ = true;
  save_colored_point_cloud_ = true;
  return true;
}

bool OBCameraNode::exportConfigJsonCallback(SetStringRequest& request,
                                            SetStringResponse& response) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  response.success = exportConfigJsonToFile(request.data, response.message);
  return true;
}

bool OBCameraNode::getCameraParamsCallback(orbbec_camera::GetCameraParamsRequest& request,
                                           orbbec_camera::GetCameraParamsResponse& response) {
  (void)request;
  try {
    OBCameraParam camera_param{};
    auto default_param = getCameraParam();
    if (isDepthRegistrationActive() && pipeline_started_ && pipeline_ != nullptr) {
      camera_param = pipeline_->getCameraParam();
    } else if (default_param) {
      camera_param = *default_param;
    } else {
      ROS_ERROR_STREAM("get camera param failed");
      response.message = "get camera param failed";
      return false;
    }
    response.l_intr_p[0] = camera_param.depthIntrinsic.fx;
    response.l_intr_p[1] = camera_param.depthIntrinsic.fy;
    response.l_intr_p[2] = camera_param.depthIntrinsic.cx;
    response.l_intr_p[3] = camera_param.depthIntrinsic.cy;
    response.r_intr_p[0] = camera_param.rgbIntrinsic.fx;
    response.r_intr_p[1] = camera_param.rgbIntrinsic.fy;
    response.r_intr_p[2] = camera_param.rgbIntrinsic.cx;
    response.r_intr_p[3] = camera_param.rgbIntrinsic.cy;
    for (int i = 0; i < 9; i++) {
      if (i < 3) {
        response.r2l_t[i] = camera_param.transform.trans[i];
      }
      response.r2l_r[i] = camera_param.transform.rot[i];
    }

  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get camera params: " << orbbec_camera::formatObErrorWithStatus(e));
    return false;
  }
  return true;
}

bool OBCameraNode::getSerialNumberCallback(GetStringRequest& request, GetStringResponse& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    auto device_info = device_->getDeviceInfo();
    response.data = device_info->serialNumber();
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get serial number: " << orbbec_camera::formatObErrorWithStatus(e));
    return false;
  }
  response.success = true;
  return true;
}

bool OBCameraNode::getDeviceTypeCallback(GetStringRequest& request, GetStringResponse& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  auto device_info = device_->getDeviceInfo();
  response.data = ObDeviceTypeToString(device_info->deviceType());
  response.success = true;
  return true;
}

bool OBCameraNode::getLrmMeasureDistanceCallback(GetInt32Request& request,
                                                 GetInt32Response& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    response.data = device_->getIntProperty(OB_PROP_LDP_MEASURE_DISTANCE_INT);
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM(
        "Failed to get ldp measure distance: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::getCameraInfoCallback(GetCameraInfoRequest& request,
                                         GetCameraInfoResponse& response,
                                         const stream_index_pair& stream_index) {
  (void)request;
  try {
    auto camera_param = pipeline_->getCameraParam();
    auto& intrinsic =
        stream_index == COLOR ? camera_param.rgbIntrinsic : camera_param.depthIntrinsic;
    auto& distortion =
        stream_index == COLOR ? camera_param.rgbDistortion : camera_param.depthDistortion;
    auto width = width_[stream_index];
    auto camera_info = convertToCameraInfo(intrinsic, distortion, width);
    response.info = camera_info;
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get camera info: " << orbbec_camera::formatObErrorWithStatus(e));
    return false;
  }
  return true;
}

bool OBCameraNode::resetCameraGainCallback(std_srvs::EmptyRequest& request,
                                           std_srvs::EmptyResponse& response,
                                           const stream_index_pair& stream_index) {
  (void)request;
  (void)response;
  auto data = default_gain_[stream_index];
  auto sensor = sensors_[stream_index];
  if (sensor) {
    try {
      auto range = sensor->getGainRange();
      if (data < range.min || data > range.max) {
        ROS_ERROR_STREAM("Failed to set gain: invalid value "
                         << data << ", valid range: " << range.min << " - " << range.max);
        return false;
      }
      sensor->setGain(data);
      const auto gain = sensor->getGain();
      if (stream_index == COLOR) {
        color_gain_ = gain;
      } else if (stream_index == DEPTH) {
        depth_gain_ = gain;
      } else if (stream_index == INFRA0 || stream_index == INFRA1 || stream_index == INFRA2) {
        ir_gain_ = gain;
      }
      return true;
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to set gain: " << orbbec_camera::formatObErrorWithStatus(e));
      return false;
    }
  } else {
    ROS_ERROR_STREAM("Failed to set gain: sensor is not initialized");
    return false;
  }
}

bool OBCameraNode::resetCameraExposureCallback(std_srvs::EmptyRequest& request,
                                               std_srvs::EmptyResponse& response,
                                               const stream_index_pair& stream_index) {
  (void)request;
  (void)response;
  auto data = default_exposure_[stream_index];
  auto sensor = sensors_[stream_index];
  if (sensor) {
    try {
      sensor->setExposure(data);
      if (stream_index == COLOR) {
        color_exposure_ = data;
      } else if (stream_index == DEPTH) {
        depth_exposure_ = data;
      } else if (stream_index == INFRA0 || stream_index == INFRA1 || stream_index == INFRA2) {
        ir_exposure_ = data;
      }
      return true;
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM("Failed to set exposure: " << orbbec_camera::formatObErrorWithStatus(e));
      return false;
    }
  } else {
    ROS_ERROR_STREAM("Failed to set exposure: sensor is not initialized");
    return false;
  }
}

bool OBCameraNode::resetCameraWhiteBalanceCallback(std_srvs::EmptyRequest& request,
                                                   std_srvs::EmptyResponse& response) {
  (void)request;
  (void)response;
  auto data = default_white_balance_;
  auto sensor = sensors_[COLOR];
  if (sensor) {
    try {
      auto range = sensor->getWhiteBalanceRange();
      if (data < range.min || data > range.max) {
        ROS_ERROR_STREAM("Failed to set white balance: invalid value");
        return false;
      }
      sensor->setWhiteBalance(data);
      color_white_balance_ = data;
      return true;
    } catch (const ob::Error& e) {
      ROS_ERROR_STREAM(
          "Failed to set white balance: " << orbbec_camera::formatObErrorWithStatus(e));
      return false;
    }
  } else {
    ROS_ERROR_STREAM("Failed to set white balance: sensor is not initialized");
    return false;
  }
}

bool OBCameraNode::switchIRModeCallback(SetInt32Request& request, SetInt32Response& response) {
  try {
    device_->setIntProperty(OB_PROP_SWITCH_IR_MODE_INT, request.data);
    return true;
  } catch (const ob::Error& e) {
    std::stringstream ss;
    ss << "Failed to switch IR mode: " << orbbec_camera::formatObErrorWithStatus(e);
    ROS_ERROR_STREAM("Failed to switch IR mode: " << orbbec_camera::formatObErrorWithStatus(e));
    response.message = ss.str();
    return false;
  }
}

bool OBCameraNode::switchIRDataSourceChannelCallback(SetStringRequest& request,
                                                     SetStringResponse& response) {
  if (request.data != "left" && request.data != "right") {
    ROS_ERROR_STREAM("Failed to switch IR data source channel: invalid channel name(left/right)");
    return false;
  }
  try {
    int data = request.data == "left" ? 0 : 1;
    device_->setIntProperty(OB_PROP_IR_CHANNEL_DATA_SOURCE_INT, data);
    return true;
  } catch (const ob::Error& e) {
    std::stringstream ss;
    ss << "Failed to switch IR data source channel: " << orbbec_camera::formatObErrorWithStatus(e);
    ROS_ERROR_STREAM(
        "Failed to switch IR data source channel: " << orbbec_camera::formatObErrorWithStatus(e));
    response.message = ss.str();
    return false;
  }
  return false;
}

bool OBCameraNode::setWriteCustomerData(SetStringRequest& request, SetStringResponse& response) {
  if (request.data.empty() || request.data.size() > kMaxCustomerDataSize) {
    response.message = "Customer data must contain 1 to 65532 bytes";
    return false;
  }
  try {
    device_->writeCustomerData(request.data.data(), static_cast<uint32_t>(request.data.size()));
    if (readCustomerData(device_) != request.data) {
      response.message = "Customer data readback mismatch";
      return false;
    }
    response.message = "set write customer data is " + request.data;
    return true;
  } catch (const ob::Error& e) {
    response.message = "Failed to write or verify customer data: " + formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    response.message = e.what();
  }
  ROS_ERROR_STREAM(response.message);
  return false;
}

bool OBCameraNode::setReadCustomerData(GetStringRequest& request, GetStringResponse& response) {
  (void)request;
  try {
    // Erased storage can contain 0xff bytes that ROS Python string clients cannot decode.
    response.data =
        boost::locale::conv::utf_to_utf<char>(readCustomerData(device_), boost::locale::conv::stop);
    response.message = "read customer data is " + response.data;
    return true;
  } catch (const boost::locale::conv::conversion_error&) {
    response.message = "Customer data is not valid UTF-8 text";
    return false;
  } catch (const ob::Error& e) {
    response.message = "Failed to read customer data: " + formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    response.message = e.what();
  }
  ROS_ERROR_STREAM(response.message);
  return false;
}
bool OBCameraNode::getLaserStatusCallback(GetBoolRequest& request, GetBoolResponse& response) {
  (void)request;
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    if (isPropertyReadable(device_, OB_PROP_LASER_CONTROL_INT)) {
      response.data = device_->getBoolProperty(OB_PROP_LASER_CONTROL_INT) ? true : false;
    } else if (isPropertyReadable(device_, OB_PROP_LASER_BOOL)) {
      response.data = device_->getBoolProperty(OB_PROP_LASER_BOOL) ? true : false;
    } else {
      response.message = "Laser property is not supported";
      response.success = false;
      return false;
    }
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM("Failed to get laser status: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    return false;
  }
  return true;
}

bool OBCameraNode::setPointCloudDecimationCallback(SetInt32Request& request,
                                                   SetInt32Response& response) {
  try {
    if (request.data < 1 || request.data > 8) {
      ROS_ERROR_STREAM("Point cloud decimation factor " << request.data << " out of range (1-8)");
      response.success = false;
      return false;
    }

    point_cloud_decimation_filter_factor_ = request.data;

    ROS_INFO_STREAM("Set point cloud decimation factor to: " << request.data);
    response.success = true;
    return true;
  } catch (const ob::Error& e) {
    ROS_ERROR_STREAM(
        "Failed to set point cloud decimation: " << orbbec_camera::formatObErrorWithStatus(e));
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
    return false;
  } catch (const std::exception& e) {
    ROS_ERROR_STREAM("Failed to set point cloud decimation: " << e.what());
    response.success = false;
    response.message = e.what();
    return false;
  }
}

bool OBCameraNode::getPointCloudDecimationCallback(GetInt32Request& request,
                                                   GetInt32Response& response) {
  (void)request;
  try {
    response.data = point_cloud_decimation_filter_factor_;
    response.success = true;
    response.message = "Successfully retrieved point cloud decimation factor";
    return true;
  } catch (const std::exception& e) {
    ROS_ERROR_STREAM("Failed to get point cloud decimation: " << e.what());
    response.success = false;
    response.message = e.what();
    return false;
  }
}

bool OBCameraNode::setDisparityRangeModeCallback(SetInt32Request& request,
                                                 SetInt32Response& response) {
  try {
    if (!device_->isPropertySupported(OB_PROP_DISP_SEARCH_RANGE_MODE_INT, OB_PERMISSION_WRITE)) {
      return setDisparityServiceFailure(response,
                                        "Current device does not support disparity range mode");
    }

    const bool allow_set = isGemini435LePID(device_info_->pid()) ||
                           (enable_stream_.count(DEPTH) > 0 && enable_stream_.at(DEPTH));
    if (!allow_set) {
      return setDisparityServiceFailure(
          response, "Disparity range mode can only be set when depth stream is enabled");
    }

    const int depth_width = width_.count(DEPTH) > 0 ? width_.at(DEPTH) : 0;
    const int depth_height = height_.count(DEPTH) > 0 ? height_.at(DEPTH) : 0;
    if (isGemini330SeriesForDisparity(device_info_->pid()) &&
        !isSupportedDisparityResolutionForPid(device_info_->pid(), depth_width, depth_height)) {
      return setDisparityServiceFailure(
          response, "Current depth resolution " + std::to_string(depth_width) + "x" +
                        std::to_string(depth_height) + " is not supported. " +
                        getDisparityResolutionHintByPid(device_info_->pid()));
    }

    auto range = device_->getIntPropertyRange(OB_PROP_DISP_SEARCH_RANGE_MODE_INT);
    const int requested_mode_value = request.data;
    int hw_mode_index = -1;
    if (requested_mode_value == 64) {
      hw_mode_index = 0;
    } else if (requested_mode_value == 128) {
      hw_mode_index = 1;
    } else if (requested_mode_value == 256) {
      hw_mode_index = 2;
    }

    if (hw_mode_index < range.min || hw_mode_index > range.max) {
      std::string supported_mode;
      for (int i = range.min; i <= range.max; ++i) {
        supported_mode += (i == 0)   ? "64"
                          : (i == 1) ? "/128"
                          : (i == 2) ? "/256"
                                     : "/" + std::to_string(i);
      }
      return setDisparityServiceFailure(
          response, "Invalid disparity range mode. Allowed values:" + supported_mode);
    }

    device_->setIntProperty(OB_PROP_DISP_SEARCH_RANGE_MODE_INT, hw_mode_index);
    auto current_mode_index = device_->getIntProperty(OB_PROP_DISP_SEARCH_RANGE_MODE_INT);
    auto current_mode_value = (current_mode_index == 0)   ? 64
                              : (current_mode_index == 1) ? 128
                              : (current_mode_index == 2) ? 256
                                                          : current_mode_index;
    disparity_range_mode_ = current_mode_value;
    response.success = true;
    response.message = "disparity_range_mode updated to " + std::to_string(current_mode_value);
    ROS_INFO_STREAM(response.message);
    return true;
  } catch (const ob::Error& e) {
    return setDisparityServiceFailure(response, orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    return setDisparityServiceFailure(response, e.what());
  } catch (...) {
    return setDisparityServiceFailure(response, "unknown error");
  }
}

bool OBCameraNode::setDisparitySearchOffsetCallback(SetInt32Request& request,
                                                    SetInt32Response& response) {
  try {
    if (!device_->isPropertySupported(OB_PROP_DISP_SEARCH_OFFSET_INT, OB_PERMISSION_WRITE)) {
      return setDisparityServiceFailure(response,
                                        "Current device does not support disparity search offset");
    }

    const bool allow_set = isGemini435LePID(device_info_->pid()) ||
                           (enable_stream_.count(DEPTH) > 0 && enable_stream_.at(DEPTH));
    if (!allow_set) {
      return setDisparityServiceFailure(
          response, "Disparity search offset can only be set when depth stream is enabled");
    }

    const int depth_width = width_.count(DEPTH) > 0 ? width_.at(DEPTH) : 0;
    const int depth_height = height_.count(DEPTH) > 0 ? height_.at(DEPTH) : 0;
    if (isGemini330SeriesForDisparity(device_info_->pid()) &&
        !isSupportedDisparityResolutionForPid(device_info_->pid(), depth_width, depth_height)) {
      return setDisparityServiceFailure(
          response, "Current depth resolution " + std::to_string(depth_width) + "x" +
                        std::to_string(depth_height) + " is not supported. " +
                        getDisparityResolutionHintByPid(device_info_->pid()));
    }

    auto range = device_->getIntPropertyRange(OB_PROP_DISP_SEARCH_OFFSET_INT);
    if (request.data < range.min || request.data > range.max) {
      return setDisparityServiceFailure(
          response, "Invalid disparity search offset. Allowed values:" + std::to_string(range.min) +
                        " to " + std::to_string(range.max));
    }

    device_->setIntProperty(OB_PROP_DISP_SEARCH_OFFSET_INT, request.data);
    auto current_offset = device_->getIntProperty(OB_PROP_DISP_SEARCH_OFFSET_INT);
    disparity_search_offset_ = current_offset;
    ROS_INFO_STREAM("Set disparity_search_offset to " << current_offset);
    response.success = true;
    response.message = "disparity_search_offset updated to " + std::to_string(current_offset);
    return true;
  } catch (const ob::Error& e) {
    return setDisparityServiceFailure(response, orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    return setDisparityServiceFailure(response, e.what());
  } catch (...) {
    return setDisparityServiceFailure(response, "unknown error");
  }
}

bool OBCameraNode::setSyncIoVoltageLevelCallback(SetInt32Request& request,
                                                 SetInt32Response& response) {
  std::lock_guard<decltype(device_lock_)> lock(device_lock_);
  try {
    if (!device_->isPropertySupported(OB_PROP_USB_SYNC_VOLTAGE_LEVEL_INT,
                                      OB_PERMISSION_READ_WRITE)) {
      response.success = false;
      response.message = "Current device does not support sync IO voltage level";
      return true;
    }

    auto range = device_->getIntPropertyRange(OB_PROP_USB_SYNC_VOLTAGE_LEVEL_INT);
    if (request.data < range.min || request.data > range.max) {
      response.success = false;
      response.message =
          "Invalid sync IO voltage level. Allowed values:" + std::to_string(range.min) + " to " +
          std::to_string(range.max);
      return true;
    }

    device_->setIntProperty(OB_PROP_USB_SYNC_VOLTAGE_LEVEL_INT, request.data);
    sync_io_voltage_level_ = device_->getIntProperty(OB_PROP_USB_SYNC_VOLTAGE_LEVEL_INT);
    response.success = true;
    response.message = "sync_io_voltage_level updated to " + std::to_string(sync_io_voltage_level_);
    ROS_INFO_STREAM(response.message);
  } catch (const ob::Error& e) {
    response.success = false;
    response.message = orbbec_camera::formatObErrorWithStatus(e);
  } catch (const std::exception& e) {
    response.success = false;
    response.message = e.what();
  } catch (...) {
    response.success = false;
    response.message = "unknown error";
  }
  return true;
}

void OBCameraNode::setAEReferenceStreamCallback(const SetStringRequest& request,
                                                SetStringResponse& response) {
  try {
    if (device_->isPropertySupported(OB_PROP_DEVICE_AE_REFERENCE_INT, OB_PERMISSION_WRITE) &&
        (request.data == "depth" || request.data == "color")) {
      device_->setIntProperty(OB_PROP_DEVICE_AE_REFERENCE_INT, request.data == "depth" ? 0 : 1);
      ae_reference_stream_ = request.data;
      response.success = true;
      response.message = "set AE reference stream success";
    } else {
      response.success = false;
      response.message = "set AE reference stream failed";
    }
  } catch (...) {
    response.success = false;
    response.message = "exception occurred";
  }
}

void OBCameraNode::setAEStrategyCallback(const SetStringRequest& request,
                                         SetStringResponse& response) {
  try {
    if (device_->isPropertySupported(OB_PROP_DEVICE_AE_STRATEGY_INT, OB_PERMISSION_WRITE) &&
        (request.data == "default" || request.data == "motion")) {
      device_->setIntProperty(OB_PROP_DEVICE_AE_STRATEGY_INT, request.data == "motion" ? 1 : 0);
      ae_strategy_ = request.data;
      response.success = true;
      response.message = "set AE strategy success";
    } else {
      response.success = false;
      response.message = "set AE strategy failed";
    }
  } catch (...) {
    response.success = false;
    response.message = "exception occurred";
  }
}

bool OBCameraNode::setImageRegistrationModeCallback(SetStringRequest& request,
                                                    SetStringResponse& response) {
  auto mode = request.data;
  std::transform(mode.begin(), mode.end(), mode.begin(),
                 [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });
  if (mode != "OFF" && mode != "HW_D2C" && mode != "SW_D2C" && mode != "SW_C2D") {
    response.success = false;
    response.message = "Invalid image registration mode '" + request.data +
                       "'. Valid values: OFF, HW_D2C, SW_D2C, SW_C2D";
    return false;
  }

  std::lock_guard<std::recursive_mutex> lock(device_lock_);

  if (mode != "OFF" && (!enable_stream_[COLOR] || !enable_stream_[DEPTH])) {
    response.success = false;
    response.message =
        "Image registration mode " + mode + " requires both color and depth streams to be enabled";
    return false;
  }

  if (frame_aggregate_mode_ == "depth_ir_pair" && (mode == "SW_D2C" || mode == "SW_C2D")) {
    response.message = "Software alignment requires color and depth in the same frame set";
    return false;
  }
  const bool old_depth_registration = depth_registration_;
  const std::string old_align_mode = align_mode_;
  const OBStreamType old_align_target_stream = align_target_stream_;
  const bool was_running = pipeline_started_.load();

  auto mode_from_state = [](bool depth_registration, const std::string& align_mode,
                            OBStreamType align_target_stream) {
    if (!depth_registration) {
      return std::string("OFF");
    }
    if (align_mode == "HW") {
      return std::string("HW_D2C");
    }
    return align_target_stream == OB_STREAM_DEPTH ? std::string("SW_C2D") : std::string("SW_D2C");
  };
  const auto old_mode =
      mode_from_state(old_depth_registration, old_align_mode, old_align_target_stream);

  auto apply_image_registration_mode = [this](const std::string& mode) {
    if (mode == "OFF") {
      depth_registration_ = false;
      align_mode_ = "HW";
      align_target_stream_ = OB_STREAM_COLOR;
    } else if (mode == "HW_D2C") {
      depth_registration_ = true;
      align_mode_ = "HW";
      align_target_stream_ = OB_STREAM_COLOR;
    } else {
      depth_registration_ = true;
      align_mode_ = "SW";
      align_target_stream_ = mode == "SW_C2D" ? OB_STREAM_DEPTH : OB_STREAM_COLOR;
    }
    align_filter_.reset();
    syncSoftwareAlignment();
  };

  auto restore_old_mode = [this, old_depth_registration, old_align_mode,
                           old_align_target_stream]() {
    depth_registration_ = old_depth_registration;
    align_mode_ = old_align_mode;
    align_target_stream_ = old_align_target_stream;
    align_filter_.reset();
    syncSoftwareAlignment();
  };

  auto rollback_after_error = [&](const std::string& error_message) {
    try {
      stopColorFrameThreads();
      clearColorFrameQueues();
      restore_old_mode();
      if (was_running && !pipeline_started_.load()) {
        startStreams();
      }
      response.message = "Failed to set image registration mode to " + mode + ": " + error_message +
                         ". Rolled back to " + old_mode;
    } catch (const std::exception& rollback_error) {
      response.message = "Failed to set image registration mode to " + mode + ": " + error_message +
                         ". Rollback to " + old_mode + " also failed: " + rollback_error.what();
    } catch (...) {
      response.message = "Failed to set image registration mode to " + mode + ": " + error_message +
                         ". Rollback to " + old_mode + " also failed";
    }
    response.success = false;
  };

  try {
    if (was_running) {
      stopStreams();
    }
    stopColorFrameThreads();
    clearColorFrameQueues();

    apply_image_registration_mode(mode);

    if (was_running) {
      startStreams();
      response.message = "Image registration mode changed from " + old_mode + " to " + mode +
                         "; streams restarted";
    } else {
      response.message = "Image registration mode set to " + mode + "; streams remain stopped";
    }
    response.success = true;
    return true;
  } catch (const ob::Error& e) {
    rollback_after_error(orbbec_camera::formatObErrorWithStatus(e));
  } catch (const std::exception& e) {
    rollback_after_error(e.what());
  } catch (...) {
    rollback_after_error("unknown error");
  }
  return false;
}
}  // namespace orbbec_camera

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
#include "ros/ros.h"
#include "orbbec_camera/ob_camera_node_driver.h"
#include <malloc.h>
#include <stdexcept>

int main(int argc, char** argv) {
  mallopt(M_TRIM_THRESHOLD, 1024 * 1024 * 10);
  mallopt(M_TOP_PAD, 128 * 1024);
  ros::init(argc, argv, "orbbec_camera");
  ros::NodeHandle nh;
  ros::NodeHandle nh_private("~");
  try {
    orbbec_camera::OBCameraNodeDriver ob_camera_node_factory(nh, nh_private);
    ros::spin();
    ros::shutdown();
  } catch (const std::invalid_argument& e) {
    ROS_FATAL_STREAM("Invalid camera parameter: " << e.what());
    return 1;
  }
  return 0;
}

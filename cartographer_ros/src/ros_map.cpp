/*
 * Copyright 2017 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * Changes from Qualcomm Innovation Center, Inc. are provided under the following license:
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "cartographer_ros/ros_map.h"

namespace cartographer_ros {

// TODO: png ?
bool WritePgm(const ::cartographer::io::Image& image, const double resolution,
              ::cartographer::io::FileWriter* file_writer) {
  const std::string header =
      "P5\n# Cartographer map; " + std::to_string(resolution) + " m/pixel\n" +
      std::to_string(image.width()) + " " + std::to_string(image.height()) + "\n255\n";
  bool write_done = file_writer->Write(header.data(), header.size());
  if (!write_done) {return false;}
  for (int y = 0; y < image.height(); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      const char color = image.GetPixel(x, y)[0];
      write_done = file_writer->Write(&color, 1);
      if (!write_done) { return false; }
    }
  }
  return true;
}

bool WriteYaml(const double resolution, const Eigen::Vector2d& origin,
               const std::string& pgm_filename,
               ::cartographer::io::FileWriter* file_writer) {
  // Magic constants taken directly from ros map_saver code:
  // https://github.com/ros-planning/navigation/blob/ac41d2480c4cf1602daf39a6e9629142731d92b0/map_server/src/map_saver.cpp#L114
  // TODO: check ROS2 map format
  const std::string output =
      "image: " + pgm_filename + "\n" +
      "resolution: " + std::to_string(resolution) + "\n"
      "origin: [" +  std::to_string(origin.x()) + ", " +
      std::to_string(origin.y()) + ", 0.0]\n" +
      "negate: 0\n"
      "occupied_thresh: 0.65\n"
      "free_thresh: 0.196\n";
  bool write_done = file_writer->Write(output.data(), output.size());
  return write_done;
}

}  // namespace cartographer_ros

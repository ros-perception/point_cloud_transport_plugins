/*
 * Copyright (c) 2023, Open Source Robotics Foundation, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *    * Redistributions of source code must retain the above copyright
 *      notice, this list of conditions and the following disclaimer.
 *
 *    * Redistributions in binary form must reproduce the above copyright
 *      notice, this list of conditions and the following disclaimer in the
 *      documentation and/or other materials provided with the distribution.
 *
 *    * Neither the name of the copyright holder nor the names of its
 *      contributors may be used to endorse or promote products derived from
 *      this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <zstd.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <point_cloud_interfaces/point_cloud2_layout.hpp>

#include <zstd_point_cloud_transport/zstd_publisher.hpp>

namespace zstd_point_cloud_transport
{

void ZstdPublisher::declareParameters(const std::string & base_topic)
{
  rcl_interfaces::msg::ParameterDescriptor encode_level_paramDescriptor;
  encode_level_paramDescriptor.name = "zstd_encode_level";
  encode_level_paramDescriptor.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  encode_level_paramDescriptor.description =
    "0 = minimum compression, but the maximum compression 10";
  encode_level_paramDescriptor.set__integer_range(
    {rcl_interfaces::msg::IntegerRange()
      .set__from_value(-1)
      .set__to_value(9)
      .set__step(1)});
  declareParam<int>(
    encode_level_paramDescriptor.name, this->encode_level_,
    encode_level_paramDescriptor);
  getParam<int>(encode_level_paramDescriptor.name, this->encode_level_);

  auto param_change_callback =
    [this](const std::vector<rclcpp::Parameter> & parameters) -> rcl_interfaces::msg::
    SetParametersResult
    {
      auto result = rcl_interfaces::msg::SetParametersResult();
      result.successful = true;
      for (auto parameter : parameters) {
        if (parameter.get_name().ends_with("zstd_encode_level")) {
          this->encode_level_ = static_cast<int>(parameter.as_int());
          if (!(this->encode_level_ >= -1 && this->encode_level_ <= 9)) {
            RCLCPP_ERROR_STREAM(
              getLogger(), "encode_level value range should be between [0, 10] ");
          }
          return result;
        }
      }
      return result;
    };
  setParamCallback(param_change_callback);
}

std::string ZstdPublisher::getDataType() const
{
  return "point_cloud_interfaces/msg/CompressedPointCloud2";
}

ZstdPublisher::TypedEncodeResult ZstdPublisher::encodeTyped(
  const sensor_msgs::msg::PointCloud2 & raw) const
{
  const auto layout = point_cloud_interfaces::validatePointCloud2(raw);
  if (!layout) {
    return tl::make_unexpected(layout.error());
  }

  // Short-circuit for empty messages.
  if (layout->declared_points == 0) {
    point_cloud_interfaces::msg::CompressedPointCloud2 compressed;
    point_cloud_interfaces::copyCloudMetadata(compressed, raw);
    compressed.format = getTransportName();
    return compressed;
  }

  const size_t est_compress_size = ZSTD_compressBound(raw.data.size());

  if (est_compress_size > point_cloud_interfaces::kDefaultMaxPointCloud2DataSize) {
    return tl::make_unexpected("Compressed message size exceeds maximum allowed size");
  }

  point_cloud_interfaces::msg::CompressedPointCloud2 compressed;
  try {
    compressed.compressed_data.resize(est_compress_size);
  } catch (const std::exception & e) {
    return tl::make_unexpected(std::string("failed to allocate the point cloud: ") + e.what());
  }

  const size_t compress_size = ZSTD_compressCCtx(
    this->zstd_context_.get(),
    compressed.compressed_data.data(),
    est_compress_size,
    raw.data.data(),
    raw.data.size(),
    this->encode_level_);

  if (ZSTD_isError(compress_size)) {
    return tl::make_unexpected(
      std::string("Zstd compression failed: ") + ZSTD_getErrorName(compress_size));
  }

  if (compress_size > point_cloud_interfaces::kDefaultMaxPointCloud2DataSize) {
    return tl::make_unexpected("Compressed message size exceeds maximum allowed size");
  }

  try {
    compressed.compressed_data.resize(compress_size);
  } catch (const std::exception & e) {
    return tl::make_unexpected(std::string("failed to allocate the point cloud: ") + e.what());
  }

  point_cloud_interfaces::copyCloudMetadata(compressed, raw);
  compressed.format = getTransportName();

  return compressed;
}

}  // namespace zstd_point_cloud_transport

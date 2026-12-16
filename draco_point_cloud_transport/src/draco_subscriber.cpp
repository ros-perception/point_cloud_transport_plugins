/*
 * Copyright (c) 2023, Czech Technical University in Prague
 * Copyright (c) 2019, paplhjak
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

#include <draco/point_cloud/point_cloud.h>
#include <draco/compression/decode.h>

#include <cstdint>
#include <format>  // NOLINT(build/include_order)
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <draco_point_cloud_transport/cloud.hpp>  // NOLINT(build/include_order)
#include <draco_point_cloud_transport/conversion_utilities.h>  // NOLINT(build/include_order)
#include <point_cloud_interfaces/msg/compressed_point_cloud2.hpp>
#include <rcpputils/tl_expected/expected.hpp>

#include <draco_point_cloud_transport/draco_subscriber.hpp>

namespace draco_point_cloud_transport
{
void DracoSubscriber::declareParameters()
{
  declareParam<bool>(std::string("SkipDequantizationPOSITION"), false);
  getParam<bool>(std::string("SkipDequantizationPOSITION"), config_.SkipDequantizationPOSITION);
  declareParam<bool>(std::string("SkipDequantizationNORMAL"), false);
  getParam<bool>(std::string("SkipDequantizationNORMAL"), config_.SkipDequantizationNORMAL);
  declareParam<bool>(std::string("SkipDequantizationCOLOR"), false);
  getParam<bool>(std::string("SkipDequantizationCOLOR"), config_.SkipDequantizationCOLOR);
  declareParam<bool>(std::string("SkipDequantizationTEX_COORD"), false);
  getParam<bool>(std::string("SkipDequantizationTEX_COORD"), config_.SkipDequantizationTEX_COORD);
  declareParam<bool>(std::string("SkipDequantizationGENERIC"), false);
  getParam<bool>(std::string("SkipDequantizationGENERIC"), config_.SkipDequantizationGENERIC);

  auto param_change_callback =
    [this](std::vector<rclcpp::Parameter> parameters) -> rcl_interfaces::msg::SetParametersResult
    {
      auto result = rcl_interfaces::msg::SetParametersResult();
      result.successful = true;
      for (auto parameter : parameters) {
        if (parameter.get_name().ends_with("SkipDequantizationPOSITION")) {
          config_.SkipDequantizationPOSITION = parameter.as_bool();
          return result;
        } else if (parameter.get_name().ends_with("SkipDequantizationNORMAL")) {
          config_.SkipDequantizationNORMAL = parameter.as_bool();
          return result;
        } else if (parameter.get_name().ends_with("SkipDequantizationCOLOR")) {
          config_.SkipDequantizationCOLOR = parameter.as_bool();
          return result;
        } else if (parameter.get_name().ends_with("SkipDequantizationTEX_COORD")) {
          config_.SkipDequantizationTEX_COORD = parameter.as_bool();
          return result;
        } else if (parameter.get_name().ends_with("SkipDequantizationGENERIC")) {
          config_.SkipDequantizationGENERIC = parameter.as_bool();
          return result;
        }
      }
      return result;
    };
  setParamCallback(param_change_callback);
}

namespace
{
//! Size of the data that a field describes, in bytes.
tl::expected<size_t, std::string> fieldWidth(const sensor_msgs::msg::PointField & field)
{
  size_t field_size {0u};
  try {
    field_size = cras::sizeOfPointField(field.datatype);
  } catch (const std::runtime_error & e) {
    return tl::make_unexpected(std::string(e.what()));
  }

  if (field.count > std::numeric_limits<size_t>::max() / field_size) {
    return tl::make_unexpected("Field size overflows the addressable range.");
  }

  return field_size * static_cast<size_t>(field.count);
}
}  // namespace

//! Method for converting into sensor_msgs::msg::PointCloud2
tl::expected<bool, std::string> convertDracoToPC2(
  const draco::PointCloud & pc,
  const point_cloud_interfaces::msg::CompressedPointCloud2 & compressed_PC2,
  sensor_msgs::msg::PointCloud2 & PC2)
{
  // number of all attributes of point cloud
  const int32_t number_of_attributes = pc.num_attributes();

  if (number_of_attributes < 0) {
    return tl::make_unexpected("Draco point cloud has an invalid number of attributes.");
  }

  // The loop below indexes compressed_PC2.fields[att_id] for every attribute,
  // so the decoded cloud must not advertise more attributes than the message
  // has fields, otherwise we would read out of bounds.
  if (static_cast<size_t>(number_of_attributes) > compressed_PC2.fields.size()) {
    return tl::make_unexpected(
      "Decoded Draco point cloud has more attributes than the message has fields.");
  }

  // byte size of one point
  const uint32_t point_step = compressed_PC2.point_step;

  if (point_step == 0) {
    return tl::make_unexpected("Point step cannot be zero.");
  }

  // All the fields are copied to the resulting message and their consumers locate the data
  // by the offset and the point step, so every field has to fit into a single point, not
  // only the ones that the decoded cloud has an attribute for.
  std::vector<size_t> field_widths;
  field_widths.reserve(compressed_PC2.fields.size());
  for (const auto & field : compressed_PC2.fields) {
    const auto width = fieldWidth(field);
    if (!width) {
      return tl::make_unexpected(width.error());
    }
    if (width.value() > point_step || field.offset > point_step - width.value()) {
      return tl::make_unexpected("Field " + field.name + " does not fit into point step.");
    }
    field_widths.push_back(width.value());
  }

  // number of points in pointcloud
  const draco::PointIndex::ValueType number_of_points = pc.num_points();

  const uint64_t declared_points = static_cast<uint64_t>(compressed_PC2.width) *
    static_cast<uint64_t>(compressed_PC2.height);

  if (static_cast<uint64_t>(number_of_points) != declared_points) {
    return tl::make_unexpected("Draco point cloud size does not match compressed message.");
  }

  const uint64_t row_step = static_cast<uint64_t>(compressed_PC2.width) * point_step;

  if (row_step > std::numeric_limits<uint32_t>::max()) {
    return tl::make_unexpected("Row step of the decoded point cloud does not fit into a message.");
  }

  const uint64_t data_size = static_cast<uint64_t>(compressed_PC2.height) * row_step;

  if (data_size > std::numeric_limits<uint32_t>::max()) {
    return tl::make_unexpected(
      "Decoded Draco point cloud does not fit into a single PointCloud2 message.");
  }

  try {
    PC2.data.resize(static_cast<size_t>(data_size));
  } catch (const std::exception & e) {
    return tl::make_unexpected(
      std::string("Failed to allocate the point cloud data: ") + e.what());
  }

  // for each attribute
  for (int32_t att_id = 0; att_id < number_of_attributes; att_id++) {
    // get attribute
    const draco::PointAttribute * attribute = pc.attribute(att_id);

    // check if attribute is valid
    if (!attribute->IsValid()) {
      return tl::make_unexpected(
        std::string(
          "In point_cloud_transport::DracoToPC2, attribute of Draco pointcloud is not valid!"));
    }

    const auto & field = compressed_PC2.fields[att_id];

    // get offset of attribute in data structure
    const uint32_t attribute_offset = field.offset;
    const size_t field_width = field_widths[att_id];

    if (attribute->byte_stride() > field_width) {
      return tl::make_unexpected("Attribute does not fit into the field.");
    }

    // GetValue() copies a whole attribute value from the position of the passed value index
    // and the loop below uses the point index as that index. The attribute must therefore
    // hold a distinct value for every point, otherwise we would read outside of it.
    if (!attribute->is_mapping_identity() ||
      attribute->size() < static_cast<size_t>(number_of_points))
    {
      return tl::make_unexpected(
        "Decoded Draco attribute does not contain a value for every point.");
    }

    // for each point in point cloud
    for (draco::PointIndex::ValueType point_index = 0; point_index < number_of_points;
      point_index++)
    {
      const auto data_offset = static_cast<size_t>(point_step) * point_index + attribute_offset;

      // get pointer to corresponding memory in PointCloud2 data
      uint8_t * out_data = &PC2.data[data_offset];

      // read value from Draco pointcloud to out_data
      attribute->GetValue(draco::AttributeValueIndex(point_index), out_data);
    }
  }

  // copy PointCloud2 description (header, width, ...)
  copyCloudMetadata(PC2, compressed_PC2);
  // the copy above takes the row step from the message, but the decoded points are stored
  // without any padding, so the declared value does not have to match the data
  PC2.row_step = static_cast<uint32_t>(row_step);

  return true;
}

DracoSubscriber::DecodeResult DracoSubscriber::decodeTyped(
  const point_cloud_interfaces::msg::CompressedPointCloud2 & compressed) const
{
  // get size of buffer with compressed data in Bytes
  uint32_t compressed_data_size = static_cast<uint32_t>(compressed.compressed_data.size());

  // empty buffer
  if (compressed_data_size == 0) {
    return tl::make_unexpected("Received compressed Draco message with zero length.");
  }

  draco::DecoderBuffer decode_buffer;

  // Sets the buffer's internal data. Note that no copy of the input data is
  // made so the data owner needs to keep the data valid and unchanged for
  // runtime of the decoder. `compressed` outlives this call, so point directly
  // at its buffer instead of copying it.
  decode_buffer.Init(
    reinterpret_cast<const char *>(compressed.compressed_data.data()), compressed_data_size);

  // create decoder object
  draco::Decoder decoder;
  // set decoder from dynamic reconfiguration
  if (config_.SkipDequantizationPOSITION) {
    decoder.SetSkipAttributeTransform(draco::GeometryAttribute::POSITION);
  }
  if (config_.SkipDequantizationNORMAL) {
    decoder.SetSkipAttributeTransform(draco::GeometryAttribute::NORMAL);
  }
  if (config_.SkipDequantizationCOLOR) {
    decoder.SetSkipAttributeTransform(draco::GeometryAttribute::COLOR);
  }
  if (config_.SkipDequantizationTEX_COORD) {
    decoder.SetSkipAttributeTransform(draco::GeometryAttribute::TEX_COORD);
  }
  if (config_.SkipDequantizationGENERIC) {
    decoder.SetSkipAttributeTransform(draco::GeometryAttribute::GENERIC);
  }

  // decode buffer into draco point cloud
  const auto res = decoder.DecodePointCloudFromBuffer(&decode_buffer);
  if (!res.ok()) {
    return tl::make_unexpected(
      std::format(
        "Draco decoder returned code {}: {}.",
        static_cast<int>(res.status().code()), res.status().error_msg()));
  }

  const std::unique_ptr<draco::PointCloud> & decoded_pc = res.value();

  auto message = std::make_shared<sensor_msgs::msg::PointCloud2>();
  const auto convertRes = convertDracoToPC2(*decoded_pc, compressed, *message);
  if (!convertRes) {
    return tl::make_unexpected(convertRes.error());
  }

  return message;
}

}  // namespace draco_point_cloud_transport

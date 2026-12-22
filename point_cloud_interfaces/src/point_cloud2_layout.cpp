/*
 * Copyright (c) 2026, Czech Technical University in Prague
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

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <point_cloud_interfaces/point_cloud2_layout.hpp>
#include <point_cloud_interfaces/msg/compressed_point_cloud2.hpp>
#include <rcpputils/tl_expected/expected.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace point_cloud_interfaces
{

tl::expected<uint32_t, std::string> sizeOfPointFieldType(
  const sensor_msgs::msg::PointField::_datatype_type field_type)
{
  switch (field_type) {
    case sensor_msgs::msg::PointField::BOOL:
      return 1U;
    case sensor_msgs::msg::PointField::INT8:
      return 1U;
    case sensor_msgs::msg::PointField::UINT8:
      return 1U;
    case sensor_msgs::msg::PointField::INT16:
      return 2U;
    case sensor_msgs::msg::PointField::UINT16:
      return 2U;
    case sensor_msgs::msg::PointField::INT32:
      return 4U;
    case sensor_msgs::msg::PointField::UINT32:
      return 4U;
    case sensor_msgs::msg::PointField::INT64:
      return 8U;
    case sensor_msgs::msg::PointField::UINT64:
      return 8U;
    case sensor_msgs::msg::PointField::FLOAT32:
      return 4U;
    case sensor_msgs::msg::PointField::FLOAT64:
      return 8U;
    default:
      return tl::make_unexpected("Field has an invalid data type.");
  }
}

tl::expected<uint32_t, std::string> sizeOfPointField(
  const sensor_msgs::msg::PointField & field)
{
  const auto maybe_field_type_size = sizeOfPointFieldType(field.datatype);
  if (!maybe_field_type_size) {
    return tl::make_unexpected(maybe_field_type_size.error());
  }

  const uint32_t field_type_size = *maybe_field_type_size;
  const uint64_t size = static_cast<uint64_t>(field_type_size) * field.count;

  if (size > std::numeric_limits<uint32_t>::max()) {
    return tl::make_unexpected("Field size exceeds maximum representable size.");
  }

  return static_cast<uint32_t>(size);
}

tl::expected<PointCloud2Layout, std::string>
validatePointCloud2Layout(
  const uint32_t width, const uint32_t height, const uint32_t point_step, const uint32_t row_step,
  const std::optional<uint64_t> & data_size)
{
  // Short-circuit for empty point clouds.
  if (width == 0u || height == 0u) {
    if (data_size.has_value() && *data_size != 0u) {
      return tl::make_unexpected("The data buffer of an empty point cloud must be empty.");
    }
    return PointCloud2Layout {
      .declared_points = 0u,
      .unpadded_row_step = 0u,
      .declared_bytes = 0u,
      .unpadded_bytes = 0u,
    };
  }

  if (point_step == 0) {
    return tl::make_unexpected("Point step of a non-empty point cloud cannot be zero.");
  }
  if (row_step == 0) {
    return tl::make_unexpected("Row step of a non-empty point cloud cannot be zero.");
  }

  if (point_step > row_step) {
    return tl::make_unexpected("Point step cannot be larger than row step");
  }

  const uint64_t row_step_no_padding = static_cast<uint64_t>(width) * point_step;

  // The points of a single row must not take up more than a 32-bit array can take.
  if (row_step_no_padding > kDefaultMaxPointCloud2DataSize) {
    return tl::make_unexpected("The points of a row are too large");
  }

  // The points of a single row must fit into the row.
  if (row_step_no_padding > row_step) {
    return tl::make_unexpected("The points of a row do not fit into the row step");
  }

  // Both products below are at most (2^32 - 1)^2 and therefore cannot overflow.
  const uint64_t declared_bytes = static_cast<uint64_t>(height) * row_step;

  if (declared_bytes > kDefaultMaxPointCloud2DataSize) {
    return tl::make_unexpected("The declared point cloud is too large");
  }

  if (data_size.has_value()) {
    if (*data_size > kDefaultMaxPointCloud2DataSize) {
      return tl::make_unexpected("The point cloud data buffer is too large");
    }

    if (*data_size < declared_bytes) {
      return tl::make_unexpected(
        "The point cloud data buffer is smaller than the layout it declares (" +
        std::to_string(*data_size) + " < " + std::to_string(declared_bytes) + " bytes).");
    }
  }

  return PointCloud2Layout {
    .declared_points = static_cast<uint64_t>(width) * height,
    .unpadded_row_step = row_step_no_padding,
    .declared_bytes = declared_bytes,
    .unpadded_bytes = static_cast<uint64_t>(height) * row_step_no_padding,
  };
}

tl::expected<FieldSpan, std::string>
fieldSpan(const sensor_msgs::msg::PointField & field, const uint32_t point_step)
{
  const auto maybe_element_size = sizeOfPointFieldType(field.datatype);
  if (!maybe_element_size) {
    return tl::make_unexpected(maybe_element_size.error());
  }

  const uint32_t element_size = *maybe_element_size;

  // The count is a uint32, so the product cannot overflow a uint64.
  const uint64_t size = static_cast<uint64_t>(element_size) * field.count;

  if (field.offset > point_step || size > point_step - field.offset) {
    return tl::make_unexpected("Field " + field.name + " does not fit into the point step.");
  }

  return FieldSpan {
    .offset = field.offset,
    .size = size
  };
}

tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(
  const uint32_t width, const uint32_t height, const uint32_t point_step, const uint32_t row_step,
  const std::vector<sensor_msgs::msg::PointField> & fields,
  const std::optional<uint64_t> & data_size)
{
  const auto layout = validatePointCloud2Layout(
    width, height, point_step, row_step, data_size);
  if (!layout) {
    return tl::make_unexpected(layout.error());
  }

  for (const auto & field : fields) {
    if (const auto span = fieldSpan(field, point_step); !span) {
      return tl::make_unexpected(span.error());
    }
  }

  return layout;
}

tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(const sensor_msgs::msg::PointCloud2 & cloud)
{
  return validatePointCloud2(
    cloud.width, cloud.height, cloud.point_step, cloud.row_step, cloud.fields, cloud.data.size());
}

tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(const point_cloud_interfaces::msg::CompressedPointCloud2 & cloud)
{
  const auto maybe_layout = validatePointCloud2(
    cloud.width, cloud.height, cloud.point_step, cloud.row_step, cloud.fields, std::nullopt);
  if (!maybe_layout) {
    return tl::make_unexpected(maybe_layout.error());
  }
  // Empty clouds are valid with both empty and non-empty data buffers.
  // Non-empty clouds must have a non-empty data buffer.
  if (maybe_layout->declared_points > 0 && cloud.compressed_data.empty()) {
    return tl::make_unexpected("Non-empty compressed point cloud cannot have empty data buffer.");
  }
  return maybe_layout;
}

}  // namespace point_cloud_interfaces

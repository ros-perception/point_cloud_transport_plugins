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

#pragma once

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

// The dependency on tl::expected is not exported to avoid introducing a dependency on rcpputils
// to all packages that only want the message definitions. However, all users who want to use
// this library must make a suitable tl::expected implementation available.
#if __has_include(<rcpputils/tl_expected/expected.hpp>)
#include <rcpputils/tl_expected/expected.hpp>
#elif __has_include(<tl/expected.hpp>)
#include <tl/expected.hpp>
#else
#error "Could not find a suitable expected implementation. " \
  "Make sure either rcpputils or libexpected-dev are in the include path."
#endif

#include <point_cloud_interfaces/visibility_control.h>
#include <point_cloud_interfaces/msg/compressed_point_cloud2.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace point_cloud_interfaces
{

//! The largest PointCloud2 data buffer accepted by default. CDR limits this size to 32 bits.
constexpr auto kDefaultMaxPointCloud2DataSize =
  static_cast<uint64_t>(std::numeric_limits<uint32_t>::max());

//! copies header, width, ... between clouds
template<typename PC1, typename PC2>
void copyCloudMetadata(PC1 & target, const PC2 & source)
{
  target.header = source.header;
  target.height = source.height;
  target.width = source.width;
  target.fields = source.fields;
  target.is_bigendian = source.is_bigendian;
  target.point_step = source.point_step;
  target.row_step = source.row_step;
  target.is_dense = source.is_dense;
  // Empty clouds have either zero height or zero width and row step.
  if (target.width == 0) {
    target.row_step = 0;
  }
}

/**
 * \brief Compute the size of a point cloud field type.
 * \param[in] field_type Type of a point cloud field.
 * \return The byte size of the field type [bytes] (not taking count into account).
 */
POINT_CLOUD_INTERFACES_PUBLIC
tl::expected<uint32_t, std::string> sizeOfPointFieldType(
  sensor_msgs::msg::PointField::_datatype_type field_type);

/**
 * \brief Compute the size of a point cloud field.
 * \param[in] field The point cloud field.
 * \return The byte size of the field [bytes] (taking count into account).
 */
POINT_CLOUD_INTERFACES_PUBLIC
tl::expected<uint32_t, std::string> sizeOfPointField(const sensor_msgs::msg::PointField & field);

//! The layout described by a PointCloud2 metadata, in types wide enough that no
//! product of the 32 bit metadata fields can overflow.
struct PointCloud2Layout
{
  uint64_t declared_points;  //!< width * height
  uint64_t unpadded_row_step;  //!< width * point_step, minimum number of bytes a row occupies
  uint64_t declared_bytes;  //!< height * row_step, the bytes the layout occupies
  uint64_t unpadded_bytes;  //!< height * row_step_no_padding
};

/**
 * \brief Checks that width, height, point_step, row_step and data_size describe a consistent
 *        point layout.
 * \param[in] width Width of the point cloud [points].
 * \param[in] height Height of the point cloud [points].
 * \param[in] point_step Bytes per point [bytes].
 * \param[in] row_step Bytes per row [bytes].
 * \param[in] data_size Size of the data buffer [bytes] (if nullopt, do not check buffer size).
 *                      Empty point clouds require a zero-sized data buffer.
 * \return The detected layout or error message.
 */
POINT_CLOUD_INTERFACES_PUBLIC
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2Layout(
  uint32_t width, uint32_t height, uint32_t point_step, uint32_t row_step,
  const std::optional<uint64_t> & data_size);

//! The byte span a single field occupies inside one point.
struct FieldSpan
{
  uint32_t offset;   //!< offset of the field inside the point [bytes]
  uint64_t size;     //!< bytes the field occupies inside the point
};

/**
 * \brief Checks that a field of the given datatype and count fits into a single point at its
 *        offset.
 * \param[in] field The point cloud field to compute the span for.
 * \param[in] point_step The declared point_step of the layout.
 * \return The detected field span or error.
 */
POINT_CLOUD_INTERFACES_PUBLIC
tl::expected<FieldSpan, std::string>
fieldSpan(const sensor_msgs::msg::PointField & field, uint32_t point_step);

/**
 * \brief Checks that PointCloud2 metadata, its data buffer and all fields are consistent.
 * \param[in] width Width of the point cloud [points].
 * \param[in] height Height of the point cloud [points].
 * \param[in] point_step Bytes per point [bytes].
 * \param[in] row_step Bytes per row [bytes].
 * \param[in] fields Point fields to validate against point_step.
 * \param[in] data_size Size of the available or planned data buffer [bytes].
 *        Empty point clouds require a zero-sized data buffer.
 * \return The detected layout or error message.
 */
POINT_CLOUD_INTERFACES_PUBLIC
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(
  uint32_t width, uint32_t height, uint32_t point_step, uint32_t row_step,
  const std::vector<sensor_msgs::msg::PointField> & fields,
  const std::optional<uint64_t> & data_size);

/**
 * \brief Checks that a PointCloud2 message, its data buffer and all fields are consistent.
 * \param[in] cloud The point cloud to validate.
 * \return The detected layout or error message.
 */
POINT_CLOUD_INTERFACES_PUBLIC
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(const sensor_msgs::msg::PointCloud2 & cloud);

/**
 * \brief Checks that a CompressedPointCloud2 message and all fields are consistent.
 *        The compressed data buffer is only checked to be non-empty for non-empty point clouds;
 *        its size beyond being non-empty is not checked.
 * \param[in] cloud The compressed point cloud to validate.
 * \return The detected layout or error message.
 */
POINT_CLOUD_INTERFACES_PUBLIC
tl::expected<PointCloud2Layout, std::string>
validatePointCloud2(const point_cloud_interfaces::msg::CompressedPointCloud2 & cloud);

}  // namespace point_cloud_interfaces

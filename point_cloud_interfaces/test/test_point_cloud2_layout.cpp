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

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <point_cloud_interfaces/point_cloud2_layout.hpp>
#include <point_cloud_interfaces/msg/compressed_point_cloud2.hpp>

using point_cloud_interfaces::msg::CompressedPointCloud2;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

PointField makeField(
  const std::string & name, const uint32_t offset, const uint8_t datatype,
  const uint32_t count = 1)
{
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = count;
  return field;
}

PointCloud2 makeCloud()
{
  PointCloud2 cloud;
  cloud.width = 10;
  cloud.height = 2;
  cloud.point_step = 16;
  cloud.row_step = 160;
  cloud.data.resize(320);
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("intensity", 12, PointField::FLOAT32),
  };
  return cloud;
}

CompressedPointCloud2 makeCompressedCloud()
{
  CompressedPointCloud2 cloud;
  cloud.width = 10;
  cloud.height = 2;
  cloud.point_step = 16;
  cloud.row_step = 160;
  cloud.compressed_data.resize(320 / 4);
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("intensity", 12, PointField::FLOAT32),
  };
  return cloud;
}

}  // namespace

TEST(SizeOfPointFieldTest, TestSizes) {
  const std::pair<uint8_t, uint32_t> cases[] = {
    {PointField::BOOL, 1},
    {PointField::INT8, 1},
    {PointField::UINT8, 1},
    {PointField::INT16, 2},
    {PointField::UINT16, 2},
    {PointField::INT32, 4},
    {PointField::UINT32, 4},
    {PointField::FLOAT32, 4},
    {PointField::INT64, 8},
    {PointField::UINT64, 8},
    {PointField::FLOAT64, 8},
  };
  for (const auto & [datatype, expected] : cases) {
    const auto size = point_cloud_interfaces::sizeOfPointFieldType(datatype);
    ASSERT_TRUE(size.has_value()) << (size ? "" : size.error());
    EXPECT_EQ(*size, expected) << "Wrong size for datatype " << static_cast<int>(datatype);
  }
}

TEST(ValidatePointCloud2LayoutTest, AcceptsConsistentLayout) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(10, 2, 16, 160, 320);
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->declared_points, 20u);
  EXPECT_EQ(layout->unpadded_row_step, 160u);
  EXPECT_EQ(layout->declared_bytes, 320u);
  EXPECT_EQ(layout->unpadded_bytes, 320u);
}

// A row longer than the points it holds is legal padding, the data buffer only has to
// cover the whole layout.
TEST(ValidatePointCloud2LayoutTest, AcceptsPaddedRow) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(10, 2, 16, 200, 400);
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->unpadded_row_step, 160u);
  EXPECT_EQ(layout->declared_bytes, 400u);
  EXPECT_EQ(layout->unpadded_bytes, 320u);
}

TEST(ValidatePointCloud2LayoutTest, AcceptsEmptyCloud) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(0, 0, 0, 0, 0);
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->unpadded_row_step, 0u);
  EXPECT_EQ(layout->unpadded_bytes, 0u);
}

// An unordered cloud with a zero height declares an empty layout, even with a zero point step.
TEST(ValidatePointCloud2LayoutTest, AcceptsZeroHeightCloud) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(100, 0, 0, 0, 0);
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->unpadded_row_step, 0u);
  EXPECT_EQ(layout->unpadded_bytes, 0u);
}

TEST(ValidatePointCloud2LayoutTest, RejectsNonEmptyBufferForEmptyCloud) {
  EXPECT_FALSE(point_cloud_interfaces::validatePointCloud2Layout(0, 2, 16, 16, 1).has_value());
  EXPECT_FALSE(point_cloud_interfaces::validatePointCloud2Layout(100, 0, 0, 0, 1).has_value());
}

TEST(ValidatePointCloud2LayoutTest, RejectsZeroPointStepWithPoints) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(10, 1, 0, 1, 1);
  EXPECT_FALSE(layout.has_value());
}

// The points of a row have to fit into row step.
TEST(ValidatePointCloud2LayoutTest, RejectsRowSmallerThanItsPoints) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(10, 2, 16, 100, 200);
  EXPECT_FALSE(layout.has_value());
}

TEST(ValidatePointCloud2LayoutTest, RejectsBufferSmallerThanLayout) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(10, 2, 16, 160, 319);
  EXPECT_FALSE(layout.has_value());
}

// The metadata is consistent in 32 bit arithmetic - 1024 rows of 4 MiB truncate to zero -
// but the layout it declares is 4 GiB, which no message can carry.
TEST(ValidatePointCloud2LayoutTest, RejectsLayoutOverflowing32BitArithmetic) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(
    1, 1024, 4194304, 4194304, static_cast<uint64_t>(1024) * 4194304);
  ASSERT_FALSE(layout.has_value());
  EXPECT_EQ(layout.error(), "The declared point cloud is too large");
}

// Putting the points into the height instead of the width passes the width based checks
// but the total layout is still enormous.
TEST(ValidatePointCloud2LayoutTest, RejectsOversizedTotalLayout) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(
    1, 1000000, 4000000000u, 4000000000u,
    static_cast<uint64_t>(1000000) * 4000000000u);
  ASSERT_FALSE(layout.has_value());
  EXPECT_EQ(layout.error(), "The declared point cloud is too large");
}

TEST(ValidatePointCloud2LayoutTest, RejectsOversizedDataBuffer) {
  const uint64_t oversized = static_cast<uint64_t>(std::numeric_limits<uint32_t>::max()) + 1;
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(1, 1, 1, 1, oversized);
  ASSERT_FALSE(layout.has_value());
  EXPECT_EQ(layout.error(), "The point cloud data buffer is too large");
}

TEST(ValidatePointCloud2LayoutTest, AcceptsMaximumDataBuffer) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(
    1, 1, 1, 1, point_cloud_interfaces::kDefaultMaxPointCloud2DataSize);
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->unpadded_row_step, 1u);
  EXPECT_EQ(layout->declared_bytes, 1u);
  EXPECT_EQ(layout->unpadded_bytes, 1u);
}

TEST(ValidatePointCloud2LayoutTest, LargeCloud) {
  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(
    65535u, 65535u, 1u, 65535u, 65535u * 65535u);
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->declared_points, 4294836225u);
  EXPECT_EQ(layout->unpadded_row_step, 65535u);
  EXPECT_EQ(layout->declared_bytes, 4294836225u);
  EXPECT_EQ(layout->unpadded_bytes, 4294836225u);
}

TEST(FieldSpanTest, AcceptsFieldInsideOfPoint) {
  const auto span = point_cloud_interfaces::fieldSpan(
    makeField("xyz", 0, PointField::FLOAT32, 3), 12);
  ASSERT_TRUE(span.has_value()) << (span ? "" : span.error());
  EXPECT_EQ(span->offset, 0u);
  EXPECT_EQ(span->size, 12u);
}

TEST(FieldSpanTest, MapsDatatypesToSizes) {
  const std::pair<uint8_t, uint64_t> cases[] = {
    {PointField::BOOL, 1},
    {PointField::INT8, 1},
    {PointField::UINT8, 1},
    {PointField::INT16, 2},
    {PointField::UINT16, 2},
    {PointField::INT32, 4},
    {PointField::UINT32, 4},
    {PointField::FLOAT32, 4},
    {PointField::INT64, 8},
    {PointField::UINT64, 8},
    {PointField::FLOAT64, 8},
  };
  for (const auto & [datatype, expected] : cases) {
    const auto span = point_cloud_interfaces::fieldSpan(
      makeField("f", 0, datatype), 8);
    ASSERT_TRUE(span.has_value()) << (span ? "" : span.error());
    EXPECT_EQ(span->size, expected) << "Wrong size for datatype " << static_cast<int>(datatype);
  }
}

TEST(FieldSpanTest, RejectsOffsetOutsideOfPoint) {
  const auto span = point_cloud_interfaces::fieldSpan(
    makeField("x", 0x40000000u, PointField::FLOAT32), 12);
  EXPECT_FALSE(span.has_value());
}

TEST(FieldSpanTest, RejectsFieldNotFittingIntoPoint) {
  // 3 floats at offset 8 do not fit into a 16 byte point.
  const auto span = point_cloud_interfaces::fieldSpan(
    makeField("xyz", 8, PointField::FLOAT32, 3), 16);
  EXPECT_FALSE(span.has_value());
}

// The size is computed in 64 bit, so a huge count cannot wrap into a small value that
// would fit into the point step.
TEST(FieldSpanTest, RejectsHugeFieldCount) {
  const auto span = point_cloud_interfaces::fieldSpan(
    makeField("x", 0, PointField::FLOAT32, 0x40000000u), 16);
  EXPECT_FALSE(span.has_value());
}

TEST(FieldSpanTest, RejectsInvalidDatatype) {
  const auto span = point_cloud_interfaces::fieldSpan(makeField("x", 0, 255), 16);
  EXPECT_FALSE(span.has_value());
}

TEST(ValidatePointCloud2Test, AcceptsConsistentCloud) {
  const auto layout = point_cloud_interfaces::validatePointCloud2(makeCloud());
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->declared_points, 20u);
  EXPECT_EQ(layout->unpadded_row_step, 160u);
  EXPECT_EQ(layout->declared_bytes, 320u);
  EXPECT_EQ(layout->unpadded_bytes, 320u);
}

TEST(ValidatePointCloud2Test, AcceptsConsistentCompressedCloud) {
  const auto layout = point_cloud_interfaces::validatePointCloud2(makeCompressedCloud());
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->declared_points, 20u);
  EXPECT_EQ(layout->unpadded_row_step, 160u);
  EXPECT_EQ(layout->declared_bytes, 320u);
  EXPECT_EQ(layout->unpadded_bytes, 320u);
}

TEST(ValidatePointCloud2Test, RejectsNonEmptyDataForEmptyCloud) {
  auto cloud = makeCloud();
  cloud.width = 0;
  cloud.height = 2;
  cloud.row_step = 16;
  cloud.data.resize(1);
  EXPECT_FALSE(point_cloud_interfaces::validatePointCloud2(cloud).has_value());

  cloud = makeCloud();
  cloud.height = 0;
  cloud.data.resize(1);
  EXPECT_FALSE(point_cloud_interfaces::validatePointCloud2(cloud).has_value());
}

// The compressed buffer size is not validated, only its emptiness.
TEST(ValidatePointCloud2Test, AcceptsNonEmptyCompressedDataForEmptyCloud) {
  auto cloud = makeCompressedCloud();
  cloud.width = 0;
  cloud.height = 2;
  cloud.row_step = 16;
  EXPECT_TRUE(point_cloud_interfaces::validatePointCloud2(cloud).has_value());

  cloud = makeCompressedCloud();
  cloud.height = 0;
  EXPECT_TRUE(point_cloud_interfaces::validatePointCloud2(cloud).has_value());

  cloud.compressed_data.clear();
  EXPECT_TRUE(point_cloud_interfaces::validatePointCloud2(cloud).has_value());

  // non-empty cloud with empty data buffer is invalid
  cloud = makeCompressedCloud();
  cloud.compressed_data.clear();
  EXPECT_FALSE(point_cloud_interfaces::validatePointCloud2(cloud).has_value());
}

TEST(ValidatePointCloud2Test, RejectsInvalidLayout) {
  auto cloud = makeCloud();
  cloud.row_step = 100;
  const auto layout = point_cloud_interfaces::validatePointCloud2(cloud);
  EXPECT_FALSE(layout.has_value()) << (layout ? "" : layout.error());
}

TEST(ValidatePointCloud2Test, RejectsInvalidField) {
  auto cloud = makeCloud();
  cloud.fields.at(0).offset = 13;
  const auto layout = point_cloud_interfaces::validatePointCloud2(cloud);
  EXPECT_FALSE(layout.has_value()) << (layout ? "" : layout.error());
}

TEST(ValidatePointCloud2Test, ValidatesPlannedDataBuffer) {
  const auto cloud = makeCloud();
  const auto layout = point_cloud_interfaces::validatePointCloud2(
    cloud.width, cloud.height, cloud.point_step, cloud.row_step, cloud.fields, 320);
  ASSERT_TRUE(layout.has_value()) << (layout ? "" : layout.error());
  EXPECT_EQ(layout->unpadded_row_step, 160u);
  EXPECT_EQ(layout->declared_bytes, 320u);
  EXPECT_EQ(layout->unpadded_bytes, 320u);

  const auto short_layout = point_cloud_interfaces::validatePointCloud2(
    cloud.width, cloud.height, cloud.point_step, cloud.row_step, cloud.fields, 319);
  EXPECT_FALSE(short_layout.has_value()) << (short_layout ? "" : short_layout.error());

  const auto compressed_layout = point_cloud_interfaces::validatePointCloud2(
    cloud.width, cloud.height, cloud.point_step, cloud.row_step, cloud.fields, std::nullopt);
  ASSERT_TRUE(compressed_layout.has_value()) <<
    (compressed_layout ? "" : compressed_layout.error());
  EXPECT_EQ(compressed_layout->unpadded_row_step, 160u);
  EXPECT_EQ(compressed_layout->declared_bytes, 320u);
  EXPECT_EQ(compressed_layout->unpadded_bytes, 320u);
}

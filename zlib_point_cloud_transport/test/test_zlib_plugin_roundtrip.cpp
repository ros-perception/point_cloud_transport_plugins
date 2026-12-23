/*
 * Copyright (c) 2026, Open Source Robotics Foundation, Inc.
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
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <zlib_point_cloud_transport/zlib_publisher.hpp>
#include <zlib_point_cloud_transport/zlib_subscriber.hpp>

namespace
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

// Build a deterministic PointCloud2 with `width` points of 16 bytes each.
sensor_msgs::msg::PointCloud2 makeCloud(uint32_t width, uint8_t fill_pattern = 0)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.height = 1;
  cloud.width = width;
  cloud.point_step = 16;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.data.resize(static_cast<std::size_t>(cloud.row_step) * cloud.height);
  for (std::size_t i = 0; i < cloud.data.size(); ++i) {
    cloud.data[i] = fill_pattern ? fill_pattern : static_cast<uint8_t>((i * 31u + 7u) & 0xFFu);
  }
  return cloud;
}

PointField makeField(const std::string & name, const uint32_t offset, const uint8_t datatype)
{
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
  return field;
}

template<typename T>
void writeValue(PointCloud2 & cloud, const std::size_t offset, const T & value)
{
  std::memcpy(cloud.data.data() + offset, &value, sizeof(value));
}

PointCloud2 makeXyziCloud()
{
  PointCloud2 cloud;
  cloud.header.stamp.sec = 123;
  cloud.header.stamp.nanosec = 456;
  cloud.header.frame_id = "lidar";
  cloud.width = 4;
  cloud.height = 1;
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("y", 4, PointField::FLOAT32),
    makeField("z", 8, PointField::FLOAT32),
    makeField("intensity", 12, PointField::FLOAT32),
  };
  cloud.point_step = 16;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.data.resize(cloud.row_step);
  for (uint32_t i = 0; i < cloud.width; ++i) {
    const float point = static_cast<float>(i);
    const std::size_t offset = static_cast<std::size_t>(i) * cloud.point_step;
    writeValue(cloud, offset, point + 0.25f);
    writeValue(cloud, offset + 4, point * 2.0f - 1.0f);
    writeValue(cloud, offset + 8, point * -0.5f + 3.0f);
    writeValue(cloud, offset + 12, 100.0f + point);
  }
  return cloud;
}

PointCloud2 makeOrganizedRgbCloud()
{
  PointCloud2 cloud;
  cloud.header.stamp.sec = 234;
  cloud.header.stamp.nanosec = 567;
  cloud.header.frame_id = "camera";
  cloud.width = 3;
  cloud.height = 2;
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("y", 4, PointField::FLOAT32),
    makeField("z", 8, PointField::FLOAT32),
    makeField("rgb", 12, PointField::FLOAT32),
  };
  cloud.point_step = 16;
  cloud.row_step = cloud.width * cloud.point_step;
  cloud.is_bigendian = false;
  cloud.is_dense = false;
  cloud.data.resize(static_cast<std::size_t>(cloud.row_step) * cloud.height);
  for (uint32_t point = 0; point < cloud.width * cloud.height; ++point) {
    const std::size_t offset = static_cast<std::size_t>(point) * cloud.point_step;
    float z = static_cast<float>(point) * 0.75f;
    if (point == 1 || point == 4) {
      z = std::numeric_limits<float>::quiet_NaN();
    }
    const uint32_t rgb = 0xFF000000u | ((point * 0x00010203u) & 0x00FFFFFFu);
    writeValue(cloud, offset, static_cast<float>(point) * 0.5f - 1.0f);
    writeValue(cloud, offset + 4, static_cast<float>(point) * -0.25f + 2.0f);
    writeValue(cloud, offset + 8, z);
    writeValue(cloud, offset + 12, rgb);
  }
  return cloud;
}

PointCloud2 makeRowPaddedSensorCloud()
{
  PointCloud2 cloud;
  cloud.header.stamp.sec = 345;
  cloud.header.stamp.nanosec = 678;
  cloud.header.frame_id = "ouster";
  cloud.width = 2;
  cloud.height = 3;
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("y", 4, PointField::FLOAT32),
    makeField("z", 8, PointField::FLOAT32),
    makeField("intensity", 12, PointField::FLOAT32),
    makeField("t", 16, PointField::UINT32),
    makeField("reflectivity", 20, PointField::UINT16),
    makeField("ring", 22, PointField::UINT16),
  };
  cloud.point_step = 24;
  cloud.row_step = cloud.width * cloud.point_step + 8;
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.data.resize(static_cast<std::size_t>(cloud.row_step) * cloud.height);
  for (uint32_t row = 0; row < cloud.height; ++row) {
    const std::size_t row_offset = static_cast<std::size_t>(row) * cloud.row_step;
    for (uint32_t col = 0; col < cloud.width; ++col) {
      const uint32_t point = row * cloud.width + col;
      const std::size_t offset = row_offset + col * cloud.point_step;
      writeValue(cloud, offset, static_cast<float>(point) + 0.5f);
      writeValue(cloud, offset + 4, static_cast<float>(point) - 2.0f);
      writeValue(cloud, offset + 8, static_cast<float>(point) * 0.25f);
      writeValue(cloud, offset + 12, 50.0f + static_cast<float>(point));
      writeValue(cloud, offset + 16, static_cast<uint32_t>(1000u + point));
      writeValue(cloud, offset + 20, static_cast<uint16_t>(200u + point));
      writeValue(cloud, offset + 22, static_cast<uint16_t>(point + 1u));
    }
    for (uint32_t i = cloud.width * cloud.point_step; i < cloud.row_step; ++i) {
      const uint32_t padding = i - cloud.width * cloud.point_step;
      cloud.data[row_offset + i] = static_cast<uint8_t>(0xA0u + row * 8u + padding);
    }
  }
  return cloud;
}

void expectRoundTrip(const PointCloud2 & original)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  zlib_point_cloud_transport::ZlibSubscriber sub;

  const auto encoded = pub.encodeTyped(original);
  ASSERT_TRUE(encoded.has_value()) << (encoded ? "" : encoded.error());
  ASSERT_TRUE(encoded.value().has_value()) << "encoder returned no message";
  const auto & compressed = *encoded.value();
  EXPECT_EQ(compressed.format, pub.getTransportName());

  const auto decoded = sub.decodeTyped(compressed);
  ASSERT_TRUE(decoded.has_value()) << (decoded ? "" : decoded.error());
  ASSERT_TRUE(decoded.value().has_value()) << "decoder returned no message";
  const PointCloud2::ConstSharedPtr out = *decoded.value();

  EXPECT_EQ(out->header, original.header);
  EXPECT_EQ(out->fields, original.fields);
  EXPECT_EQ(out->data, original.data);
  EXPECT_EQ(out->width, original.width);
  EXPECT_EQ(out->height, original.height);
  EXPECT_EQ(out->point_step, original.point_step);
  EXPECT_EQ(out->row_step, original.row_step);
  EXPECT_EQ(out->is_bigendian, original.is_bigendian);
  EXPECT_EQ(out->is_dense, original.is_dense);
}

}  // namespace

// zlib is lossless: encode -> decode must reproduce the payload and the cloud
// layout metadata exactly, including the bounded subscriber decompression path.
TEST(ZlibPluginRoundTrip, PreservesCloud)
{
  expectRoundTrip(makeCloud(500));
}

TEST(ZlibPluginRoundTrip, PreservesEmptyCloud)
{
  expectRoundTrip(makeCloud(0));
}

TEST(ZlibPluginRoundTrip, NormalizesEmptyCloudMetadata)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  zlib_point_cloud_transport::ZlibSubscriber sub;

  auto zero_width = makeCloud(0);
  zero_width.height = 2;
  zero_width.row_step = 16;
  auto zero_height = makeCloud(1);
  zero_height.height = 0;
  zero_height.data.clear();

  for (const auto & original : {zero_width, zero_height}) {
    const auto encoded = pub.encodeTyped(original);
    ASSERT_TRUE(encoded.has_value()) << (encoded ? "" : encoded.error());
    ASSERT_TRUE(encoded.value().has_value()) << "encoder returned no message";
    const auto & compressed = *encoded.value();
    EXPECT_TRUE(
      (compressed.width == 0 && compressed.row_step == 0) || compressed.height == 0);
    EXPECT_EQ(compressed.width, original.width);
    EXPECT_EQ(compressed.height, original.height);
    EXPECT_FALSE(compressed.compressed_data.empty());

    auto decoder_input = compressed;
    decoder_input.row_step = original.row_step;
    const auto decoded = sub.decodeTyped(decoder_input);
    ASSERT_TRUE(decoded.has_value()) << (decoded ? "" : decoded.error());
    ASSERT_TRUE(decoded.value().has_value()) << "decoder returned no message";
    const auto & out = *decoded.value();
    ASSERT_NE(out, nullptr);
    EXPECT_TRUE((out->width == 0 && out->row_step == 0) || out->height == 0);
    EXPECT_EQ(out->width, original.width);
    EXPECT_EQ(out->height, original.height);
    EXPECT_TRUE(out->data.empty());
  }
}

// Zlib only compresses bytes and never interprets the fields, so clouds with fields the
// codec cannot make sense of (an unknown datatype, a field reaching past point_step) must
// still round-trip unchanged, like they did before field validation was introduced.
TEST(ZlibPluginRoundTrip, RoundTripsCloudsWithFieldsTheCodecDoesNotInterpret)
{
  auto unknown_datatype = makeCloud(4);
  unknown_datatype.fields = {makeField("custom", 0, 99)};

  auto past_point_step = makeCloud(4);
  past_point_step.fields = {
    makeField("x", 0, PointField::FLOAT32),
    // a FLOAT64 field near the end of the point that reaches past point_step
    makeField("wide", 12, PointField::FLOAT64),
  };

  expectRoundTrip(unknown_datatype);
  expectRoundTrip(past_point_step);
}

// The encoder rejects an empty cloud with a non-empty buffer, but the decoder tolerates
// garbage in the buffer (which might be e.g. created by older implementations).
TEST(ZlibPluginRoundTrip, ToleratesGarbagePayloadForEmptyCloud)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  zlib_point_cloud_transport::ZlibSubscriber sub;

  auto zero_width = makeCloud(0);
  zero_width.height = 2;
  zero_width.row_step = 16;
  zero_width.data.push_back(0);
  auto zero_height = makeCloud(1);
  zero_height.height = 0;

  for (const auto & original : {zero_width, zero_height}) {
    EXPECT_TRUE(pub.encodeTyped(original).has_value());
  }

  const auto encoded = pub.encodeTyped(makeCloud(0));
  ASSERT_TRUE(encoded.has_value()) << (encoded ? "" : encoded.error());
  ASSERT_TRUE(encoded.value().has_value()) << "encoder returned no message";
  auto compressed = *encoded.value();
  compressed.compressed_data.push_back(0);
  const auto decoded = sub.decodeTyped(compressed);
  ASSERT_TRUE(decoded.has_value()) << (decoded ? "" : decoded.error());
  ASSERT_TRUE(decoded.value().has_value()) << "decoder returned no message";
  EXPECT_TRUE((*decoded.value())->data.empty());

  compressed = *encoded.value();
  compressed.width = 1;
  compressed.height = 0;
  compressed.row_step = 16;
  compressed.compressed_data.push_back(0);
  const auto zero_height_decoded = sub.decodeTyped(compressed);
  ASSERT_TRUE(zero_height_decoded.has_value()) << (zero_height_decoded ? "" :
  zero_height_decoded.error());
  ASSERT_TRUE(zero_height_decoded.value().has_value()) << "decoder returned no message";
  EXPECT_TRUE((*zero_height_decoded.value())->data.empty());

  compressed = *encoded.value();
  compressed.width = 1;
  compressed.height = 1;
  compressed.row_step = 16;
  compressed.compressed_data.clear();
  const auto nonempty_decoded = sub.decodeTyped(compressed);
  EXPECT_FALSE(nonempty_decoded.has_value()) <<
    "decoder accepted non-empty message with empty buffer";
}

TEST(ZlibPluginRoundTrip, PreservesXyziCloud)
{
  expectRoundTrip(makeXyziCloud());
}

TEST(ZlibPluginRoundTrip, PreservesOrganizedRgbCloud)
{
  expectRoundTrip(makeOrganizedRgbCloud());
}

TEST(ZlibPluginRoundTrip, PreservesRowPaddedSensorCloud)
{
  expectRoundTrip(makeRowPaddedSensorCloud());
}

// Compression must actually run: a highly repetitive cloud must shrink.
TEST(ZlibPluginRoundTrip, ShrinksCompressibleData)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  const auto original = makeCloud(4096, 0xAB);

  const auto encoded = pub.encodeTyped(original);
  ASSERT_TRUE(encoded.has_value()) << (encoded ? "" : encoded.error());
  ASSERT_TRUE(encoded.value().has_value());
  EXPECT_LT(encoded.value()->compressed_data.size(), original.data.size());
}

// Layout metadata is checked, but fields are opaque to the codec.
TEST(ZlibPluginRoundTrip, ValidatesLayoutButNotFields)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  zlib_point_cloud_transport::ZlibSubscriber sub;

  const auto compressed = *pub.encodeTyped(makeCloud(10)).value();

  // The declared grid is consistent in 32-bit arithmetic - 1024 rows of 4 MiB truncate
  // to zero - but no message can carry such a grid.
  auto bad = compressed;
  bad.row_step = 4194304;
  bad.height = 1024;
  EXPECT_FALSE(sub.decodeTyped(bad).has_value());

  // The points of a row do not fit into the row step.
  bad = compressed;
  bad.row_step = 10;
  EXPECT_FALSE(sub.decodeTyped(bad).has_value());

  // Valid metadata can declare 32 bytes while the payload contains only 16.
  bad = *pub.encodeTyped(makeCloud(1)).value();
  bad.height = 2;
  EXPECT_FALSE(sub.decodeTyped(bad).has_value());

  // Even a field that does not fit into a single point is not interpreted by the codec.
  bad = compressed;
  sensor_msgs::msg::PointField field;
  field.name = "x";
  field.offset = 0x40000000u;
  field.datatype = sensor_msgs::msg::PointField::FLOAT32;
  field.count = 1;
  bad.fields.push_back(field);
  EXPECT_TRUE(sub.decodeTyped(bad).has_value());

  // The control: the untampered message still decodes.
  EXPECT_TRUE(sub.decodeTyped(compressed).has_value());
}

TEST(ZlibPluginRoundTrip, RejectsPayloadLargerThanLayout)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  zlib_point_cloud_transport::ZlibSubscriber sub;

  auto compressed = *pub.encodeTyped(makeCloud(2)).value();
  compressed.width = 1;
  compressed.row_step = compressed.point_step;
  EXPECT_FALSE(sub.decodeTyped(compressed).has_value());
}

TEST(ZlibPluginRoundTrip, RejectsExcessiveExpansionRatio)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  zlib_point_cloud_transport::ZlibSubscriber sub;

  auto compressed = *pub.encodeTyped(makeCloud(1)).value();
  compressed.height = 1000000;
  const auto decoded = sub.decodeTyped(compressed);
  ASSERT_FALSE(decoded.has_value());
  EXPECT_NE(decoded.error().find("expansion ratio"), std::string::npos);
}

TEST(ZlibPluginRoundTrip, RejectsMalformedCompressedData)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  zlib_point_cloud_transport::ZlibSubscriber sub;
  auto compressed = *pub.encodeTyped(makeCloud(10)).value();
  compressed.compressed_data.pop_back();
  EXPECT_FALSE(sub.decodeTyped(compressed).has_value());
}

// Bytes beyond the end of the zlib stream - garbage or a second stream - must be
// accepted.
TEST(ZlibPluginRoundTrip, AllowsTrailingDataAfterStream)
{
  zlib_point_cloud_transport::ZlibPublisher pub;
  zlib_point_cloud_transport::ZlibSubscriber sub;
  auto compressed = *pub.encodeTyped(makeCloud(10)).value();

  auto trailing = compressed;
  trailing.compressed_data.push_back(0);
  EXPECT_TRUE(sub.decodeTyped(trailing).has_value());

  auto second_stream = compressed;
  second_stream.compressed_data.insert(
    second_stream.compressed_data.end(), compressed.compressed_data.begin(),
    compressed.compressed_data.end());
  EXPECT_TRUE(sub.decodeTyped(second_stream).has_value());

  // Check the untouched message still decodes.
  EXPECT_TRUE(sub.decodeTyped(compressed).has_value());
}

/*
 * Copyright (c) 2026, Open Robotics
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

// SPDX-License-Identifier: BSD-3-Clause
// SPDX-FileCopyrightText: Open Robotics

// The codec takes the point layout (point step, field offsets, field counts and the
// declared number of points) from a message that arrives over the network, while the
// data it copies have a size that is given by the Draco stream. These tests check that
// the two are always reconciled before any byte is copied, so that a hostile or just
// broken sender cannot make the codec read or write outside of its buffers.

#include <gtest/gtest.h>

#include <draco/attributes/point_attribute.h>
#include <draco/compression/encode.h>
#include <draco/point_cloud/point_cloud.h>
#include <draco/point_cloud/point_cloud_builder.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <point_cloud_interfaces/msg/compressed_point_cloud2.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <draco_point_cloud_transport/draco_publisher.hpp>
#include <draco_point_cloud_transport/draco_subscriber.hpp>

namespace
{

using draco_point_cloud_transport::DracoPublisher;
using draco_point_cloud_transport::DracoSubscriber;
using point_cloud_interfaces::msg::CompressedPointCloud2;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

constexpr uint32_t kNumPoints = 10;

PointField makeField(
  const std::string & name, uint32_t offset, uint32_t datatype, uint32_t count = 1)
{
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = static_cast<uint8_t>(datatype);
  field.count = count;
  return field;
}

std::vector<uint8_t> encodeFloatStream(uint32_t num_points, uint32_t components)
{
  draco::PointCloudBuilder builder;
  builder.Start(num_points);
  const int attribute_id = builder.AddAttribute(draco::GeometryAttribute::POSITION, components,
    draco::DT_FLOAT32);
  std::vector<float> value(components);
  for (uint32_t point = 0; point < num_points; ++point) {
    for (uint32_t component = 0; component < components; ++component) {
      value[component] = static_cast<float>(point * components + component);
    }
    builder.SetAttributeValueForPoint(attribute_id, draco::PointIndex(point), value.data());
  }
  std::unique_ptr<draco::PointCloud> pc = builder.Finalize(false);
  if (!pc) {
    ADD_FAILURE() << "Failed to build the test point cloud.";
    return {};
  }

  draco::Encoder encoder;
  encoder.SetSpeedOptions(10, 10);
  draco::EncoderBuffer buffer;
  const draco::Status status = encoder.EncodePointCloudToBuffer(*pc, &buffer);
  if (!status.ok()) {
    ADD_FAILURE() << "Failed to encode the test stream: " << status.error_msg();
    return {};
  }

  return std::vector<uint8_t>(buffer.data(), buffer.data() + buffer.size());
}

//! A valid compressed message with one multi-component float field named x.
CompressedPointCloud2 makeStreamMessage(
  uint32_t num_points = kNumPoints, uint32_t components = 3)
{
  CompressedPointCloud2 message;
  message.compressed_data = encodeFloatStream(num_points, components);
  message.header.frame_id = "base_link";
  message.width = num_points;
  message.height = 1;
  message.point_step = 4 * components;
  message.row_step = num_points * 4 * components;
  message.is_dense = true;
  message.format = "draco";
  message.fields = {makeField("x", 0, PointField::FLOAT32, components)};
  return message;
}

struct Decoded
{
  bool accepted{false};
  std::string error;
  PointCloud2::ConstSharedPtr cloud;
};

Decoded decodeCloud(const CompressedPointCloud2 & message)
{
  const DracoSubscriber subscriber;
  const auto result = subscriber.decodeTyped(message);
  if (!result.has_value()) {
    return {false, result.error(), nullptr};
  }
  return {true, "", result.value().value_or(PointCloud2::ConstSharedPtr())};
}

//! A dense cloud with x, y, z floats and an rgb float, the intensity field is not there.
PointCloud2 makeRawCloud(uint32_t num_points = kNumPoints)
{
  PointCloud2 cloud;
  cloud.header.frame_id = "base_link";
  cloud.width = num_points;
  cloud.height = 1;
  cloud.point_step = 16;
  cloud.row_step = num_points * 16;
  cloud.is_dense = true;
  cloud.data.resize(static_cast<size_t>(num_points) * 16);
  for (uint32_t point = 0; point < num_points; ++point) {
    const float value[4] = {static_cast<float>(point), static_cast<float>(2 * point),
      static_cast<float>(3 * point), 0.5f};
    memcpy(cloud.data.data() + point * 16, value, 16);
  }
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("y", 4, PointField::FLOAT32),
    makeField("z", 8, PointField::FLOAT32),
    makeField("rgb", 12, PointField::FLOAT32),
  };
  return cloud;
}

//! A dense cloud with x, y, z doubles and an rgb float, the intensity field is not there.
PointCloud2 makeRawCloud64(uint32_t num_points = kNumPoints)
{
  PointCloud2 cloud;
  cloud.header.frame_id = "base_link";
  cloud.width = num_points;
  cloud.height = 1;
  cloud.point_step = 28;
  cloud.row_step = num_points * 28;
  cloud.is_dense = true;
  cloud.data.resize(static_cast<size_t>(num_points) * 28);
  for (uint32_t point = 0; point < num_points; ++point) {
    const double value[3] = {static_cast<double>(point), static_cast<double>(2 * point),
      static_cast<double>(3 * point)};
    memcpy(cloud.data.data() + point * 28, value, 24);
    const float rgb_value[1] = {0.5};
    memcpy(cloud.data.data() + point * 28 + 24, rgb_value, 4);
  }
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT64),
    makeField("y", 8, PointField::FLOAT64),
    makeField("z", 16, PointField::FLOAT64),
    makeField("rgb", 24, PointField::FLOAT32),
  };
  return cloud;
}

//! A cloud in the layout the sensor drivers use, with a packed 0xAARRGGBB color written
//! into the rgb float of every point, varying with the point index.
PointCloud2 makePackedColorCloud(const uint8_t alpha, const uint32_t num_points = kNumPoints)
{
  PointCloud2 cloud = makeRawCloud(num_points);
  for (uint32_t point = 0; point < num_points; ++point) {
    const uint32_t packed = (static_cast<uint32_t>(alpha) << 24) |
      ((point % 256) << 16) | (((2 * point) % 256) << 8) | ((3 * point) % 256);
    float value;
    memcpy(&value, &packed, sizeof(value));
    memcpy(cloud.data.data() + static_cast<size_t>(point) * 16 + 12, &value, sizeof(value));
  }
  return cloud;
}

//! The packed color of one point, as the uint32 stored in the rgb float field.
uint32_t packedColorOf(const uint32_t point)
{
  return (point % 256 << 16) | ((2 * point) % 256 << 8) | ((3 * point) % 256);
}

struct Encoded
{
  bool accepted{false};
  std::string error;
  std::optional<CompressedPointCloud2> message;
};

Encoded encodeCloud(const PointCloud2 & cloud)
{
  const DracoPublisher publisher;
  const auto result = publisher.encodeTyped(cloud);
  if (!result.has_value()) {
    return {false, result.error(), std::nullopt};
  }
  return {true, "", result.value()};
}

float readFloat(const PointCloud2 & cloud, const uint32_t point, const uint32_t offset)
{
  float value = 0.0f;
  memcpy(&value, cloud.data.data() + static_cast<size_t>(point) * cloud.point_step + offset,
    sizeof(value));
  return value;
}

//! The packed color stored in the float field of one point, as a uint32.
uint32_t readPackedColor(const PointCloud2 & cloud, const uint32_t point, const uint32_t offset)
{
  uint32_t value = 0;
  memcpy(&value, cloud.data.data() + static_cast<size_t>(point) * cloud.point_step + offset,
    sizeof(value));
  return value;
}

//! Draco quantizes the float attributes, so the values are only compared loosely.
void expectNear(
  const std::vector<float> & expected, const PointCloud2 & cloud,
  uint32_t components)
{
  ASSERT_EQ(cloud.data.size(), static_cast<size_t>(expected.size()) / components * cloud.point_step)
    << "The decoded buffer has an unexpected size.";
  for (size_t point = 0; point * components < expected.size(); ++point) {
    for (uint32_t component = 0; component < components; ++component) {
      EXPECT_NEAR(expected[point * components + component],
        readFloat(cloud, point, 4 * component), 1e-2 * (1.0 + point * components))
        << "Value of point " << point << ", component " << component << " differs.";
    }
  }
}

}  // namespace

TEST(TestDracoDecode, AcceptsConsistentMessage) {
  const auto decoded = decodeCloud(makeStreamMessage());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_EQ(decoded.cloud->width, kNumPoints);
  EXPECT_EQ(decoded.cloud->height, 1u);
  EXPECT_EQ(decoded.cloud->point_step, 12u);
  EXPECT_EQ(decoded.cloud->row_step, 12u * kNumPoints);
  EXPECT_EQ(decoded.cloud->data.size(), 12u * kNumPoints);
  EXPECT_EQ(decoded.cloud->header.frame_id, "base_link");

  std::vector<float> expected;
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    for (uint32_t component = 0; component < 3; ++component) {
      expected.push_back(static_cast<float>(point * 3 + component));
    }
  }
  expectNear(expected, *decoded.cloud, 3);
}

TEST(TestDracoDecode, RejectsAttributeWiderThanPointStep) {
  auto message = makeStreamMessage();
  message.point_step = 4;
  message.row_step = 4 * kNumPoints;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsAttributeSlightlyWiderThanPointStep) {
  auto message = makeStreamMessage();
  message.point_step = 11;
  message.row_step = 11 * kNumPoints;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsFieldOffsetOutsideOfPointStep) {
  auto message = makeStreamMessage();
  message.fields.at(0).offset = 0x40000000u;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsFieldOffsetSlightlyOutsideOfPointStep) {
  auto message = makeStreamMessage();
  message.fields.at(0).offset = 13;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsFieldNotFittingIntoPointStep) {
  auto message = makeStreamMessage();
  message.fields.at(0).offset = 4;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsFieldSlightlyNotFittingIntoPointStep) {
  auto message = makeStreamMessage();
  message.fields.at(0).offset = 1;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

// The attribute index is used to index the fields vector, so there must be one field each.
TEST(TestDracoDecode, RejectsMissingFields) {
  auto message = makeStreamMessage();
  message.fields.clear();
  EXPECT_FALSE(decodeCloud(message).accepted);
}

// The codec copies all the fields to the resulting message, so a field that does not fit
// into the point would let the consumers of the result read outside of its data.
TEST(TestDracoDecode, RejectsUnknownFieldOutsideOfPoint) {
  auto message = makeStreamMessage();
  message.fields.push_back(makeField("intensity", 4096, PointField::FLOAT32));
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsAttributeWiderThanField) {
  auto message = makeStreamMessage();
  message.fields.at(0).count = 1;   // the attribute carries 3 floats
  EXPECT_FALSE(decodeCloud(message).accepted);
}

// A field wider than its attribute is not a memory safety issue - the remaining bytes of
// every point are simply left zero. Rejecting such a cloud would break legitimate streams,
// e.g. an RGB attribute that Draco stores on 3 bytes while the field is a single float.
TEST(TestDracoDecode, AcceptsNarrowerAttributeAndZeroPadsThePoint) {
  auto message = makeStreamMessage(kNumPoints, 2);
  message.fields.at(0).count = 3;   // the stream carries only 2 floats per point
  message.point_step = 12;
  message.row_step = 12 * kNumPoints;
  const auto decoded = decodeCloud(message);
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  ASSERT_EQ(decoded.cloud->data.size(), 12u * kNumPoints);
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    EXPECT_NEAR(static_cast<float>(2 * point), readFloat(*decoded.cloud, point, 0), 1e-2);
    EXPECT_NEAR(static_cast<float>(2 * point + 1), readFloat(*decoded.cloud, point, 4), 1e-2);
    EXPECT_FLOAT_EQ(0.0f, readFloat(*decoded.cloud, point, 8));
  }
}

TEST(TestDracoDecode, RejectsInvalidFieldDatatype) {
  auto message = makeStreamMessage();
  message.fields.at(0).datatype = 42;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsZeroPointStep) {
  auto message = makeStreamMessage();
  message.point_step = 0;
  message.row_step = 0;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsNumberOfPointsMismatch) {
  auto message = makeStreamMessage();
  message.width = kNumPoints + 1;
  message.row_step = message.width * message.point_step;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

// width * height truncated to 32 bits is 1024, which is the number of points of the
// stream. The codec must not describe the resulting small buffer as a 4 million point
// point cloud, its consumers would read the whole buffer plus gigabytes around it.
TEST(TestDracoDecode, RejectsOverflowingNumberOfDeclaredPoints) {
  auto message = makeStreamMessage(1024);
  message.width = 1u << 22;
  message.height = 1025;
  message.row_step = message.width * message.point_step;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

// 1024 points and a 4 MiB point step ask for a 4 GiB buffer, which cannot be described by
// a point cloud message (its row step would overflow).
TEST(TestDracoDecode, RejectsBufferLargerThanMessageCanDescribe) {
  auto message = makeStreamMessage(1024);
  message.point_step = 4194304;
  message.row_step = 0;
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsEmptyCompressedData) {
  auto message = makeStreamMessage();
  message.compressed_data.clear();
  EXPECT_FALSE(decodeCloud(message).accepted);
}

TEST(TestDracoDecode, RejectsGarbageCompressedData) {
  auto message = makeStreamMessage();
  message.compressed_data = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
    0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f};
  EXPECT_FALSE(decodeCloud(message).accepted);
}

// Truncated streams must be either decoded or rejected, but never crash the node.
TEST(TestDracoDecode, SurvivesTruncatedStream) {
  const auto intact = makeStreamMessage();
  ASSERT_FALSE(intact.compressed_data.empty());
  for (size_t length = 1; length < intact.compressed_data.size(); length += 7) {
    auto message = intact;
    message.compressed_data.resize(length);
    const auto decoded = decodeCloud(message);
    EXPECT_TRUE(decoded.accepted || !decoded.error.empty()) << "Length " << length;
  }
}

// Corrupted streams must be either decoded or rejected, but never crash the node.
TEST(TestDracoDecode, SurvivesCorruptedStream) {
  const auto intact = makeStreamMessage();
  ASSERT_FALSE(intact.compressed_data.empty());
  size_t index = 0;
  for (uint8_t mask = 0x01; mask != 0; mask <<= 1) {
    for (size_t repeat = 0; repeat < 4; ++repeat) {
      auto message = intact;
      message.compressed_data.at(index % message.compressed_data.size()) ^= mask;
      const auto decoded = decodeCloud(message);
      EXPECT_TRUE(decoded.accepted || !decoded.error.empty());
      index += 3;
    }
  }
}

// The decoder has to reject too "tall" point clouds that would not fit into a message
TEST(TestDracoDecode, RejectsOversizedTotalBuffer) {
  auto message = makeStreamMessage();
  message.width = 1;
  message.height = 1000000u;
  message.point_step = 4000000000u;   // still fits into a uint32, but one row is ~4 GB
  EXPECT_FALSE(decodeCloud(message).accepted);

  // the same with a matching point count, so only the total size can reject the message
  auto matching = makeStreamMessage(10);
  matching.width = 1;
  matching.height = 10;
  matching.point_step = 4000000000u;
  EXPECT_FALSE(decodeCloud(matching).accepted);
}

// The resulting message must be self-describing, no matter what the input declared.
TEST(TestDracoDecode, ReturnsSelfDescribingMessage) {
  auto message = makeStreamMessage();
  message.row_step = 999;   // neither width * point_step nor the data size
  const auto decoded = decodeCloud(message);
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  EXPECT_EQ(decoded.cloud->row_step, decoded.cloud->width * decoded.cloud->point_step);
  EXPECT_EQ(decoded.cloud->data.size(),
    static_cast<size_t>(decoded.cloud->row_step) * decoded.cloud->height);
}

TEST(TestDracoDecode, NormalizesEmptyCloudMetadata) {
  CompressedPointCloud2 message;
  message.point_step = 16;
  message.width = 0;
  message.height = 2;
  message.row_step = 16;

  auto decoded = decodeCloud(message);
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_TRUE((decoded.cloud->width == 0 && decoded.cloud->row_step == 0) ||
    decoded.cloud->height == 0);
  EXPECT_EQ(decoded.cloud->width, message.width);
  EXPECT_EQ(decoded.cloud->height, message.height);
  EXPECT_TRUE(decoded.cloud->data.empty());

  message.width = 1;
  message.height = 0;
  decoded = decodeCloud(message);
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_TRUE((decoded.cloud->width == 0 && decoded.cloud->row_step == 0) ||
    decoded.cloud->height == 0);
  EXPECT_EQ(decoded.cloud->width, message.width);
  EXPECT_EQ(decoded.cloud->height, message.height);
  EXPECT_TRUE(decoded.cloud->data.empty());
}

// The encoder rejects an empty cloud with a non-empty buffer, but the decoder tolerates
// garbage in the buffer (which might be e.g. created by older implementations).
TEST(TestDracoDecode, ToleratesGarbagePayloadForEmptyCloud) {
  CompressedPointCloud2 message;
  message.point_step = 16;
  message.width = 0;
  message.height = 2;
  message.row_step = 16;
  message.compressed_data = {0};
  auto decoded = decodeCloud(message);
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_TRUE(decoded.cloud->data.empty());

  message.width = 1;
  message.height = 0;
  decoded = decodeCloud(message);
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_TRUE(decoded.cloud->data.empty());

  message.width = 1;
  message.height = 1;
  message.compressed_data.clear();
  decoded = decodeCloud(message);
  EXPECT_FALSE(decoded.accepted) << "decoder accepted non-empty cloud with empty buffer";
}

TEST(TestDracoDecode, Accepts64BitFields) {
  draco::PointCloudBuilder builder;
  builder.Start(kNumPoints);
  const int x_attribute_id = builder.AddAttribute(
    draco::GeometryAttribute::POSITION, 1, draco::DT_FLOAT32);
  const int y_attribute_id = builder.AddAttribute(
    draco::GeometryAttribute::POSITION, 1, draco::DT_FLOAT32);
  const int z_attribute_id = builder.AddAttribute(
    draco::GeometryAttribute::POSITION, 1, draco::DT_FLOAT32);
  const int intensity_attribute_id = builder.AddAttribute(
    draco::GeometryAttribute::GENERIC, 1, draco::DT_UINT32);
  const int timestamp_attribute_id = builder.AddAttribute(
    draco::GeometryAttribute::GENERIC, 1, draco::DT_UINT64);
  std::vector<float> x(1);
  std::vector<float> y(1);
  std::vector<float> z(1);
  std::vector<uint32_t> intensity(1);
  std::vector<uint64_t> timestamp(1);
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    x[0] = static_cast<float>(point);
    y[0] = static_cast<float>(point * 2);
    z[0] = static_cast<float>(point * 3);
    intensity[0] = point * 4;
    timestamp[0] = point * 5;
    builder.SetAttributeValueForPoint(x_attribute_id, draco::PointIndex(point), x.data());
    builder.SetAttributeValueForPoint(y_attribute_id, draco::PointIndex(point), y.data());
    builder.SetAttributeValueForPoint(z_attribute_id, draco::PointIndex(point), z.data());
    builder.SetAttributeValueForPoint(
      intensity_attribute_id, draco::PointIndex(point), intensity.data());
    builder.SetAttributeValueForPoint(
      timestamp_attribute_id, draco::PointIndex(point), timestamp.data());
  }
  std::unique_ptr<draco::PointCloud> pc = builder.Finalize(false);
  ASSERT_TRUE(pc) << "Failed to build the test point cloud.";

  draco::Encoder encoder;
  encoder.SetSpeedOptions(10, 10);
  draco::EncoderBuffer buffer;
  const draco::Status status = encoder.EncodePointCloudToBuffer(*pc, &buffer);
  ASSERT_TRUE(status.ok()) << "Failed to encode the test stream: " << status.error_msg();

  CompressedPointCloud2 message;
  message.compressed_data = std::vector<uint8_t>(buffer.data(), buffer.data() + buffer.size());
  message.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("y", 4, PointField::FLOAT32),
    makeField("z", 8, PointField::FLOAT32),
    makeField("intensity", 12, PointField::UINT32),
    makeField("timestamp", 16, PointField::UINT64),
  };
  message.point_step = 24;
  message.width = kNumPoints;
  message.height = 1;
  message.row_step = 24 * kNumPoints;
  message.is_bigendian = false;
  message.is_dense = true;

  const auto decoded = decodeCloud(message);
  ASSERT_TRUE(decoded.accepted);
  EXPECT_EQ(decoded.cloud->row_step, 240);
  EXPECT_EQ(decoded.cloud->data.size(), 240);

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*decoded.cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*decoded.cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*decoded.cloud, "z");
  sensor_msgs::PointCloud2ConstIterator<uint32_t> iter_intensity(*decoded.cloud, "intensity");
  sensor_msgs::PointCloud2ConstIterator<uint64_t> iter_timestamp(*decoded.cloud, "timestamp");

  for (uint32_t point = 0; point < kNumPoints; ++point) {
    ASSERT_NE(iter_x, iter_x.end());
    ASSERT_NE(iter_y, iter_y.end());
    ASSERT_NE(iter_z, iter_z.end());
    ASSERT_NE(iter_intensity, iter_intensity.end());
    ASSERT_NE(iter_timestamp, iter_timestamp.end());
    EXPECT_NEAR(*iter_x, static_cast<float>(point), 0.0001);
    EXPECT_NEAR(*iter_y, static_cast<float>(point * 2), 0.0001);
    EXPECT_NEAR(*iter_z, static_cast<float>(point * 3), 0.0001);
    EXPECT_EQ(*iter_intensity, point * 4);
    EXPECT_EQ(*iter_timestamp, point * 5);
    ++iter_x;
    ++iter_y;
    ++iter_z;
    ++iter_intensity;
    ++iter_timestamp;
  }
}

class TestDracoEncode : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

TEST_F(TestDracoEncode, AcceptsWellFormedCloud) {
  const auto encoded = encodeCloud(makeRawCloud());
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  ASSERT_TRUE(encoded.message.has_value());
  EXPECT_EQ(encoded.message->width, kNumPoints);
  EXPECT_EQ(encoded.message->height, 1u);
  EXPECT_FALSE(encoded.message->compressed_data.empty());
}

TEST_F(TestDracoEncode, EmptyCloudHasTransportFormat) {
  const auto encoded = encodeCloud(makeRawCloud(0));
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  ASSERT_TRUE(encoded.message.has_value());
  EXPECT_EQ(encoded.message->format, "draco");

  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_TRUE(decoded.cloud->data.empty());
}

TEST_F(TestDracoEncode, NormalizesEmptyCloudMetadata) {
  auto zero_width = makeRawCloud(0);
  zero_width.height = 2;
  zero_width.row_step = 16;
  auto zero_height = makeRawCloud(1);
  zero_height.height = 0;
  zero_height.data.clear();

  for (const auto & original : {zero_width, zero_height}) {
    const auto encoded = encodeCloud(original);
    ASSERT_TRUE(encoded.accepted) << encoded.error;
    ASSERT_TRUE(encoded.message.has_value());
    const auto & compressed = *encoded.message;
    EXPECT_TRUE((compressed.width == 0 && compressed.row_step == 0) || compressed.height == 0);
    EXPECT_EQ(compressed.point_step, original.point_step);
    EXPECT_FALSE(compressed.compressed_data.empty());
    const auto decoded = decodeCloud(compressed);
    ASSERT_TRUE(decoded.accepted) << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);
    EXPECT_TRUE(decoded.cloud->data.empty());
  }
}

TEST_F(TestDracoEncode, RejectsNonEmptyPayloadForEmptyCloud) {
  auto zero_width = makeRawCloud(0);
  zero_width.height = 2;
  zero_width.row_step = 16;
  zero_width.data.push_back(0);
  auto zero_height = makeRawCloud(1);
  zero_height.height = 0;

  for (const auto & original : {zero_width, zero_height}) {
    EXPECT_FALSE(encodeCloud(original).accepted);
  }
}

TEST_F(TestDracoEncode, RoundTrips64BitIntegerFields) {
  for (const uint8_t datatype : {PointField::INT64, PointField::UINT64}) {
    auto cloud = makeRawCloud(1);
    cloud.point_step = 32;
    cloud.row_step = 32;
    cloud.data.resize(32);
    cloud.fields.push_back(makeField("timestamp", 16, datatype, 2));
    const uint64_t values[2] = {0x0000000100000002ULL, 0xFEDCBA9876543210ULL};
    memcpy(cloud.data.data() + 16, values, sizeof(values));

    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << "Datatype " << static_cast<uint32_t>(datatype) <<
      ": " << encoded.error;
    ASSERT_TRUE(encoded.message.has_value());
    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << "Datatype " << static_cast<uint32_t>(datatype) <<
      ": " << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    uint64_t decoded_values[2] = {};
    memcpy(decoded_values, decoded.cloud->data.data() + 16, sizeof(decoded_values));
    EXPECT_EQ(decoded_values[0], values[0]) << "Datatype " << static_cast<uint32_t>(datatype);
    EXPECT_EQ(decoded_values[1], values[1]) << "Datatype " << static_cast<uint32_t>(datatype);
  }
}

TEST_F(TestDracoEncode, RoundTrips64BitIntegerColorFields) {
  for (const uint8_t datatype : {PointField::INT64, PointField::UINT64}) {
    auto cloud = makeRawCloud(1);
    cloud.point_step = 20;
    cloud.row_step = 20;
    cloud.data.resize(20);
    cloud.fields.back() = makeField("rgb", 12, datatype);
    const uint64_t value = 0xFEDCBA9876543210ULL;
    memcpy(cloud.data.data() + 12, &value, sizeof(value));

    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << "Datatype " << static_cast<uint32_t>(datatype) <<
      ": " << encoded.error;
    ASSERT_TRUE(encoded.message.has_value());
    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << "Datatype " << static_cast<uint32_t>(datatype) <<
      ": " << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    uint64_t decoded_value = 0;
    memcpy(&decoded_value, decoded.cloud->data.data() + 12, sizeof(decoded_value));
    EXPECT_EQ(decoded_value, value) << "Datatype " << static_cast<uint32_t>(datatype);
  }
}

TEST_F(TestDracoEncode, RoundTripsBoolField) {
  auto cloud = makeRawCloud(1);
  cloud.point_step = 17;
  cloud.row_step = 17;
  cloud.data.resize(17);
  cloud.fields.push_back(makeField("valid", 16, PointField::BOOL));
  cloud.data[16] = 1;

  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  ASSERT_EQ(decoded.cloud->data.size(), 17u);
  EXPECT_EQ(decoded.cloud->data[16], 1u);
  EXPECT_EQ(decoded.cloud->fields.at(4).datatype, PointField::BOOL);
}

TEST_F(TestDracoEncode, RoundTripsThroughSubscriber) {
  const auto encoded = encodeCloud(makeRawCloud());
  ASSERT_TRUE(encoded.accepted) << encoded.error;

  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_EQ(decoded.cloud->data.size(), 16u * kNumPoints);
  EXPECT_EQ(decoded.cloud->row_step, decoded.cloud->width * decoded.cloud->point_step);

  std::vector<float> expected;
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    expected.push_back(static_cast<float>(point));
    expected.push_back(static_cast<float>(2 * point));
    expected.push_back(static_cast<float>(3 * point));
  }
  expectNear(expected, *decoded.cloud, 3);
}

// A padded cloud (the rows are longer than the points in them) is legal and must survive
// with every point at the right position - the padding has to be removed before encoding.
TEST_F(TestDracoEncode, AcceptsPaddedRows) {
  auto cloud = makeRawCloud();
  cloud.height = 2;
  cloud.width = kNumPoints / 2;
  cloud.row_step = cloud.width * cloud.point_step + 8;
  cloud.data.resize(static_cast<size_t>(cloud.height) * cloud.row_step, 0);
  for (uint32_t point = 0; point < cloud.width * cloud.height; ++point) {
    const float value[4] = {static_cast<float>(point), static_cast<float>(2 * point),
      static_cast<float>(3 * point), 0.5f};
    memcpy(cloud.data.data() + static_cast<size_t>(point / cloud.width) * cloud.row_step +
      static_cast<size_t>(point % cloud.width) * cloud.point_step, value, 16);
  }
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;

  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);

  std::vector<float> expected;
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    expected.push_back(static_cast<float>(point));
    expected.push_back(static_cast<float>(2 * point));
    expected.push_back(static_cast<float>(3 * point));
  }
  expectNear(expected, *decoded.cloud, 3);
}

TEST_F(TestDracoEncode, RepacksPaddedRowsBeforeFilteringNonDenseCloud) {
  PointCloud2 cloud;
  cloud.width = 1;
  cloud.height = 2;
  cloud.point_step = 16;
  cloud.row_step = 32;
  cloud.is_dense = false;
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("y", 4, PointField::FLOAT32),
    makeField("z", 8, PointField::FLOAT32),
    makeField("rgb", 12, PointField::FLOAT32),
  };
  cloud.data.assign(2 * cloud.row_step, 0);
  const float first[4] = {1.0f, 2.0f, 3.0f, 0.5f};
  const float second[4] = {4.0f, 5.0f, 6.0f, 0.5f};
  memcpy(cloud.data.data(), first, sizeof(first));
  memcpy(cloud.data.data() + cloud.row_step, second, sizeof(second));
  const float nan = std::numeric_limits<float>::quiet_NaN();
  memcpy(cloud.data.data() + cloud.point_step, &nan, sizeof(nan));

  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  ASSERT_EQ(decoded.cloud->width, 2u);
  ASSERT_EQ(decoded.cloud->data.size(), 32u);
  expectNear({1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f}, *decoded.cloud, 3);
}

// The color tweak stores 4 bytes per color (8 with the 64-bit tweak), so a color field
// narrower per component than that cannot carry the tweaked attribute. The encoder then
// disables the tweak and stores the field as a regular attribute, so the cloud still
// round-trips unchanged. This also covers the grayscale mode of ctu-vras/point_cloud_color,
// whose field_type parameter can turn the "rgb" field into a single UINT8 or UINT16 value.
TEST_F(TestDracoEncode, RoundTripsRgbFieldNarrowerThanColorTweak) {
  auto cloud = makeRawCloud();
  cloud.fields.at(3).datatype = PointField::UINT8;   // the 4 byte rgb float is now one byte
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    cloud.data[static_cast<size_t>(point) * 16 + 12] = static_cast<uint8_t>(point + 1);
  }
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    EXPECT_EQ(decoded.cloud->data[static_cast<size_t>(point) * 16 + 12],
      static_cast<uint8_t>(point + 1)) << "Color byte of point " << point <<
      " did not survive the round trip.";
  }

  auto rgba = makeRawCloud();
  rgba.fields.at(3) = makeField("rgba", 12, PointField::UINT16, 2);   // 4 bytes, tweak needs 8
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    const uint16_t values[2] = {static_cast<uint16_t>(point + 1),
      static_cast<uint16_t>(2 * point + 1)};
    memcpy(&rgba.data[static_cast<size_t>(point) * 16 + 12], values, sizeof(values));
  }
  const auto encoded_rgba = encodeCloud(rgba);
  ASSERT_TRUE(encoded_rgba.accepted) << encoded_rgba.error;
  const auto decoded_rgba = decodeCloud(encoded_rgba.message.value());
  ASSERT_TRUE(decoded_rgba.accepted) << decoded_rgba.error;
  ASSERT_NE(decoded_rgba.cloud, nullptr);
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    const uint16_t expected[2] = {static_cast<uint16_t>(point + 1),
      static_cast<uint16_t>(2 * point + 1)};
    uint16_t actual = 0;
    memcpy(&actual, &decoded_rgba.cloud->data[static_cast<size_t>(point) * 16 + 12],
      sizeof(actual));
    EXPECT_EQ(actual, expected[0]) << "Color of point " << point <<
      " did not survive the round trip.";
    memcpy(&actual, &decoded_rgba.cloud->data[static_cast<size_t>(point) * 16 + 14],
      sizeof(actual));
    EXPECT_EQ(actual, expected[1]) << "Color of point " << point <<
      " did not survive the round trip.";
  }
}

// A FLOAT64 field must not leave the 64-bit color tweak enabled for the next field.
// This FLOAT32 color attribute fits exactly; retaining the tweak would double its width and
// incorrectly reject the cloud.
TEST_F(TestDracoEncode, ResetsColorTweakAfterFloat64Field) {
  auto cloud = makeRawCloud(4);
  cloud.point_step = 16;
  cloud.row_step = 16 * 4;
  cloud.data.assign(16 * 4, 0);
  cloud.fields = {
    makeField("intensity", 0, PointField::FLOAT64),
    makeField("rgb", 12, PointField::FLOAT32),
  };
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  const auto decoded = decodeCloud(encoded.message.value());
  EXPECT_TRUE(decoded.accepted) << decoded.error;
}

// DepthAI, Intel RealSense and the Odin driver all publish a colored
// cloud the same way: FLOAT32 x, y, z followed by a FLOAT32 "rgb" field whose value is a
// packed 0x00RRGGBB integer reinterpreted as a float. The codec stores the four bytes of
// the field as the color attribute and must deliver them back unchanged.
TEST_F(TestDracoEncode, AcceptsPackedRgbFloatCloudFromSensors) {
  const auto encoded = encodeCloud(makePackedColorCloud(0x00));
  ASSERT_TRUE(encoded.accepted) << encoded.error;

  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);

  for (uint32_t point = 0; point < kNumPoints; ++point) {
    EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), packedColorOf(point))
      << "Color of point " << point << " did not survive the round trip.";
  }
}

// The Odin driver never sets is_dense on its rgb cloud (it defaults to false) and
// RealSense marks its ordered clouds as non-dense, so the packed layout above also has
// to pass the invalid point filter, which reads x, y, z as floats before the fields are
// otherwise validated.
TEST_F(TestDracoEncode, AcceptsNonDensePackedRgbFloatCloud) {
  auto cloud = makePackedColorCloud(0x00);
  cloud.is_dense = false;
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;

  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);

  for (uint32_t point = 0; point < kNumPoints; ++point) {
    EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), packedColorOf(point))
      << "Color of point " << point << " did not survive the round trip.";
  }
}

// Ouster driver publishes colored clouds through the pcl point types "xyzrgb" and "xyzrgba"
// (pcl::PointXYZRGB / pcl::PointXYZRGBA): FLOAT32 x, y, z followed by a UINT32 "rgb"
// field holding the packed color - an integer field, unlike the float-packed layouts
// above, so the codec has to recognize the color by the field name alone. The
// "color_point" point type (ouster_ros::ColorPoint) carries the color the same way,
// as an additional UINT32 "rgb" field next to the intensity and timestamp fields.
TEST_F(TestDracoEncode, AcceptsOusterXyzRgbCloud) {
  // xyzrgb: pcl::PointXYZRGB, the alpha byte is zero.
  {
    auto cloud = makePackedColorCloud(0x00);
    cloud.fields.at(3).datatype = PointField::UINT32;
    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << encoded.error;

    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    for (uint32_t point = 0; point < kNumPoints; ++point) {
      EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), packedColorOf(point))
        << "Color of point " << point << " did not survive the round trip.";
    }
  }
  // xyzrgba: pcl::PointXYZRGBA, an opaque alpha byte shares the uint32 with the color.
  {
    auto cloud = makePackedColorCloud(0xFF);
    cloud.fields.at(3).datatype = PointField::UINT32;
    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << encoded.error;

    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    for (uint32_t point = 0; point < kNumPoints; ++point) {
      EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), 0xFF000000u | packedColorOf(point))
        << "Color of point " << point << " did not survive the round trip.";
    }
  }
}

// ctu-vras/point_cloud_color packs its FLOAT32 "rgb" field differently: 0xFFRRGGBB with
// an opaque alpha byte in the most significant position. The codec reads the whole field
// as four color components, so the alpha byte has to survive the round trip as well.
TEST_F(TestDracoEncode, AcceptsPointColorPackedRgbWithAlphaByte) {
  const auto encoded = encodeCloud(makePackedColorCloud(0xFF));
  ASSERT_TRUE(encoded.accepted) << encoded.error;

  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);

  for (uint32_t point = 0; point < kNumPoints; ++point) {
    const uint32_t expected = 0xFF000000u | packedColorOf(point);
    EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), expected)
      << "Color of point " << point << " did not survive the round trip.";
  }
}

// rviz2's PointCloud2 display resolves the color of a point with one of its color
// transformers (point_cloud_transformer_factory.cpp in the rviz repository):
//  - "RGB8" reads a field named exactly "rgb" or "rgba" of datatype INT32, UINT32 or
//    FLOAT32 and reinterprets its four bytes as packed R, G, B, taking the alpha from
//    the top byte when the field is named "rgba" (rgb8_pc_transformer.cpp); a field
//    named "rgba" also switches the display into per-point alpha mode.
//  - "RGBF32" reads three separate FLOAT32 fields named "r", "g" and "b"
//    (rgbf32_pc_transformer.cpp).
// The tests below cover every layout an rviz2 display can pick up; the packed float and
// integer layouts of the sensor drivers above are the "rgb" half of the RGB8 approach.
TEST_F(TestDracoEncode, AcceptsRvizRgb8ColorFieldVariants)
{
  // "rgb" name with UINT32 datatype
  {
    auto cloud = makePackedColorCloud(0x00);
    cloud.fields.at(3) = makeField("rgb", 12, PointField::UINT32);
    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << encoded.error;

    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    for (uint32_t point = 0; point < kNumPoints; ++point) {
      EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), packedColorOf(point))
        << "Color of point " << point << " did not survive the round trip.";
    }
  }
  // "rgba" name with UINT32 datatype: rviz reads the alpha from the most significant byte.
  {
    auto cloud = makePackedColorCloud(0xFF);
    cloud.fields.at(3) = makeField("rgba", 12, PointField::UINT32);
    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << encoded.error;

    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    for (uint32_t point = 0; point < kNumPoints; ++point) {
      EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), 0xFF000000u | packedColorOf(point))
        << "Color of point " << point << " did not survive the round trip.";
    }
  }
  // "rgb" name with FLOAT32 datatype: rviz reinterprets the float bits the same way.
  {
    auto cloud = makePackedColorCloud(0x00);
    cloud.fields.at(3).name = "rgb";   // the packed color is already a FLOAT32 field
    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << encoded.error;

    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    for (uint32_t point = 0; point < kNumPoints; ++point) {
      EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), packedColorOf(point))
        << "Color of point " << point << " did not survive the round trip.";
    }
  }
  // "rgba" name with FLOAT32 datatype: rviz reinterprets the float bits the same way.
  {
    auto cloud = makePackedColorCloud(0xFF);
    cloud.fields.at(3).name = "rgba";   // the packed color is already a FLOAT32 field
    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << encoded.error;

    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    for (uint32_t point = 0; point < kNumPoints; ++point) {
      EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), 0xFF000000u | packedColorOf(point))
        << "Color of point " << point << " did not survive the round trip.";
    }
  }
  // INT32 datatype: rviz accepts a signed word as well, only the bits matter.
  {
    auto cloud = makePackedColorCloud(0x00);
    cloud.fields.at(3).datatype = PointField::INT32;
    const auto encoded = encodeCloud(cloud);
    ASSERT_TRUE(encoded.accepted) << encoded.error;

    const auto decoded = decodeCloud(encoded.message.value());
    ASSERT_TRUE(decoded.accepted) << decoded.error;
    ASSERT_NE(decoded.cloud, nullptr);

    for (uint32_t point = 0; point < kNumPoints; ++point) {
      EXPECT_EQ(readPackedColor(*decoded.cloud, point, 12), packedColorOf(point))
        << "Color of point " << point << " did not survive the round trip.";
    }
  }
}

// The RGBF32 approach of rviz2: the color sits in three separate FLOAT32 fields named
// "r", "g" and "b" instead of one packed word. The codec maps these names to Draco
// COLOR attributes (attributeTypes in draco_publisher.cpp), so the channels have to
// survive the round trip like any other float attribute.
TEST_F(TestDracoEncode, AcceptsRvizRgbF32ColorChannels)
{
  auto cloud = makeRawCloud();
  cloud.point_step = 24;
  cloud.row_step = 24 * kNumPoints;
  cloud.data.assign(static_cast<size_t>(cloud.row_step) * cloud.height, 0);
  cloud.fields = {
    makeField("x", 0, PointField::FLOAT32),
    makeField("y", 4, PointField::FLOAT32),
    makeField("z", 8, PointField::FLOAT32),
    makeField("r", 12, PointField::FLOAT32),
    makeField("g", 16, PointField::FLOAT32),
    makeField("b", 20, PointField::FLOAT32),
  };
  for (uint32_t point = 0; point < kNumPoints; ++point) {
    const float values[6] = {
      static_cast<float>(point), static_cast<float>(2 * point), static_cast<float>(3 * point),
      static_cast<float>(point) / 10.0f, static_cast<float>(point + 1) / 10.0f,
      static_cast<float>(point + 2) / 10.0f};
    memcpy(cloud.data.data() + static_cast<size_t>(point) * 24, values, sizeof(values));
  }
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;

  const auto decoded = decodeCloud(encoded.message.value());
  ASSERT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);

  for (uint32_t point = 0; point < kNumPoints; ++point) {
    EXPECT_NEAR(static_cast<float>(point) / 10.0f, readFloat(*decoded.cloud, point, 12), 1e-2)
      << "Red channel of point " << point << " did not survive the round trip.";
    EXPECT_NEAR(
      static_cast<float>(point + 1) / 10.0f, readFloat(*decoded.cloud, point, 16), 1e-2)
      << "Green channel of point " << point << " did not survive the round trip.";
    EXPECT_NEAR(
      static_cast<float>(point + 2) / 10.0f, readFloat(*decoded.cloud, point, 20), 1e-2)
      << "Blue channel of point " << point << " did not survive the round trip.";
  }
}

TEST_F(TestDracoEncode, AcceptsEmptyCloud) {
  auto cloud = makeRawCloud();
  cloud.width = 0;
  cloud.row_step = 0;
  cloud.data.clear();
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;
}

TEST_F(TestDracoEncode, RejectsFieldOffsetOutsideOfPointStep) {
  auto cloud = makeRawCloud();
  cloud.fields.at(0).offset = 0x40000000u;
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

// The three components of the field span 12 bytes, which do not fit into the 16 byte point
// at the declared offset.
TEST_F(TestDracoEncode, RejectsFieldNotFittingIntoPointStep) {
  auto cloud = makeRawCloud();
  cloud.fields = {makeField("x", 8, PointField::FLOAT32, 3)};
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

TEST_F(TestDracoEncode, RejectsEmptyBufferWithDeclaredPoints) {
  auto cloud = makeRawCloud();
  // the metadata is consistent in 32-bit arithmetic: 4 MiB * 1024 rows is 0 when truncated
  cloud.data.clear();
  cloud.row_step = 4194304;
  cloud.height = 1024;
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

TEST_F(TestDracoEncode, RejectsZeroPointStepWithPoints) {
  auto cloud = makeRawCloud();
  cloud.point_step = 0;
  cloud.row_step = cloud.data.size();
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

TEST_F(TestDracoEncode, RejectsBufferShorterThanDeclared) {
  auto cloud = makeRawCloud();
  cloud.data.resize(cloud.data.size() - 4);
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

// Draco keeps the number of attribute components in a signed 8-bit field, a bigger count
// would silently truncate the attribute that is read from the buffer.
TEST_F(TestDracoEncode, RejectsTooManyFieldComponents) {
  auto cloud = makeRawCloud(1);
  cloud.fields = {makeField("x", 0, PointField::FLOAT32, 0x40000001u)};
  cloud.point_step = 16;
  cloud.row_step = 16;
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

TEST_F(TestDracoEncode, RejectsFieldWithoutComponents) {
  auto cloud = makeRawCloud();
  cloud.fields = {makeField("x", 0, PointField::FLOAT32, 0)};
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

// The filter that drops the invalid points works with the x, y, z fields and has to refuse
// a cloud that does not have them instead of throwing.
TEST_F(TestDracoEncode, RejectsNonDenseCloudWithoutXyz) {
  auto cloud = makeRawCloud();
  cloud.is_dense = false;
  cloud.fields = {makeField("intensity", 0, PointField::FLOAT32)};
  const auto encoded = encodeCloud(cloud);
  EXPECT_FALSE(encoded.accepted);
}

// Non-dense variant of RejectsFieldOffsetOutsideOfPointStep: the invalid point filter reads
// the coordinates before the generic field validation happens, so it needs its own guard.
TEST_F(TestDracoEncode, RejectsNonDenseCloudWithXyzOffsetOutsideOfPointStep) {
  auto cloud = makeRawCloud();
  cloud.is_dense = false;
  cloud.fields.at(0).offset = 0x40000000u;
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

// Non-dense encoder input needs to reject clouds that do not have FLOAT_32 fields x, y, z.
// It needs these fields to recognize invalid points to filter them out before passing the cloud
// to draco.
TEST_F(TestDracoEncode, RejectsNonDenseCloudWithNonFloatXyzAtPointEnd) {
  auto cloud = makeRawCloud();
  cloud.is_dense = false;
  cloud.fields.at(0).datatype = PointField::UINT8;
  cloud.fields.at(0).offset = cloud.point_step - 1;   // the last byte, read as a FLOAT_32
  EXPECT_FALSE(encodeCloud(cloud).accepted);
}

// If the invalid-point filter drops every point, the encoder must still produce a decodable
// empty message.
TEST_F(TestDracoEncode, RoundTripsCloudWhereAllPointsAreFilteredOut) {
  auto cloud = makeRawCloud(3);
  cloud.is_dense = false;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (uint32_t point = 0; point < 3; ++point) {
    memcpy(cloud.data.data() + static_cast<size_t>(point) * 16, &nan, sizeof(nan));
  }
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  ASSERT_TRUE(encoded.message.has_value());
  EXPECT_FALSE(encoded.message->compressed_data.empty());
  const auto decoded = decodeCloud(*encoded.message);
  EXPECT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_TRUE(decoded.cloud->data.empty());
}

// A cloud with invalid points is a normal input, the invalid points are just dropped.
TEST_F(TestDracoEncode, AcceptsNonDenseCloudWithInvalidPoints) {
  auto cloud = makeRawCloud();
  cloud.is_dense = false;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  memcpy(cloud.data.data() + 3 * 16, &nan, sizeof(nan));
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  ASSERT_TRUE(encoded.message.has_value());
  EXPECT_EQ(encoded.message->width, kNumPoints - 1);
}

// Clouds with 64-bit xyz are also accepted (though not compressed very well).
TEST_F(TestDracoEncode, AcceptsNonDenseCloud64WithInvalidPoints) {
  auto cloud = makeRawCloud64();
  cloud.is_dense = false;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  memcpy(cloud.data.data() + 3 * 28, &nan, sizeof(nan));
  const auto encoded = encodeCloud(cloud);
  ASSERT_TRUE(encoded.accepted) << encoded.error;
  ASSERT_TRUE(encoded.message.has_value());
  EXPECT_EQ(encoded.message->width, kNumPoints - 1);
  const auto decoded = decodeCloud(*encoded.message);
  EXPECT_TRUE(decoded.accepted) << decoded.error;
  ASSERT_NE(decoded.cloud, nullptr);
  EXPECT_EQ(decoded.cloud->data.size(), cloud.data.size() - 28);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

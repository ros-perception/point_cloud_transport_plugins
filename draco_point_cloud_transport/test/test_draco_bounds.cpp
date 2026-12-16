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
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <point_cloud_interfaces/msg/compressed_point_cloud2.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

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

float readFloat(const PointCloud2 & cloud, uint32_t point, uint32_t offset)
{
  float value = 0.0f;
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

// A padded cloud (the rows are longer than the points in them) is legal and must survive.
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

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

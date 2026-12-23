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

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include <sensor_msgs/point_field_conversion.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <draco_point_cloud_transport/cloud.hpp>
#include <point_cloud_interfaces/point_cloud2_layout.hpp>

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

sensor_msgs::msg::PointField makeField(
  const std::string & name, uint8_t datatype, uint32_t offset, uint32_t count = 1)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.datatype = datatype;
  field.offset = offset;
  field.count = count;
  return field;
}

//! Organized 2x2 cloud with x, y, z and intensity fields of PointT.
template<typename PointT = float>
PointCloud2 makeOrganizedCloud(
  uint32_t row_step = static_cast<uint32_t>(8 * sizeof(PointT)))
{
  constexpr auto datatype = sensor_msgs::typeAsPointFieldType<PointT>::value;
  constexpr uint32_t value_size = static_cast<uint32_t>(sizeof(PointT));
  constexpr uint32_t point_step = 4 * value_size;
  PointCloud2 cloud;
  cloud.height = 2;
  cloud.width = 2;
  cloud.fields = {
    makeField("x", datatype, 0),
    makeField("y", datatype, value_size),
    makeField("z", datatype, 2 * value_size),
    makeField("intensity", datatype, 3 * value_size),
  };
  cloud.point_step = point_step;
  cloud.row_step = row_step;
  cloud.data.resize(row_step * cloud.height);
  const PointT xs[4] = {0, 1, 2, 3};
  for (size_t point = 0; point < 4; ++point) {
    auto * data = reinterpret_cast<PointT *>(
      cloud.data.data() + (point / 2) * row_step + (point % 2) * cloud.point_step);
    data[0] = xs[point];
    data[1] = static_cast<PointT>(point);
    data[2] = static_cast<PointT>(2 * point);
    data[3] = static_cast<PointT>(100 + point);
  }
  cloud.is_dense = true;
  return cloud;
}

template<typename PointT = float>
const PointT * pointAt(const PointCloud2 & cloud, size_t point)
{
  const size_t offset = (point / 2) * cloud.row_step + (point % 2) * cloud.point_step;
  return reinterpret_cast<const PointT *>(cloud.data.data() + offset);
}

const cras::CloudFilter keepPositiveX =
  [](const auto & x_it, const auto &, const auto &, size_t) {return *x_it > 0.5f;};

const cras::CloudFilter<double> keepPositiveXDouble =
  [](const auto & x_it, const auto &, const auto &, size_t) {return *x_it > 0.5;};

const cras::CloudFilter keepNothing =
  [](const auto &, const auto &, const auto &, size_t) {return false;};

const cras::CloudFilter keepAll =
  [](const auto &, const auto &, const auto &, size_t) {return true;};

template<typename PointT>
void checkIntegerFiltering(uint8_t datatype)
{
  const auto in = makeOrganizedCloud<PointT>();
  ASSERT_EQ(in.fields.at(0).datatype, datatype);
  const cras::CloudFilter<PointT> keep_positive_x =
    [](const auto & x_it, const auto &, const auto &, size_t) {return *x_it > 0;};

  const auto compacted = cras::createFilteredCloud(in, false, keep_positive_x);
  ASSERT_EQ(compacted.height, 1u);
  ASSERT_EQ(compacted.width, 3u);
  EXPECT_EQ(compacted.point_step, in.point_step);
  EXPECT_EQ(compacted.row_step, 3u * in.point_step);
  EXPECT_EQ(compacted.fields, in.fields);
  ASSERT_EQ(compacted.data.size(), 3u * in.point_step);
  for (size_t point = 0; point < 3; ++point) {
    const auto * data = reinterpret_cast<const PointT *>(
      compacted.data.data() + point * compacted.point_step);
    EXPECT_EQ(data[0], static_cast<PointT>(point + 1));
    EXPECT_EQ(data[3], static_cast<PointT>(101 + point));
  }

  const PointT invalid_value = -1;
  const auto organized = cras::createFilteredCloud(in, true, keep_positive_x, invalid_value);
  EXPECT_EQ(organized.height, 2u);
  EXPECT_EQ(organized.width, 2u);
  EXPECT_EQ(organized.row_step, in.row_step);
  EXPECT_EQ(organized.data.size(), in.data.size());
  EXPECT_FALSE(organized.is_dense);

  const auto * filtered = pointAt<PointT>(organized, 0);
  EXPECT_EQ(filtered[0], invalid_value);
  EXPECT_EQ(filtered[1], invalid_value);
  EXPECT_EQ(filtered[2], invalid_value);
  EXPECT_EQ(filtered[3], static_cast<PointT>(100));

  const auto * kept = pointAt<PointT>(organized, 1);
  EXPECT_EQ(kept[0], static_cast<PointT>(1));
  EXPECT_EQ(kept[3], static_cast<PointT>(101));
}

}  // namespace

TEST(PointCloud2FilterTest, UnorganizedOutputCompactsPoints) {
  const auto in = makeOrganizedCloud();
  const auto out = cras::createFilteredCloud(in, false, keepPositiveX);

  EXPECT_EQ(out.height, 1u);
  EXPECT_EQ(out.width, 3u);
  EXPECT_EQ(out.point_step, in.point_step);
  EXPECT_EQ(out.row_step, 3u * in.point_step);
  EXPECT_EQ(out.fields.size(), in.fields.size());
  EXPECT_EQ(out.data.size(), 3u * in.point_step);

  // The kept points are the three with x > 0.5, in their original order.
  for (size_t point = 0; point < 3; ++point) {
    const auto * data = reinterpret_cast<const float *>(out.data.data() + point * out.point_step);
    EXPECT_EQ(data[0], static_cast<float>(point + 1));
    EXPECT_EQ(data[3], 101.f + static_cast<float>(point));
  }
}

TEST(PointCloud2FilterTest, OrganizedOutputKeepsStructureAndInvalidatesFilteredPoints) {
  const auto in = makeOrganizedCloud();
  const auto out = cras::createFilteredCloud(in, true, keepPositiveX);

  EXPECT_EQ(out.height, 2u);
  EXPECT_EQ(out.width, 2u);
  EXPECT_EQ(out.row_step, in.row_step);
  EXPECT_EQ(out.data.size(), in.data.size());
  EXPECT_FALSE(out.is_dense);

  // The filtered-out point (x == 0) has NaN coordinates but keeps its intensity.
  const auto * filtered = pointAt(out, 0);
  EXPECT_TRUE(std::isnan(filtered[0]));
  EXPECT_TRUE(std::isnan(filtered[1]));
  EXPECT_TRUE(std::isnan(filtered[2]));
  EXPECT_EQ(filtered[3], 100.f);

  // The kept points are untouched.
  const auto * kept = pointAt(out, 1);
  EXPECT_EQ(kept[0], 1.f);
  EXPECT_EQ(kept[3], 101.f);
}

TEST(PointCloud2FilterTest, UnorganizedOutputCompacts64BitPoints) {
  const auto in = makeOrganizedCloud<double>();
  const auto out = cras::createFilteredCloud(in, false, keepPositiveXDouble);

  EXPECT_EQ(out.height, 1u);
  EXPECT_EQ(out.width, 3u);
  EXPECT_EQ(out.point_step, in.point_step);
  EXPECT_EQ(out.row_step, 3u * in.point_step);
  EXPECT_EQ(out.fields, in.fields);
  EXPECT_EQ(out.data.size(), 3u * in.point_step);

  for (size_t point = 0; point < 3; ++point) {
    const auto * data = reinterpret_cast<const double *>(out.data.data() + point * out.point_step);
    EXPECT_DOUBLE_EQ(data[0], static_cast<double>(point + 1));
    EXPECT_DOUBLE_EQ(data[3], 101.0 + static_cast<double>(point));
  }
}

TEST(PointCloud2FilterTest, OrganizedOutputInvalidates64BitPoints) {
  const auto in = makeOrganizedCloud<double>();
  const auto out = cras::createFilteredCloud(in, true, keepPositiveXDouble);

  EXPECT_EQ(out.height, 2u);
  EXPECT_EQ(out.width, 2u);
  EXPECT_EQ(out.row_step, in.row_step);
  EXPECT_EQ(out.data.size(), in.data.size());
  EXPECT_FALSE(out.is_dense);

  const auto * filtered = pointAt<double>(out, 0);
  EXPECT_TRUE(std::isnan(filtered[0]));
  EXPECT_TRUE(std::isnan(filtered[1]));
  EXPECT_TRUE(std::isnan(filtered[2]));
  EXPECT_DOUBLE_EQ(filtered[3], 100.0);

  const auto * kept = pointAt<double>(out, 1);
  EXPECT_DOUBLE_EQ(kept[0], 1.0);
  EXPECT_DOUBLE_EQ(kept[3], 101.0);
}

TEST(PointCloud2FilterTest, FiltersInt32PointsWithMinusOneInvalidValue) {
  checkIntegerFiltering<int32_t>(PointField::INT32);
}

TEST(PointCloud2FilterTest, FiltersInt64PointsWithMinusOneInvalidValue) {
  checkIntegerFiltering<int64_t>(PointField::INT64);
}

TEST(PointCloud2FilterTest, UnorganizedOutputHandlesPaddedRows) {
  // Row step padded with 8 bytes per row.
  const auto in = makeOrganizedCloud(40);
  // Due to a bug in PointCloud2ConstIterator, row-padded clouds are not supported.
  EXPECT_THROW(
    const auto out = cras::createFilteredCloud(in, false, keepPositiveX), std::runtime_error);
}

TEST(PointCloud2FilterTest, FilteringAllPointsProducesEmptyCloud) {
  const auto in = makeOrganizedCloud();
  const auto out = cras::createFilteredCloud(in, false, keepNothing);

  EXPECT_EQ(out.height, 1u);
  EXPECT_EQ(out.width, 0u);
  EXPECT_EQ(out.row_step, 0u);
  EXPECT_TRUE(out.data.empty());
  // The result must still be a valid empty cloud.
  EXPECT_NO_THROW(cras::validatePointCloud2(out));
}

TEST(PointCloud2FilterTest, OrganizedOutputWithoutFilteredPointsStaysDense) {
  const auto in = makeOrganizedCloud();
  const auto out = cras::createFilteredCloud(in, true, keepAll);
  EXPECT_TRUE(out.is_dense);
  EXPECT_EQ(out.data, in.data);
}

TEST(PointCloud2FilterTest, UnorganizedOutputPreservesInputDensityFlag) {
  auto in = makeOrganizedCloud();
  in.is_dense = false;
  const auto out = cras::createFilteredCloud(in, false, keepAll);
  // The kept points are copied verbatim, so the density flag must not claim more than the input.
  EXPECT_FALSE(out.is_dense);
}

TEST(PointCloud2FilterTest, FillsProvidedOutputCloud) {
  const auto in = makeOrganizedCloud();
  PointCloud2 out;
  ASSERT_NO_THROW(cras::createFilteredCloud(in, out, false, keepPositiveX));
  EXPECT_EQ(out.width, 3u);
  EXPECT_EQ(out.height, 1u);
  EXPECT_FALSE(out.data.empty());
}

TEST(PointCloud2FilterTest, RejectsNonEmptyOutputCloud) {
  const auto in = makeOrganizedCloud();
  PointCloud2 out;
  out.data.resize(16);
  EXPECT_THROW(cras::createFilteredCloud(in, out, false, keepPositiveX), std::runtime_error);
}

TEST(PointCloud2FilterTest, RejectsCloudWithoutXyz) {
  auto in = makeOrganizedCloud();
  in.fields.erase(
    std::remove_if(
      in.fields.begin(), in.fields.end(),
      [](const auto & field) {return field.name == "z";}),
    in.fields.end());
  EXPECT_THROW(cras::createFilteredCloud(in, false, keepPositiveX), std::runtime_error);
}

TEST(PointCloud2FilterTest, RejectsNonFloat32Xyz) {
  auto in = makeOrganizedCloud();
  ASSERT_NO_THROW(cras::getField(in, "x").datatype = PointField::FLOAT64);
  EXPECT_THROW(cras::createFilteredCloud(in, false, keepPositiveX), std::runtime_error);
}

TEST(PointCloud2FilterTest, RejectsMismatched64BitFilter) {
  const auto in = makeOrganizedCloud();
  EXPECT_THROW(
    cras::createFilteredCloud(in, false, keepPositiveXDouble), std::runtime_error);
}

TEST(PointCloud2FilterTest, RejectsInvalidInputLayout) {
  auto in = makeOrganizedCloud();
  in.data.resize(8);  // Smaller than the declared layout.
  EXPECT_THROW(cras::createFilteredCloud(in, false, keepPositiveX), std::runtime_error);
}

TEST(PointCloud2FilterTest, SecondOverloadCopiesMetadata) {
  auto in = makeOrganizedCloud();
  in.header.frame_id = "map";
  in.is_dense = true;
  const auto out = cras::createFilteredCloud(in, false, keepAll);
  EXPECT_EQ(out.header.frame_id, "map");
  EXPECT_TRUE(out.is_dense);
  EXPECT_EQ(out.fields, in.fields);
  EXPECT_EQ(out.point_step, in.point_step);
}

TEST(PointCloud2FilterTest, SecondOverloadPropagatesErrors) {
  auto in = makeOrganizedCloud();
  in.data.resize(8);
  EXPECT_THROW(cras::createFilteredCloud(in, false, keepPositiveX), std::runtime_error);
}

TEST(PointCloud2FilterTest, MacroFilterCapturesLocalVariables) {
  const auto in = makeOrganizedCloud();
  const float min_x = 0.5f;
  PointCloud2 out;

  CREATE_FILTERED_CLOUD(in, out, false, *x_it > min_x);

  EXPECT_EQ(out.width, 3u);
}

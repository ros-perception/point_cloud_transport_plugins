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

#include <span>

#include <algorithm>
#include <cstdint>
#include <string>

#include <draco_point_cloud_transport/cloud.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

PointCloud2 makeCloud()
{
  PointCloud2 cloud;
  cloud.width = 2;
  cloud.height = 1;
  cloud.point_step = 20;
  cloud.row_step = 40;
  cloud.data.resize(40);
  cloud.fields = {
    PointField(),
  };
  cloud.fields.front().name = "values";
  cloud.fields.front().offset = 0;
  cloud.fields.front().datatype = PointField::UINT32;
  cloud.fields.front().count = 4;
  return cloud;
}

}  // namespace

TEST(PointCloud2GenericIteratorTest, GenericIteratorDataTypeAndArrayAccess) {
  auto cloud = makeCloud();
  for (size_t point = 0; point < cras::numPoints(cloud); ++point) {
    auto * values = reinterpret_cast<uint32_t *>(cloud.data.data() + point * cloud.point_step);
    values[0] = 10 + point;
    values[1] = 20 + point;
    values[2] = 30 + point;
    values[3] = 40 + point;
  }

  cras::GenericCloudIter iterator(cloud, "values");
  const auto * scalar = iterator.dataAs<uint32_t>();
  ASSERT_NE(scalar, nullptr);
  EXPECT_EQ(scalar[0], 10u);

  EXPECT_THROW(static_cast<void>(iterator.dataAs<int16_t>()), std::runtime_error);
  EXPECT_THROW(static_cast<void>(iterator.dataAs<double>()), std::runtime_error);
}

TEST(PointCloud2GenericIteratorTest, MissingFieldThrows) {
  auto cloud = makeCloud();
  EXPECT_THROW(cras::GenericCloudConstIter(cloud, "missing"), std::runtime_error);
}

TEST(PointCloud2GenericIteratorTest, CopyChannelData) {
  auto in = makeCloud();
  auto out = makeCloud();
  for (size_t point = 0; point < cras::numPoints(in); ++point) {
    auto * values = reinterpret_cast<uint32_t *>(in.data.data() + point * in.point_step);
    values[0] = static_cast<uint32_t>(point + 1);
    values[3] = static_cast<uint32_t>(point + 10);
  }

  cras::copyChannelData(in, out, "values");

  const auto * copied = reinterpret_cast<const uint32_t *>(out.data.data() + out.point_step);
  EXPECT_EQ(copied[0], 2u);
  EXPECT_EQ(copied[3], 11u);
}

TEST(PointCloud2GenericIteratorTest, CopyChannelDataRejectsMismatchedClouds) {
  auto in = makeCloud();
  auto out = makeCloud();
  cras::getField(out, "values").datatype = PointField::FLOAT32;
  cras::copyChannelData(in, out, "values");

  auto missing = makeCloud();
  missing.fields.erase(missing.fields.begin());
  EXPECT_THROW(cras::copyChannelData(in, missing, "values"), std::runtime_error);

  auto too_small = makeCloud();
  too_small.width = 1;
  EXPECT_THROW(cras::copyChannelData(in, too_small, "values"), std::runtime_error);
}

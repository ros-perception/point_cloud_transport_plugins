/*
 * Copyright (c) 2023, Czech Technical University in Prague
 * Copyright (c) 2019, paplhjak
 * Copyright (c) 2009, Willow Garage, Inc.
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

#ifndef DRACO_POINT_CLOUD_TRANSPORT__CLOUD_HPP_
#define DRACO_POINT_CLOUD_TRANSPORT__CLOUD_HPP_

/**
 * \file
 * \brief Utilities for comfortable working with PointCloud2 messages.
 * \author Martin Pecka
 */

#include <functional>
#include <limits>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace cras
{

//! \brief Shorthand for sensor_msgs::PointCloud2
typedef ::sensor_msgs::msg::PointCloud2 Cloud;

//! \brief Cloud float field iterator.
typedef ::sensor_msgs::PointCloud2Iterator<float> CloudIter;

//! \brief Cloud int field iterator.
typedef ::sensor_msgs::PointCloud2Iterator<int> CloudIndexIter;

//! \brief Const cloud float field iterator.
typedef ::sensor_msgs::PointCloud2ConstIterator<float> CloudConstIter;

//! \brief Const cloud int field iterator.
typedef ::sensor_msgs::PointCloud2ConstIterator<int> CloudIndexConstIter;

//! \brief Shorthand for sensor_msgs::PointCloud2Modifier.
typedef ::sensor_msgs::PointCloud2Modifier CloudModifier;

/**
 * \brief Return the number of points the given pointcloud contains.
 * \param[in] cloud The cloud to examine.
 * \return The number of points.
 */
[[nodiscard]] constexpr size_t numPoints(const ::cras::Cloud & cloud)
{
  return static_cast<size_t>(cloud.height) * static_cast<size_t>(cloud.width);
}

/**
 * \brief Return true if the cloud contains a field with the given name.
 * \param[in] cloud The cloud to search.
 * \param[in] fieldName Name of the field.
 * \return Whether the field is there or not.
 */
[[nodiscard]] bool hasField(const ::cras::Cloud & cloud, const ::std::string & fieldName);

/**
 * \brief Return the sensor_msgs::msg::PointField with the given name.
 * \param[in] cloud Cloud to extract the field from.
 * \param[in] fieldName Name of the field.
 * \return Reference to the field.
 * \throws std::runtime_error if the field doesn't exist.
 */
[[nodiscard]] ::sensor_msgs::msg::PointField & getField(
  ::cras::Cloud & cloud, const ::std::string & fieldName);

/**
 * \brief Return the sensor_msgs::msg::PointField with the given name.
 * \param[in] cloud Cloud to extract the field from.
 * \param[in] fieldName Name of the field.
 * \return Reference to the field.
 * \throws std::runtime_error if the field doesn't exist.
 */
[[nodiscard]] const ::sensor_msgs::msg::PointField & getField(
  const ::cras::Cloud & cloud,
  const ::std::string & fieldName);

/**
 * \brief Return the size (in bytes) of a sensor_msgs::msg::PointField datatype.
 * \param[in] datatype The datatype (one of sensor_msgs::msg::PointField::(U?INT(8|16|32)|FLOAT(32|64)) constants).
 * \return Size of the datatype in bytes.
 * \throws std::runtime_error if wrong datatype is passed.
 */
[[nodiscard]] size_t sizeOfPointField(int datatype);

/**
 * \brief Return the size (in bytes) of the data represented by the sensor_msgs::msg::PointField.
 * \param[in] field The pointfield specification.
 * \return Size of the data.
 * \throws std::runtime_error if wrong datatype is passed.
 */
[[nodiscard]] size_t sizeOfPointField(const ::sensor_msgs::msg::PointField & field);

/**
 * \brief Validate the layout of a point cloud.
 * \param[in] cloud The point cloud to check.
 * \throws std::runtime_error on validation error
 */
void validatePointCloud2(const sensor_msgs::msg::PointCloud2 & cloud);

/**
 * \brief Copy data belonging to the given field from `in` cloud to `out` cloud.
 * \param[in] in The input cloud.
 * \param[out] out The ouptut cloud. It has to be resized to contain at least that many points as the input cloud.
 *                 It also has to have the given field present already.
 * \param[in] fieldName Name of the field whose data should be copied.
 * \throws std::runtime_error If the output cloud is smaller (in nr. of points) than the input cloud.
 * \throws std::runtime_error If the given field doesn't exist in either of the clouds.
 */
void copyChannelData(
  const ::cras::Cloud & in, ::cras::Cloud & out,
  const ::std::string & fieldName);

template<typename PointT = float>
using CloudFilter =
  std::function<bool(
      const sensor_msgs::PointCloud2ConstIterator<PointT> &,
      const sensor_msgs::PointCloud2ConstIterator<PointT> &,
      const sensor_msgs::PointCloud2ConstIterator<PointT> &,
      size_t)>;

/**
 * \brief Create a pointcloud that contains a subset of points of in_cloud defined by
 * the filter. The result is saved into out_cloud.
 * \param[in] in_cloud the cloud message to use
 * \param[out] out_cloud the cloud message to fill
 * \param[in] keep_organized whether to keep the organized structure of the cloud
 * \param[in] filter the filter to apply (a boolean lambda expression); the filter is passed the
 *                   iterators x_it, y_it, z_it and current point index i.
 *                   Points for which the filter is true are part of the final pointcloud.
 * \param[in] invalid_value the value to use for invalid points (used when keep_organized is true).
 * \throws std::runtime_error on error
 */
template<typename PointT>
void createFilteredCloud(
  const sensor_msgs::msg::PointCloud2 & in_cloud, sensor_msgs::msg::PointCloud2 & out_cloud,
  bool keep_organized, const CloudFilter<PointT> & filter,
  PointT invalid_value = std::numeric_limits<PointT>::quiet_NaN());

/**
 * \brief Create a pointcloud that contains a subset of points of in_cloud defined by
 * the filter. The result is saved into out_cloud.
 * \param[in] in_cloud the cloud message to use
 * \param[in] keep_organized whether to keep the organized structure of the cloud
 * \param[in] filter the filter to apply (a boolean lambda expression); the filter is passed the
 *                   iterators x_it, y_it, z_it and current point index i.
 *                   Points for which the filter is true are part of the final pointcloud.
 * \param[in] invalid_value the value to use for invalid points (used when keep_organized is true).
 * \return Output cloud.
 * \throws std::runtime_error on error
 */
template<typename PointT>
sensor_msgs::msg::PointCloud2 createFilteredCloud(
  const sensor_msgs::msg::PointCloud2 & in_cloud, bool keep_organized,
  const CloudFilter<PointT> & filter,
  PointT invalid_value = std::numeric_limits<PointT>::quiet_NaN());

/**
 * \brief Create a pointcloud that contains a subset of points of `IN` defined by
 * the filter `FILTER`. The result is saved into `OUT`. `FILTER` should be a boolean expression
 * which can use the following: `i`: index of the point, `x_it, y_it, z_it` iterators to XYZ coordinates.
 * Points for which FILTER is true are part of the final pointcloud.
 */
#define CREATE_FILTERED_CLOUD(IN, OUT, KEEP_ORGANIZED, FILTER) do { \
  cras::createFilteredCloud<float>( \
  (IN), (OUT), (KEEP_ORGANIZED), \
  [&](const auto x_it, const auto y_it, const auto z_it, const auto i) {return FILTER;}); \
} while (false)
}  // namespace cras

#include "cloud/impl/cloud.hpp"

namespace cras
{

/**
 * \brief GenericCloudIter and GenericCloudConstIter are iterators of fields of types unknown at compile time.
 *
 * \details
 * The iterators allow you to dereference them into an unsigned char, which doesn't however need to be the actual data,
 * as they may span multiple bytes.
 *
 * It adds function rawData() which returns a pointer to the current position in the uchar data stream. You can use
 * reinterpret_cast to transform the data into some desired type and get or set the value. Any kind of data safety is on
 * you.
 *
 * Another provided function is dataAs<Type>() which returns the current iterator position as a pointer to data of the
 * requested type. This function does a basic check that the requested data type has the same size as the type of the
 * iterated field.
 *
 * The non-const iterator also provides method copyData() which can copy the field data from another generic iterator.
 * This can be used to copy fields of types which are not known at compile time.
 */
typedef ::cras::impl::GenericCloudIterator<> GenericCloudIter;

//! \copydoc ::cras::GenericCloudIter
typedef ::cras::impl::GenericCloudConstIterator<> GenericCloudConstIter;

}  // namespace cras

#endif  // DRACO_POINT_CLOUD_TRANSPORT__CLOUD_HPP_

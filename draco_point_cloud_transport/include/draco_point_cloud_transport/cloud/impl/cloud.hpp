/*
 * Copyright (c) 2023, Czech Technical University in Prague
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


/**
 * \file
 * \brief Utilities for comfortable working with PointCloud2 messages.
 * \author Martin Pecka
 */

#ifndef DRACO_POINT_CLOUD_TRANSPORT__CLOUD__IMPL__CLOUD_HPP_
#define DRACO_POINT_CLOUD_TRANSPORT__CLOUD__IMPL__CLOUD_HPP_

#include <format>
#include <string>
#include <type_traits>

#include <point_cloud_interfaces/point_cloud2_layout.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/point_field_conversion.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace cras
{

namespace impl
{

/**
 * \brief Base of a generic cloud iterator which can return the data in the raw type.
 * \tparam T Type of the value on which the child class will be templated.
 * \tparam TT Type of the value to be retrieved (same as T except for constness).
 * \tparam U Type of the raw data in PointCloud2 (only uchar and const uchar are supported).
 * \tparam C Type of the pointcloud to intialize from (const or not).
 * \tparam V The derived class (yop, curiously recurring template pattern).
 */
template<typename T, typename TT, typename U, typename C, template<typename> class V>
class GenericCloudIteratorBase : public ::sensor_msgs::impl::PointCloud2IteratorBase<T, TT, U, C, V>
{
public:
  /**
   * \param[in] cloud_msg The PointCloud2 to iterate upon.
   * \param[in] field_name The field to iterate upon.
   */
  GenericCloudIteratorBase(C & cloudMsg, const ::std::string & fieldName);

  /**
   * \brief Get the byte size of the field which this iterator iterates.
   * \return Size in bytes.
   */
  inline size_t getFieldSize() const {return this->fieldSize;}

  /**
   * \brief Return a pointer to the raw data of this field. Only `getFieldSize()` bytes after this pointer are valid.
   * \return The pointer.
   */
  U * rawData() const;

protected:
  //! \brief The byte size of the field which this iterator iterates.
  size_t fieldSize = 0;
};

/**
 * \brief Generic const cloud iterator which can return the data in the raw type.
 */
template<typename T = unsigned char>
class GenericCloudConstIterator
  : public GenericCloudIteratorBase<T, const T, const unsigned char,
    const ::sensor_msgs::msg::PointCloud2, GenericCloudConstIterator>
{
public:
  /**
   * \param[in] cloud_msg The PointCloud2 to iterate upon.
   * \param[in] field_name The field to iterate upon.
   */
  GenericCloudConstIterator(
    const ::sensor_msgs::msg::PointCloud2 & cloud_msg,
    const ::std::string & field_name)
  : GenericCloudIteratorBase<T, const T, const unsigned char, const ::sensor_msgs::msg::PointCloud2,
      GenericCloudConstIterator>::GenericCloudIteratorBase(cloud_msg, field_name)
  {
  }

  /**
   * \brief Return the raw data converted to the given datatype. The datatype has to have the same size as the field.
   * \tparam D Type of the data the field should be converted to.
   * \return Pointer to the current raw data converted to the given datatype.
   * \throws std::runtime_error If sizeof(D) is not the same as getFieldSize().
   */
  template<typename D>
  const D * dataAs() const
  {
    if (sizeof(D) != this->getFieldSize()) {
      throw ::std::runtime_error(
              ::std::format(
                "Cannot convert field of size {} to a type of size {}",
                this->getFieldSize(), sizeof(D)));
    }
    return reinterpret_cast<const D *>(this->rawData());
  }
};

/**
 * \brief Generic non-const cloud iterator which can return the data in the raw type.
 */
template<typename T = unsigned char>
class GenericCloudIterator
  : public GenericCloudIteratorBase<T, T, unsigned char, ::sensor_msgs::msg::PointCloud2,
    GenericCloudIterator>
{
public:
  /**
   * \param[in] cloud_msg The PointCloud2 to iterate upon.
   * \param[in] field_name The field to iterate upon.
   */
  GenericCloudIterator(
    ::sensor_msgs::msg::PointCloud2 & cloud_msg,
    const ::std::string & field_name)
  : GenericCloudIteratorBase<T, T, unsigned char, ::sensor_msgs::msg::PointCloud2,
      GenericCloudIterator>::GenericCloudIteratorBase(cloud_msg, field_name)
  {
  }

  /**
   * \brief Return the raw data converted to the given datatype. The datatype has to have the same size as the field.
   * \tparam D Type of the data the field should be converted to.
   * \return Pointer to the current raw data converted to the given datatype.
   * \throws std::runtime_error If sizeof(D) is not the same as getFieldSize().
   */
  template<typename D>
  D * dataAs() const
  {
    if (sizeof(D) != this->getFieldSize()) {
      throw ::std::runtime_error(
              ::std::format(
                "Cannot convert field of size {} to a type of size {}",
                this->getFieldSize(), sizeof(D)));
    }
    return reinterpret_cast<D *>(this->rawData());
  }

  /**
   * \brief Copy all values of this field from another iterator.
   * \param otherIter The other iterator.
   */
  void copyData(const ::cras::impl::GenericCloudConstIterator<T> & otherIter) const;

  /**
   * \brief Copy all values of this field from another iterator.
   * \param otherIter The other iterator.
   */
  void copyData(const ::cras::impl::GenericCloudIterator<T> & otherIter) const;
};

// workaround until https://github.com/ros2/common_interfaces/pull/369 is released
template<typename PointT>
constexpr uint8_t getFieldType()
{
  if constexpr (std::is_same_v<PointT, uint64_t>) {
    return sensor_msgs::msg::PointField::UINT64;
  } else if constexpr (std::is_same_v<PointT, int64_t>) {
    return sensor_msgs::msg::PointField::INT64;
  } else if constexpr (std::is_same_v<PointT, double>) {
    return sensor_msgs::msg::PointField::FLOAT64;
  } else if constexpr (std::is_same_v<PointT, bool>) {
    return sensor_msgs::msg::PointField::BOOL;
  } else {
    return sensor_msgs::typeAsPointFieldType<PointT>::value;
  }
}

}  // namespace impl

template<typename PointT>
void createFilteredCloud(
  const sensor_msgs::msg::PointCloud2 & in_cloud, sensor_msgs::msg::PointCloud2 & out_cloud,
  const bool keep_organized, const cras::CloudFilter<PointT> & filter, const PointT invalid_value)
{
  validatePointCloud2(in_cloud);

  if (!out_cloud.data.empty()) {
    throw std::runtime_error("Output cloud is not empty");
  }

  // There is a bug in PointCloud2ConstIterator - it doesn't handle row-padded clouds.
  // TODO(peci1): remove this check when PointCloud2ConstIterator is fixed.
  if (static_cast<uint64_t>(in_cloud.width) * in_cloud.point_step != in_cloud.row_step) {
    throw std::runtime_error("Row-padded clouds are not yet supported");
  }

  for (const char * name : {"x", "y", "z"}) {
    if (!hasField(in_cloud, name)) {
      throw std::runtime_error(
        "Cannot filter points from a point cloud without x, y, and z fields.");
    }
    const auto & field = getField(in_cloud, name);
    const auto expected_field_type = impl::getFieldType<PointT>();
    // we assume x, y, z are PointT channels, so verify that.
    if (field.datatype != expected_field_type) {
      throw std::runtime_error(
        std::string("Field ") + name +
        " has wrong PointField type " + std::to_string(field.datatype) + " (should be " +
        std::to_string(expected_field_type) + "). Cannot use it for filtering.");
    }
    if (static_cast<uint64_t>(field.offset) + sizeOfPointField(field) > in_cloud.point_step) {
      throw std::runtime_error(
        std::string("Field ") + name +
        " does not fit inside the point step. Cannot use it for filtering.");
    }
  }

  const auto inputIsOrganized = in_cloud.height > 1;
  const auto outIsOrganized = keep_organized && inputIsOrganized;

  point_cloud_interfaces::copyCloudMetadata(out_cloud, in_cloud);
  out_cloud.height = outIsOrganized ? in_cloud.height : 1;
  out_cloud.width = outIsOrganized ? in_cloud.width : 0;
  try {
    out_cloud.data.reserve(in_cloud.data.size());
  } catch (const std::exception & e) {
    throw std::runtime_error(
      std::string("Failed to reserve memory for output cloud: ") + e.what());
  }

  sensor_msgs::PointCloud2ConstIterator<PointT> x_it(in_cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<PointT> y_it(in_cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<PointT> z_it(in_cloud, "z");
  const auto numPoints = static_cast<uint64_t>(in_cloud.width) * in_cloud.height;

  if (!outIsOrganized) {
    for (size_t i = 0; i < numPoints; ++i, ++x_it, ++y_it, ++z_it) {
      if (filter(x_it, y_it, z_it, i)) {
        const size_t from =
          (i / in_cloud.width) * in_cloud.row_step + (i % in_cloud.width) * in_cloud.point_step;
        const size_t to = from + in_cloud.point_step;
        try {
          out_cloud.data.insert(
            out_cloud.data.end(), in_cloud.data.begin() + from, in_cloud.data.begin() + to);
        } catch (const std::exception & e) {
          throw std::runtime_error(
            std::string("Failed to insert data into output cloud: ") + e.what());
        }
        out_cloud.width++;
      }
    }
    out_cloud.row_step = out_cloud.width * out_cloud.point_step;
  } else {
    try {
      out_cloud.data.insert(out_cloud.data.end(), in_cloud.data.begin(), in_cloud.data.end());
    } catch (const std::exception & e) {
      throw std::runtime_error(
        std::string("Failed to reserve memory for output cloud: ") + e.what());
    }
    sensor_msgs::PointCloud2Iterator<PointT> x_out_it(out_cloud, "x");
    sensor_msgs::PointCloud2Iterator<PointT> y_out_it(out_cloud, "y");
    sensor_msgs::PointCloud2Iterator<PointT> z_out_it(out_cloud, "z");
    for (size_t i = 0; i < numPoints;
      ++i, ++x_it, ++y_it, ++z_it, ++x_out_it, ++y_out_it, ++z_out_it)
    {
      if (!filter(x_it, y_it, z_it, i)) {
        *x_out_it = *y_out_it = *z_out_it = invalid_value;
        out_cloud.is_dense = false;
      }
    }
  }
}

template<typename PointT>
sensor_msgs::msg::PointCloud2 createFilteredCloud(
  const sensor_msgs::msg::PointCloud2 & in_cloud, bool keep_organized,
  const CloudFilter<PointT> & filter, PointT invalid_value)
{
  sensor_msgs::msg::PointCloud2 out_cloud;
  createFilteredCloud(in_cloud, out_cloud, keep_organized, filter, invalid_value);
  return out_cloud;
}

}  // namespace cras

#endif  // DRACO_POINT_CLOUD_TRANSPORT__CLOUD__IMPL__CLOUD_HPP_

/*
 * Copyright (c) 2023, Open Source Robotics Foundation, Inc.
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
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <point_cloud_interfaces/point_cloud2_layout.hpp>

#include <zlib_point_cloud_transport/zlib_subscriber.hpp>

#include "zlib_cpp.hpp"

namespace zlib_point_cloud_transport
{
namespace
{

// A DEFLATE match emits at most 258 bytes for about 2 bits, giving a theoretical
// 1032:1 expansion ratio. Allow almost 10x headroom over that bound.
constexpr uint64_t kMaxDecompressionRatio = 10000;

bool exceedsExpansionRatio(const uint64_t decompressed_size, const uint64_t compressed_size)
{
  if (decompressed_size == 0) {
    return false;
  }
  if (compressed_size == 0) {
    return true;
  }
  // Equivalent to decompressed_size > compressed_size * kMaxDecompressionRatio, without
  // overflowing the multiplication.
  return (decompressed_size - 1) / compressed_size >= kMaxDecompressionRatio;
}

}  // namespace

void ZlibSubscriber::declareParameters()
{
}

ZlibSubscriber::DecodeResult ZlibSubscriber::decodeTyped(
  const point_cloud_interfaces::msg::CompressedPointCloud2 & msg) const
{
  // Compressed messages cannot have empty compressed data.
  if (msg.compressed_data.empty()) {
    return tl::make_unexpected("Received compressed Zlib message with zero length.");
  }

  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(
    msg.width, msg.height, msg.point_step, msg.row_step, std::nullopt);
  if (!layout) {
    return tl::make_unexpected("Zlib: invalid point cloud layout: " + layout.error());
  }

  // Protect against decompression bombs.
  const auto compressed_size = static_cast<uint64_t>(msg.compressed_data.size());
  if (exceedsExpansionRatio(layout->declared_bytes, compressed_size)) {
    return tl::make_unexpected("Zlib: decompressed size exceeds the expansion ratio limit.");
  }

  zlib::Decomp decomp;
  if (!decomp.IsSucc()) {
    return tl::make_unexpected("Zlib decompressor failed to initialize.");
  }

  std::vector<uint8_t> decompressed;
  std::string error;
  if (!decomp.Process(
    msg.compressed_data.data(), msg.compressed_data.size(),
    layout->declared_bytes, decompressed, error))
  {
    return tl::make_unexpected(error);
  }

  const auto decompressed_layout = point_cloud_interfaces::validatePointCloud2Layout(
    msg.width, msg.height, msg.point_step, msg.row_step, decompressed.size());
  if (!decompressed_layout) {
    return tl::make_unexpected(
      "Zlib: invalid decompressed data layout: " + decompressed_layout.error());
  }

  sensor_msgs::msg::PointCloud2::SharedPtr result;
  try {
    result = std::make_shared<sensor_msgs::msg::PointCloud2>();
    point_cloud_interfaces::copyCloudMetadata(*result, msg);
    result->data = std::move(decompressed);
  } catch (const std::exception & e) {
    return tl::make_unexpected(
      std::string("Zlib: failed to allocate or copy the point cloud: ") + e.what());
  }

  return result;
}

}  // namespace zlib_point_cloud_transport

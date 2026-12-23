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

#include <zstd.h>

#include <cstdint>
#include <exception>
#include <list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <point_cloud_interfaces/point_cloud2_layout.hpp>

#include <zstd_point_cloud_transport/zstd_subscriber.hpp>

namespace zstd_point_cloud_transport
{
namespace
{

// A 128 KiB RLE block costs a 3-byte header and one data byte, giving a theoretical
// 32768:1 expansion ratio. Allow about 3x headroom over that bound.
constexpr uint64_t kMaxDecompressionRatio = 100000;

bool exceedsExpansionRatio(uint64_t const decompressed_size, const uint64_t compressed_size)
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

void ZstdSubscriber::declareParameters()
{
}

std::string ZstdSubscriber::getDataType() const
{
  return "point_cloud_interfaces/msg/CompressedPointCloud2";
}

ZstdSubscriber::DecodeResult ZstdSubscriber::decodeTyped(
  const point_cloud_interfaces::msg::CompressedPointCloud2 & msg) const
{
  // Compressed messages cannot have empty compressed data.
  if (msg.compressed_data.empty()) {
    return tl::make_unexpected("Received compressed Zstd message with zero length.");
  }

  if (!this->zstd_context_) {
    return tl::make_unexpected("Zstd decompressor failed to initialize.");
  }

  const auto layout = point_cloud_interfaces::validatePointCloud2Layout(
    msg.width, msg.height, msg.point_step, msg.row_step, std::nullopt);
  if (!layout) {
    return tl::make_unexpected("Zstd: invalid point cloud layout: " + layout.error());
  }

  // Protect against decompression bombs.
  const auto compressed_size = static_cast<uint64_t>(msg.compressed_data.size());
  if (exceedsExpansionRatio(layout->declared_bytes, compressed_size)) {
    return tl::make_unexpected("Zstd: decompressed size exceeds the expansion ratio limit.");
  }

  const uint64_t est_decomp_size = ZSTD_getFrameContentSize(
    msg.compressed_data.data(), msg.compressed_data.size());

  if (est_decomp_size == ZSTD_CONTENTSIZE_ERROR) {
    return tl::make_unexpected("Zstd: input is not a valid compressed frame.");
  }
  if (est_decomp_size == ZSTD_CONTENTSIZE_UNKNOWN) {
    return tl::make_unexpected(
      "Zstd: decompressed size is unknown; streaming frames are not supported.");
  }

  // Cap the decompressed size at the declared point cloud size.
  if (est_decomp_size > layout->declared_bytes) {
    return tl::make_unexpected(
      "Zstd: decompressed size exceeds the declared point cloud size.");
  }

  const auto result = std::make_shared<sensor_msgs::msg::PointCloud2>();
  try {
    result->data.resize(static_cast<size_t>(est_decomp_size));

    const size_t decomp_size = ZSTD_decompressDCtx(
      this->zstd_context_.get(),
      result->data.data(),
      static_cast<size_t>(est_decomp_size),
      msg.compressed_data.data(),
      msg.compressed_data.size());

    if (ZSTD_isError(decomp_size)) {
      return tl::make_unexpected(
        std::string("Zstd decompression failed: ") + ZSTD_getErrorName(decomp_size));
    }

    const auto decompressed_layout = point_cloud_interfaces::validatePointCloud2Layout(
      msg.width, msg.height, msg.point_step, msg.row_step, decomp_size);
    if (!decompressed_layout) {
      return tl::make_unexpected(
        "Zstd: invalid decompressed data layout: " + decompressed_layout.error());
    }

    point_cloud_interfaces::copyCloudMetadata(*result, msg);
    result->data.resize(decomp_size);

    return result;
  } catch (const std::exception & e) {
    return tl::make_unexpected(
      std::string("Zstd: failed to allocate the point cloud: ") + e.what());
  }

  return result;
}

}  // namespace zstd_point_cloud_transport

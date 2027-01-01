// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace umeonigiri_vision
{

struct FastSamTensorShape
{
  int n_dims{0};
  bool nchw{false};
  int64_t batch{0};
  int64_t channels{0};
  int64_t height{0};
  int64_t width{0};
  float scale{0.0F};
  std::size_t bytes{0};
};

struct FastSamHeadGeometry
{
  int map_h{0};
  int map_w{0};
  int reg_channels{0};
  int dfl_bins{0};
  float stride_x{0.0F};
  float stride_y{0.0F};
  std::size_t cells{0};
  std::size_t reg_count{0};
};

struct FastSamDecodedBox
{
  float x0{0.0F};
  float y0{0.0F};
  float x1{0.0F};
  float y1{0.0F};
};

inline bool FastSamTensorHW(
  const FastSamTensorShape& shape, int& height, int& width) noexcept
{
  if (shape.n_dims != 4 || !shape.nchw || shape.batch != 1) return false;
  if (shape.height <= 0 || shape.width <= 0 ||
      shape.height > std::numeric_limits<int>::max() ||
      shape.width > std::numeric_limits<int>::max()) {
    return false;
  }
  height = static_cast<int>(shape.height);
  width = static_cast<int>(shape.width);
  return true;
}

inline bool AnalyzeFastSamHead(
  const FastSamTensorShape& reg, const FastSamTensorShape& cls,
  int input_w, int input_h, FastSamHeadGeometry& out) noexcept
{
  out = FastSamHeadGeometry{};
  if (input_w <= 0 || input_h <= 0) return false;

  int map_h = 0;
  int map_w = 0;
  if (!FastSamTensorHW(cls, map_h, map_w) || cls.channels != 1 ||
      !std::isfinite(cls.scale) || cls.scale <= 0.0F) {
    return false;
  }
  int reg_h = 0;
  int reg_w = 0;
  if (!FastSamTensorHW(reg, reg_h, reg_w) || reg_h != map_h || reg_w != map_w ||
      !std::isfinite(reg.scale) || reg.scale <= 0.0F) {
    return false;
  }
  if (reg.channels <= 0 || reg.channels % 4 != 0) return false;
  const int64_t channels = reg.channels;
  const int64_t dfl_bins = channels / 4;
  if (dfl_bins > 32) return false;

  const std::size_t cells =
    static_cast<std::size_t>(map_h) * static_cast<std::size_t>(map_w);
  if (cells > std::numeric_limits<std::size_t>::max() /
      static_cast<std::size_t>(channels)) {
    return false;
  }
  const std::size_t reg_count = cells * static_cast<std::size_t>(channels);
  if (cls.bytes < cells || reg.bytes < reg_count) return false;

  const float stride_x = static_cast<float>(input_w) / static_cast<float>(map_w);
  const float stride_y = static_cast<float>(input_h) / static_cast<float>(map_h);
  if (!std::isfinite(stride_x) || stride_x <= 0.0F ||
      !std::isfinite(stride_y) || stride_y <= 0.0F) {
    return false;
  }

  out.map_h = map_h;
  out.map_w = map_w;
  out.reg_channels = static_cast<int>(channels);
  out.dfl_bins = static_cast<int>(dfl_bins);
  out.stride_x = stride_x;
  out.stride_y = stride_y;
  out.cells = cells;
  out.reg_count = reg_count;
  return true;
}

inline FastSamDecodedBox DecodeFastSamBox(
  const FastSamHeadGeometry& geo, int cell_x, int cell_y, const float dist[4],
  int input_w, int input_h) noexcept
{
  const float cx = (static_cast<float>(cell_x) + 0.5F) * geo.stride_x;
  const float cy = (static_cast<float>(cell_y) + 0.5F) * geo.stride_y;
  FastSamDecodedBox box;
  box.x0 = std::clamp(cx - dist[0] * geo.stride_x, 0.0F, static_cast<float>(input_w));
  box.y0 = std::clamp(cy - dist[1] * geo.stride_y, 0.0F, static_cast<float>(input_h));
  box.x1 = std::clamp(cx + dist[2] * geo.stride_x, 0.0F, static_cast<float>(input_w));
  box.y1 = std::clamp(cy + dist[3] * geo.stride_y, 0.0F, static_cast<float>(input_h));
  return box;
}

}  // namespace umeonigiri_vision

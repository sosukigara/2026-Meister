// SPDX-License-Identifier: MIT
#pragma once

namespace umeonigiri_vision
{

struct CoordScale
{
  double sx{1.0};
  double sy{1.0};
};

/// Scale from source image pixels into the published detection coordinate space.
/// A non-positive coord extent means identity (input image pixels).
inline CoordScale ComputeCoordScale(
  int coord_width, int coord_height, int frame_width, int frame_height) noexcept
{
  CoordScale scale;
  if (coord_width > 0 && frame_width > 0) {
    scale.sx = static_cast<double>(coord_width) / static_cast<double>(frame_width);
  }
  if (coord_height > 0 && frame_height > 0) {
    scale.sy = static_cast<double>(coord_height) / static_cast<double>(frame_height);
  }
  return scale;
}

}  // namespace umeonigiri_vision

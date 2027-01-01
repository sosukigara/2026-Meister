// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include "umeonigiri_vision/fastsam_decode_guard.hpp"

namespace umeonigiri_vision {
namespace {

FastSamTensorShape ValidShape(int64_t channels, int64_t height, int64_t width,
                               std::size_t bytes, float scale = 0.01F) {
  FastSamTensorShape shape;
  shape.n_dims = 4;
  shape.nchw = true;
  shape.batch = 1;
  shape.channels = channels;
  shape.height = height;
  shape.width = width;
  shape.scale = scale;
  shape.bytes = bytes;
  return shape;
}

TEST(FastSamDecodeGuardTest, RejectsNhwcInsufficientBytesAndInvalidScale) {
  FastSamHeadGeometry geo;
  const FastSamTensorShape cls = ValidShape(1, 4, 4, 16);
  const FastSamTensorShape reg = ValidShape(16, 4, 4, 16 * 16);
  ASSERT_TRUE(AnalyzeFastSamHead(reg, cls, 640, 352, geo));

  FastSamTensorShape nhwc_cls = cls;
  nhwc_cls.nchw = false;
  EXPECT_FALSE(AnalyzeFastSamHead(reg, nhwc_cls, 640, 352, geo));

  FastSamTensorShape nhwc_reg = reg;
  nhwc_reg.nchw = false;
  EXPECT_FALSE(AnalyzeFastSamHead(nhwc_reg, cls, 640, 352, geo));

  FastSamTensorShape small_cls = cls;
  small_cls.bytes = 15;
  EXPECT_FALSE(AnalyzeFastSamHead(reg, small_cls, 640, 352, geo));

  FastSamTensorShape small_reg = reg;
  small_reg.bytes = 16 * 16 - 1;
  EXPECT_FALSE(AnalyzeFastSamHead(small_reg, cls, 640, 352, geo));

  FastSamTensorShape nan_scale_reg = reg;
  nan_scale_reg.scale = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(AnalyzeFastSamHead(nan_scale_reg, cls, 640, 352, geo));

  FastSamTensorShape zero_scale_cls = cls;
  zero_scale_cls.scale = 0.0F;
  EXPECT_FALSE(AnalyzeFastSamHead(reg, zero_scale_cls, 640, 352, geo));
}

TEST(FastSamDecodeGuardTest, NonSquareGridUsesIndependentYStride) {
  FastSamHeadGeometry geo;
  const FastSamTensorShape cls = ValidShape(1, 40, 80, 3200);
  const FastSamTensorShape reg = ValidShape(4, 40, 80, 4 * 3200);
  ASSERT_TRUE(AnalyzeFastSamHead(reg, cls, 640, 480, geo));
  EXPECT_FLOAT_EQ(geo.stride_x, 8.0F);
  EXPECT_FLOAT_EQ(geo.stride_y, 12.0F);

  const float dist[4] = {1.0F, 1.0F, 1.0F, 1.0F};
  const FastSamDecodedBox box = DecodeFastSamBox(geo, 1, 2, dist, 640, 480);
  EXPECT_FLOAT_EQ(box.x0, 4.0F);
  EXPECT_FLOAT_EQ(box.y0, 18.0F);
  EXPECT_FLOAT_EQ(box.x1, 20.0F);
  EXPECT_FLOAT_EQ(box.y1, 42.0F);
}

}  // namespace
}  // namespace umeonigiri_vision

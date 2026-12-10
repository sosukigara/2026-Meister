// SPDX-License-Identifier: MIT
#include <gtest/gtest.h>

#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "umeonigiri_autonomy/map_generator.hpp"

namespace umeonigiri_autonomy {
namespace {

TEST(MapGenerator, ReportsWriteFailure) {
  const MapSpec spec;
  const auto grid = BuildNavWorldGrid(spec);
  EXPECT_FALSE(WritePgm("/nonexistent-dir-for-test/nav_world.pgm", spec, grid));
  EXPECT_FALSE(WriteMapYaml("/nonexistent-dir-for-test/nav_world.yaml", spec, "nav_world.pgm"));
  // Reject under-sized grid or invalid resolution without buffer over-read.
  EXPECT_FALSE(WritePgm("/tmp/invalid_size.pgm", spec, std::vector<uint8_t>(10, 0)));
  MapSpec bad_spec;
  bad_spec.resolution = 0.0;
  EXPECT_FALSE(WritePgm("/tmp/invalid_res.pgm", bad_spec, grid));

  // Reject NaN/Inf/oversized dimensions and invalid YAML parameters cleanly.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  MapSpec nan_width;
  nan_width.width_m = nan;
  EXPECT_TRUE(BuildNavWorldGrid(nan_width).empty());
  EXPECT_FALSE(WritePgm("/tmp/invalid_nan_w.pgm", nan_width, grid));

  MapSpec huge_dim;
  huge_dim.width_m = 1e9;
  huge_dim.resolution = 0.001;
  EXPECT_TRUE(BuildNavWorldGrid(huge_dim).empty());
  EXPECT_FALSE(WritePgm("/tmp/invalid_huge.pgm", huge_dim, grid));

  MapSpec bad_yaml;
  bad_yaml.origin_x = inf;
  EXPECT_FALSE(WriteMapYaml("/tmp/invalid_origin.yaml", bad_yaml, "nav_world.pgm"));
  EXPECT_FALSE(WriteMapYaml("/tmp/invalid_empty_img.yaml", spec, ""));
}

int At(const MapSpec& spec, const std::vector<uint8_t>& grid, double wx, double wy) {
  const int px = static_cast<int>((wx - spec.origin_x) / spec.resolution);
  const int py = static_cast<int>((wy - spec.origin_y) / spec.resolution);
  return grid[static_cast<std::size_t>(py) * spec.width() + px];
}

TEST(MapGenerator, GridIsTwelveMetresAtFiveCentimetres) {
  const MapSpec spec;
  EXPECT_EQ(spec.width(), 240);
  EXPECT_EQ(spec.height(), 240);
  EXPECT_EQ(BuildNavWorldGrid(spec).size(), 240u * 240u);
}

TEST(MapGenerator, OuterWallIsOccupied) {
  const MapSpec spec;
  const auto grid = BuildNavWorldGrid(spec);
  EXPECT_EQ(At(spec, grid, 0.0, 5.0), kOccupiedPixel);    // north
  EXPECT_EQ(At(spec, grid, 0.0, -5.0), kOccupiedPixel);   // south
  EXPECT_EQ(At(spec, grid, 5.0, 0.0), kOccupiedPixel);    // east
  EXPECT_EQ(At(spec, grid, -5.0, 0.0), kOccupiedPixel);   // west
}

TEST(MapGenerator, OpenFloorIsFree) {
  const MapSpec spec;
  const auto grid = BuildNavWorldGrid(spec);
  EXPECT_EQ(At(spec, grid, 0.0, 0.0), kFreePixel);
  EXPECT_EQ(At(spec, grid, 4.0, 4.0), kFreePixel);
}

TEST(MapGenerator, PillarIsOccupied) {
  const MapSpec spec;
  const auto grid = BuildNavWorldGrid(spec);
  EXPECT_EQ(At(spec, grid, -3.0, -3.0), kOccupiedPixel);
  EXPECT_EQ(At(spec, grid, 3.0, 3.0), kOccupiedPixel);
}

TEST(MapGenerator, OutsideTheEnclosureIsUnknown) {
  const MapSpec spec;
  const auto grid = BuildNavWorldGrid(spec);
  EXPECT_EQ(At(spec, grid, -5.9, -5.9), kUnknownPixel);
  EXPECT_EQ(At(spec, grid, 5.9, 5.9), kUnknownPixel);
}

TEST(MapGenerator, WallIsOneCellWideOnTheGrid) {
  const MapSpec spec;
  const auto grid = BuildNavWorldGrid(spec);
  EXPECT_EQ(At(spec, grid, 0.0, 4.925), kOccupiedPixel);
  EXPECT_EQ(At(spec, grid, 0.0, 4.875), kFreePixel);
}

TEST(MapGenerator, WallBoundaryMatchesPythonRounding) {
  const MapSpec spec;
  const auto grid = BuildNavWorldGrid(spec);
  // Boundary cells at half-cell offsets (-1.575); requires -ffp-contract=off to avoid FMA rounding.
  EXPECT_EQ(At(spec, grid, -1.575, -1.025), kFreePixel);
  EXPECT_EQ(At(spec, grid, -1.525, -1.025), kOccupiedPixel);
  EXPECT_EQ(At(spec, grid, 3.5, -1.575), kFreePixel);
  EXPECT_EQ(At(spec, grid, 3.5, -1.525), kOccupiedPixel);
}

TEST(MapGenerator, MatchesGoldenPgmByteForByte) {
  std::ifstream in(MAP_GOLDEN_PATH, std::ios::binary);
  ASSERT_TRUE(in.good()) << "missing golden " << MAP_GOLDEN_PATH;
  std::string magic;
  int width = 0;
  int height = 0;
  int max_value = 0;
  in >> magic >> width >> height >> max_value;
  ASSERT_EQ(magic, "P5");
  ASSERT_EQ(max_value, 255);
  in.get();  // Trailing newline after header

  std::vector<uint8_t> golden(static_cast<std::size_t>(width) * height);
  in.read(reinterpret_cast<char*>(golden.data()), static_cast<std::streamsize>(golden.size()));
  ASSERT_EQ(in.gcount(), static_cast<std::streamsize>(golden.size()));

  const MapSpec spec;
  const auto grid = BuildNavWorldGrid(spec);
  ASSERT_EQ(width, spec.width());
  ASSERT_EQ(height, spec.height());
  // PGM row 0 is max y; flip vertically to compare with grid.
  for (int row = 0; row < height; ++row) {
    for (int col = 0; col < width; ++col) {
      const auto golden_index = static_cast<std::size_t>(row) * width + col;
      const auto grid_index = static_cast<std::size_t>(height - 1 - row) * width + col;
      ASSERT_EQ(golden[golden_index], grid[grid_index]) << "row " << row << " col " << col;
    }
  }
}

}  // namespace
}  // namespace umeonigiri_autonomy

// SPDX-License-Identifier: MIT
#ifndef UMEONIGIRI_WEBNAV_TEST_GRID_HPP_
#define UMEONIGIRI_WEBNAV_TEST_GRID_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>

#include "nav_msgs/msg/occupancy_grid.hpp"

namespace umeonigiri_webnav {
namespace test {

using Grid = nav_msgs::msg::OccupancyGrid;

// Asymmetric origin (-1.0, -2.0) catches x/y swap bugs.
inline std::shared_ptr<Grid> MakeGrid(int size = 32, int fill = 0, int wall_row = 10) {
  auto grid = std::make_shared<Grid>();
  grid->info.width = static_cast<uint32_t>(size);
  grid->info.height = static_cast<uint32_t>(size);
  grid->info.resolution = 0.05;
  grid->info.origin.position.x = -1.0;
  grid->info.origin.position.y = -2.0;
  grid->data.assign(static_cast<std::size_t>(size) * static_cast<std::size_t>(size),
                    static_cast<int8_t>(fill));
  if (wall_row >= 0) {
    const std::size_t row = static_cast<std::size_t>(wall_row) * static_cast<std::size_t>(size);
    for (int c = 0; c < size; ++c) {
      grid->data[row + static_cast<std::size_t>(c)] = 100;
    }
  }
  return grid;
}

}  // namespace test
}  // namespace umeonigiri_webnav

#endif  // UMEONIGIRI_WEBNAV_TEST_GRID_HPP_

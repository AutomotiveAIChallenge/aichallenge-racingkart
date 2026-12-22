#include "occupancy_grid_map.hpp"
#include "test_utils.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{
using test::count_occupied;
using CellSet = std::set<std::pair<int, int>>;  // (column, row)

// 9 x 9 map used for the hole filling, and 10 x 10 map (origin (0, 0), 0.1 m) for the rest.
constexpr int hole_map_size = 9;
constexpr int map_size = 10;

// Obstacle of radius 0.2 m (2 cells) centered at cell (5, 5) of the 10 x 10 map.
const Obstacle obstacle_at_map_center{0.5, 0.4, 0.2};

OccupancyGridMap make_map(const int size, const CellSet & occupied_cells = {})
{
  std::vector<std::uint8_t> image(static_cast<std::size_t>(size * size), test::free_pixel);
  for (const std::pair<int, int> & cell : occupied_cells) {
    const int col = cell.first;
    const int row = cell.second;
    image[static_cast<std::size_t>(row * size + col)] = test::occupied_pixel;
  }
  OccupancyGridMapParams params;
  params.resolution = test::map_resolution;
  return OccupancyGridMap(image, size, size, params);
}

TEST(OccupancyGridMap, PixelsAreComparedWithThresholdWithoutNormalization)
{
  // The threshold 0.65 is compared with the raw 8-bit values, so 1 is free. The occupied row has
  // 5 pixels so that it is not filled as a small hole.
  const std::uint8_t black = 0;
  const std::uint8_t almost_black = 1;
  const std::vector<std::uint8_t> image{black,        black,        black,        black,
                                        black,        almost_black, almost_black, almost_black,
                                        almost_black, almost_black};
  OccupancyGridMapParams params;
  params.occupied_thresh = 0.65;

  const OccupancyGridMap map(image, 5, 2, params);

  EXPECT_FALSE(map.is_free(0, 0));
  EXPECT_TRUE(map.is_free(0, 1));
}

TEST(OccupancyGridMap, HoleOfFourCellsIsFilled)
{
  const CellSet square_of_four{{3, 3}, {4, 3}, {3, 4}, {4, 4}};
  const int expected_occupied = 0;

  const OccupancyGridMap map = make_map(hole_map_size, square_of_four);

  EXPECT_EQ(count_occupied(map), expected_occupied);
}

TEST(OccupancyGridMap, HoleOfFiveCellsIsKept)
{
  const CellSet line_of_five{{1, 6}, {2, 6}, {3, 6}, {4, 6}, {5, 6}};
  const int expected_occupied = 5;

  const OccupancyGridMap map = make_map(hole_map_size, line_of_five);

  EXPECT_EQ(count_occupied(map), expected_occupied);
}

TEST(OccupancyGridMap, DiagonallyConnectedCellsAreOneHole)
{
  // One region of 5 cells with 8-connectivity (kept), but five single-cell holes with
  // 4-connectivity (filled).
  const CellSet diagonal_of_five{{1, 1}, {2, 2}, {3, 3}, {4, 4}, {5, 5}};
  const int expected_occupied = 5;

  const OccupancyGridMap map = make_map(hole_map_size, diagonal_of_five);

  EXPECT_EQ(count_occupied(map), expected_occupied);
}

TEST(OccupancyGridMap, SmallHoleTouchingBorderIsFilled)
{
  const CellSet square_of_four_at_corner{{0, 0}, {1, 0}, {0, 1}, {1, 1}};
  const int expected_occupied = 0;

  const OccupancyGridMap map = make_map(hole_map_size, square_of_four_at_corner);

  EXPECT_EQ(count_occupied(map), expected_occupied);
}

TEST(OccupancyGridMap, ImageSizeMismatchThrows)
{
  const std::vector<std::uint8_t> five_pixels(5, test::free_pixel);
  const int width = 3;
  const int height = 2;

  EXPECT_THROW(
    OccupancyGridMap(five_pixels, width, height, OccupancyGridMapParams{}), std::invalid_argument);
}

TEST(OccupancyGridMap, WorldToMapRoundsToNearestCellWithRowsFromTop)
{
  // x = 0.34 -> 3.4 + 0.5 -> 3, y = 0.56 -> 9 - 5.6 + 0.5 -> 3.
  const OccupancyGridMap map = make_map(map_size);
  const Point2d point{0.34, 0.56};
  const Cell expected{3, 3};

  const Cell actual = map.world_to_map(point.x, point.y);

  EXPECT_EQ(actual.x, expected.x);
  EXPECT_EQ(actual.y, expected.y);
}

TEST(OccupancyGridMap, WorldToMapClipsToMap)
{
  // Below and to the left of the map: the bottom-left cell.
  const OccupancyGridMap map = make_map(map_size);
  const Point2d point_outside_map{-5.0, -5.0};
  const Cell expected{0, 9};

  const Cell actual = map.world_to_map(point_outside_map.x, point_outside_map.y);

  EXPECT_EQ(actual.x, expected.x);
  EXPECT_EQ(actual.y, expected.y);
}

TEST(OccupancyGridMap, MapToWorldReturnsCellCenter)
{
  // Column 3 -> x = 0.3, row 3 -> y = (9 - 3) * 0.1 = 0.6.
  const OccupancyGridMap map = make_map(map_size);
  const Cell cell{3, 3};
  const Point2d expected{0.3, 0.6};

  const Point2d actual = map.map_to_world(cell.x, cell.y);

  EXPECT_NEAR(actual.x, expected.x, 1e-12);
  EXPECT_NEAR(actual.y, expected.y, 1e-12);
}

TEST(OccupancyGridMap, ObstacleIsDrawnAsDiscOfCells)
{
  // 2 cells -> (ox, oy) in [-2, 2) x [-2, 2) with ox^2 + oy^2 <= 4:
  // 1 (oy = -2) + 3 (oy = -1) + 4 (oy = 0) + 3 (oy = 1) = 11.
  OccupancyGridMap map = make_map(map_size);
  const int expected_occupied = 11;

  map.add_obstacles({obstacle_at_map_center});

  EXPECT_EQ(count_occupied(map), expected_occupied);
}

TEST(OccupancyGridMap, ResetRemovesObstacles)
{
  OccupancyGridMap map = make_map(map_size);
  map.add_obstacles({obstacle_at_map_center});
  const int expected_occupied = 0;

  map.reset();

  EXPECT_EQ(count_occupied(map), expected_occupied);
}

TEST(OccupancyGridMap, ObstacleCrossingBorderIsDrawnInsideMap)
{
  // Centered at cell (0, 0): only ox, oy in {0, 1} are inside the map (4 cells).
  // NOTE: the Python implementation raises IndexError in this case.
  OccupancyGridMap map = make_map(map_size);
  const Obstacle obstacle_at_top_left_cell{0.0, 0.9, 0.2};
  const int expected_occupied = 4;

  map.add_obstacles({obstacle_at_top_left_cell});

  EXPECT_EQ(count_occupied(map), expected_occupied);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros

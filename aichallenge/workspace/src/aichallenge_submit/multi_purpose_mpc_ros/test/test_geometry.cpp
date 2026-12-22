#include "geometry.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace multi_purpose_mpc_ros
{
namespace
{

// Two lines crossing at (1, 1): y = x and y = -x + 2.
const Point2d rising_line_start{0.0, 0.0};
const Point2d rising_line_end{1.0, 1.0};
const Point2d falling_line_start{0.0, 2.0};
const Point2d falling_line_end{2.0, 0.0};

TEST(Geometry, PositiveModOfNegativeDividendIsPositive)
{
  // -1 mod 3 is 2 (std::fmod and % give -1).
  const double negative_dividend = -1.0;
  const int negative_index = -1;
  const double divisor = 3.0;
  const int size = 3;
  const double expected = 2.0;
  const int expected_index = 2;

  const double actual = positive_mod(negative_dividend, divisor);
  const int actual_index = positive_mod(negative_index, size);

  EXPECT_DOUBLE_EQ(actual, expected);
  EXPECT_EQ(actual_index, expected_index);
}

TEST(Geometry, NormalizeAngleMapsPiToMinusPi)
{
  // mod(pi + pi, 2 pi) - pi = 0 - pi.
  const double angle = pi;
  const double expected = -pi;

  const double actual = normalize_angle(angle);

  EXPECT_DOUBLE_EQ(actual, expected);
}

TEST(Geometry, NormalizeAngleWrapsAngleLargerThanPi)
{
  // mod(1.5 pi + pi, 2 pi) - pi = 0.5 pi - pi.
  const double angle = 1.5 * pi;
  const double expected = -0.5 * pi;

  const double actual = normalize_angle(angle);

  EXPECT_NEAR(actual, expected, 1e-12);
}

TEST(Geometry, LineAaOfSinglePointReturnsThePoint)
{
  const int row = 2;
  const int col = 3;
  const std::vector<int> expected_rr{2};
  const std::vector<int> expected_cc{3};

  const LinePixels actual = draw_line_aa(row, col, row, col);

  EXPECT_EQ(actual.rr, expected_rr);
  EXPECT_EQ(actual.cc, expected_cc);
}

TEST(Geometry, LineAaOfHorizontalLineHasNoAntiAliasedPixels)
{
  const int row = 0;
  const int start_col = 0;
  const int end_col = 3;
  const std::vector<int> expected_rr{0, 0, 0, 0};
  const std::vector<int> expected_cc{0, 1, 2, 3};

  const LinePixels actual = draw_line_aa(row, start_col, row, end_col);

  EXPECT_EQ(actual.rr, expected_rr);
  EXPECT_EQ(actual.cc, expected_cc);
}

TEST(Geometry, LineAaOfDiagonalLineAddsNeighborPixels)
{
  // Traced by hand with the skimage algorithm: each diagonal step adds the pixel below and the
  // pixel to the right of the current one before moving.
  const int start = 0;
  const int end = 2;
  const std::vector<int> expected_rr{0, 1, 0, 1, 2, 1, 2};
  const std::vector<int> expected_cc{0, 0, 1, 1, 1, 2, 2};

  const LinePixels actual = draw_line_aa(start, start, end, end);

  EXPECT_EQ(actual.rr, expected_rr);
  EXPECT_EQ(actual.cc, expected_cc);
}

TEST(Geometry, CalculateAngleOfPerpendicularSlopesIsHalfPi)
{
  // Slopes 1 (rising) and -1 (falling): 1 + m1 * m2 == 0.
  const Point2d corner{1.0, 1.0};
  const Point2d after_corner{2.0, 0.0};
  const double expected = pi / 2.0;

  const double actual = calculate_angle(rising_line_start, corner, after_corner);

  EXPECT_DOUBLE_EQ(actual, expected);
}

TEST(Geometry, CalculateAngleWithVerticalLineIsZero)
{
  const Point2d start{0.0, 0.0};
  const Point2d vertically_above{0.0, 1.0};
  const Point2d next{1.0, 2.0};
  const double expected = 0.0;

  const double actual = calculate_angle(start, vertically_above, next);

  EXPECT_DOUBLE_EQ(actual, expected);
}

TEST(Geometry, CalculateIntersectionOfCrossingLines)
{
  const Point2d expected{1.0, 1.0};

  const auto actual = calculate_intersection(
    rising_line_start, rising_line_end, falling_line_start, falling_line_end);

  ASSERT_TRUE(actual.has_value());
  EXPECT_DOUBLE_EQ(actual->x, expected.x);
  EXPECT_DOUBLE_EQ(actual->y, expected.y);
}

TEST(Geometry, CalculateIntersectionOfParallelLinesIsNullopt)
{
  // y = x + 1 is parallel to the rising line.
  const Point2d parallel_line_start{0.0, 1.0};
  const Point2d parallel_line_end{1.0, 2.0};

  const auto actual = calculate_intersection(
    rising_line_start, rising_line_end, parallel_line_start, parallel_line_end);

  EXPECT_FALSE(actual.has_value());
}

TEST(Geometry, CalculateIntersectionWithVerticalLineIsNullopt)
{
  const Point2d vertical_line_start{0.0, 0.0};
  const Point2d vertical_line_end{0.0, 1.0};

  const auto actual = calculate_intersection(
    vertical_line_start, vertical_line_end, falling_line_start, falling_line_end);

  EXPECT_FALSE(actual.has_value());
}

}  // namespace
}  // namespace multi_purpose_mpc_ros

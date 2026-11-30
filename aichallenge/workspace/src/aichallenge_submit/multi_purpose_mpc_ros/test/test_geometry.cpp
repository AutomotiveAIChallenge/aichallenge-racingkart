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

TEST(Geometry, PythonModReturnsValueWithSignOfDivisor)
{
  // numpy.mod(-1, 3) == 2 and numpy.mod(1, -3) == -2.
  const double negative_dividend = -1.0;
  const double positive_dividend = 1.0;
  const double positive_divisor = 3.0;
  const double negative_divisor = -3.0;
  const double expected_with_positive_divisor = 2.0;
  const double expected_with_negative_divisor = -2.0;

  const double actual_with_positive_divisor = python_mod(negative_dividend, positive_divisor);
  const double actual_with_negative_divisor = python_mod(positive_dividend, negative_divisor);

  EXPECT_DOUBLE_EQ(actual_with_positive_divisor, expected_with_positive_divisor);
  EXPECT_DOUBLE_EQ(actual_with_negative_divisor, expected_with_negative_divisor);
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

TEST(Geometry, NumpySumOfFewValuesIsSequentialSum)
{
  const std::vector<double> values{0.5, 0.25, 0.25};
  const double expected = 1.0;

  const double actual = numpy_sum(values.data(), values.size());

  EXPECT_DOUBLE_EQ(actual, expected);
}

TEST(Geometry, NumpySumOfEightValuesUsesPairwiseOrder)
{
  // Pairwise: ((1e16 + 1) + (1 + 1)) + ((1 + 1) + (1 + 1)) = (1e16 + 2) + 4 = 1e16 + 6.
  // A sequential sum would give 1e16 because each 1e16 + 1 rounds back to 1e16.
  const std::vector<double> large_value_and_ones{1e16, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  const double expected = 1e16 + 6.0;

  const double actual = numpy_sum(large_value_and_ones.data(), large_value_and_ones.size());

  EXPECT_DOUBLE_EQ(actual, expected);
}

}  // namespace
}  // namespace multi_purpose_mpc_ros

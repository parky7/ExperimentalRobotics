#include <cmath>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "face_fit.hpp"

namespace
{
// Points across a face of the given width whose centre is `distance` ahead, turned so that `yaw` points into it.
std::vector<perception::FacePoint> face(double distance, double yaw, double width, double noise, unsigned seed)
{
  std::mt19937 rng(seed);
  std::normal_distribution<double> jitter(0.0, noise);
  std::vector<perception::FacePoint> points;
  for (int i = 0; i <= 100; ++i) {
    const double along = width * (i / 100.0 - 0.5);  // Along the face, to the left.
    points.push_back({distance - along * std::sin(yaw) + jitter(rng), along * std::cos(yaw)});
  }
  return points;
}
}  // namespace

TEST(FaceFit, SquareFace)
{
  const auto fit = perception::fitFace(face(1.0, 0.0, 0.4, 0.0, 1));
  ASSERT_TRUE(fit.valid);
  EXPECT_NEAR(fit.yaw, 0.0, 1e-9);
}

TEST(FaceFit, TurnedFaceWithNoise)
{
  for (double yaw : {-0.5, -0.2, 0.15, 0.4}) {
    const auto fit = perception::fitFace(face(0.8, yaw, 0.35, 0.005, 2));
    ASSERT_TRUE(fit.valid);
    EXPECT_NEAR(fit.yaw, yaw, 0.03) << "yaw " << yaw;
    EXPECT_LT(std::sqrt(fit.yaw_variance), 0.03);
  }
}

TEST(FaceFit, IgnoresBackgroundAtTheEdges)
{
  auto points = face(0.7, 0.2, 0.4, 0.003, 3);
  for (int i = 0; i < 15; ++i) {
    points.push_back({2.5, 0.2 + 0.001 * i});  // Wall behind the box.
  }
  const auto fit = perception::fitFace(points);
  ASSERT_TRUE(fit.valid);
  EXPECT_NEAR(fit.yaw, 0.2, 0.03);
  EXPECT_LE(fit.inliers, 101u);
}

TEST(FaceFit, IgnoresAFramePostJustBehindTheFace)
{
  auto points = face(0.6, -0.1, 0.4, 0.003, 6);
  for (int i = 0; i < 25; ++i) {
    points.push_back({0.72 + 0.001 * i, -0.22 - 0.002 * i});
  }
  const auto fit = perception::fitFace(points);
  ASSERT_TRUE(fit.valid);
  EXPECT_NEAR(fit.yaw, -0.1, 0.03);
}

TEST(FaceFit, RejectsTooFewOrTooNarrow)
{
  EXPECT_FALSE(perception::fitFace(face(1.0, 0.0, 0.4, 0.0, 4), 0.03, 200).valid);
  EXPECT_FALSE(perception::fitFace(face(1.0, 0.0, 0.05, 0.0, 5)).valid);
  EXPECT_FALSE(perception::fitFace({}).valid);
}

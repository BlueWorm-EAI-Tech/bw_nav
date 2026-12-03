#include <gtest/gtest.h>
#include <limits>
#include <pcl/point_types.h>
#include "published_cloud.hpp"

namespace
{
using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;

Point point(float x, float y, float z, float intensity = 17.f)
{
    Point p;
    p.x = x; p.y = y; p.z = z; p.intensity = intensity;
    return p;
}

TEST(PublishedCloud, IncludesBoundariesAndPreservesInput)
{
    Cloud input;
    for (float z : {-0.601f, -0.6f, 0.f, 2.5f, 2.501f})
        input.push_back(point(1.f, 2.f, z));
    const fast_lio::PublishedHeightFilter filter{true, -0.6, 2.5};
    auto out = fast_lio::makePublishedCloud(input, Eigen::Affine3d::Identity(), filter);
    ASSERT_EQ(out->size(), 3u);
    EXPECT_FLOAT_EQ((*out)[0].z, -0.6f);
    EXPECT_FLOAT_EQ((*out)[2].z, 2.5f);
    EXPECT_FLOAT_EQ((*out)[1].intensity, 17.f);
    EXPECT_EQ(out->width, 3u);
    EXPECT_EQ(out->height, 1u);
    EXPECT_EQ(input.size(), 5u);
    EXPECT_FLOAT_EQ(input[0].z, -0.601f);
}

TEST(PublishedCloud, FiltersAfterExtrinsicAndBeforeWorldTransform)
{
    Cloud input;
    input.push_back(point(0.f, 0.f, 2.4f));  // body Z=2.6: reject
    input.push_back(point(0.f, 0.f, -0.7f)); // body Z=-0.5: retain
    Eigen::Affine3d extrinsic = Eigen::Affine3d::Identity();
    extrinsic.translation().z() = 0.2;
    Eigen::Affine3d world = Eigen::Affine3d::Identity();
    world.translation().z() = 10.;
    const fast_lio::PublishedHeightFilter filter{true, -0.6, 2.5};
    auto body_out = fast_lio::makePublishedCloud(input, extrinsic, filter);
    auto world_out = fast_lio::makePublishedCloud(input, extrinsic, filter, world);
    ASSERT_EQ(body_out->size(), 1u);
    ASSERT_EQ(world_out->size(), 1u);
    EXPECT_NEAR((*body_out)[0].z, -0.5f, 1e-6);
    EXPECT_NEAR((*world_out)[0].z, 9.5f, 1e-6);
}

TEST(PublishedCloud, BodyAndWorldOutputsSelectSamePointsWhenTilted)
{
    Cloud input;
    input.push_back(point(10.f, 0.f, 2.f, 10.f));
    input.push_back(point(0.f, 0.f, 3.f, 20.f));
    Eigen::Affine3d world = Eigen::Affine3d::Identity();
    world.linear() = Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitY()).toRotationMatrix();
    const fast_lio::PublishedHeightFilter filter{true, -0.6, 2.5};
    auto body_out = fast_lio::makePublishedCloud(input, Eigen::Affine3d::Identity(), filter);
    auto world_out = fast_lio::makePublishedCloud(input, Eigen::Affine3d::Identity(), filter, world);
    ASSERT_EQ(body_out->size(), 1u);
    ASSERT_EQ(world_out->size(), 1u);
    EXPECT_FLOAT_EQ((*world_out)[0].intensity, 10.f);
    // World Z may be outside the body window when the robot is tilted.
    EXPECT_LT((*world_out)[0].z, -0.6f);
}

TEST(PublishedCloud, DisabledFilterKeepsFullHeightAndRejectsInvalidCoordinates)
{
    Cloud input;
    input.push_back(point(0.f, 0.f, -3.f));
    input.push_back(point(0.f, 0.f, 13.f));
    input.push_back(point(0.f, 0.f, std::numeric_limits<float>::quiet_NaN()));
    auto out = fast_lio::makePublishedCloud(input, Eigen::Affine3d::Identity(), {});
    ASSERT_EQ(out->size(), 2u);
    EXPECT_FLOAT_EQ((*out)[0].z, -3.f);
    EXPECT_FLOAT_EQ((*out)[1].z, 13.f);
}

TEST(PublishedCloud, EmptySelectionIsAnUnorganizedEmptyCloud)
{
    Cloud input;
    input.push_back(point(0.f, 0.f, 13.f));
    auto out = fast_lio::makePublishedCloud(input, Eigen::Affine3d::Identity(), {true, -0.6, 2.5});
    EXPECT_TRUE(out->empty());
    EXPECT_EQ(out->width, 0u);
    EXPECT_EQ(out->height, 0u);
}

TEST(PublishedCloud, SelfFilterIncludesAllSixBoxFacesAndKeepsOutsidePoints)
{
    fast_lio::PublishedSelfFilter self;
    self.enabled = true;
    Cloud input;
    input.push_back(point(0.f, 0.f, 0.f));
    input.push_back(point(-0.50f, 0.f, 0.f));
    input.push_back(point(0.17f, 0.f, 0.f));
    input.push_back(point(0.f, -0.35f, 0.f));
    input.push_back(point(0.f, 0.35f, 0.f));
    input.push_back(point(0.f, 0.f, -0.25f));
    input.push_back(point(0.f, 0.f, 0.25f));
    input.push_back(point(-0.501f, 0.f, 0.f, 1.f));
    input.push_back(point(0.171f, 0.f, 0.f, 2.f));
    input.push_back(point(0.f, -0.351f, 0.f, 3.f));
    input.push_back(point(0.f, 0.351f, 0.f, 4.f));
    input.push_back(point(0.f, 0.f, -0.251f, 5.f));
    input.push_back(point(0.f, 0.f, 0.251f, 6.f));
    auto out = fast_lio::makePublishedCloud(
        input, Eigen::Affine3d::Identity(), {}, Eigen::Affine3d::Identity(), self);
    ASSERT_EQ(out->size(), 6u);
    for (std::size_t i = 0; i < out->size(); ++i)
        EXPECT_FLOAT_EQ((*out)[i].intensity, static_cast<float>(i + 1));
    EXPECT_EQ(input.size(), 13u);
}

TEST(PublishedCloud, SelfFilterUsesBodyCoordinatesWithExtrinsicsAndMovingWorldPose)
{
    fast_lio::PublishedSelfFilter self;
    self.enabled = true;
    Cloud input;
    input.push_back(point(-0.6f, 0.f, 0.1f, 1.f)); // body x=-0.4: self
    input.push_back(point(1.f, 0.f, 0.1f, 2.f));   // body x=1.2: environment
    Eigen::Affine3d extrinsic = Eigen::Affine3d::Identity();
    extrinsic.translation().x() = 0.2;
    Eigen::Affine3d world = Eigen::Affine3d::Identity();
    world.linear() = Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    world.translation() = Eigen::Vector3d(10., 20., 0.);
    auto body_out = fast_lio::makePublishedCloud(
        input, extrinsic, {true, -0.6, 2.5}, Eigen::Affine3d::Identity(), self);
    auto world_out = fast_lio::makePublishedCloud(
        input, extrinsic, {true, -0.6, 2.5}, world, self);
    ASSERT_EQ(body_out->size(), 1u);
    ASSERT_EQ(world_out->size(), 1u);
    EXPECT_FLOAT_EQ((*body_out)[0].intensity, 2.f);
    EXPECT_FLOAT_EQ((*world_out)[0].intensity, 2.f);
    EXPECT_NEAR((*body_out)[0].x, 1.2f, 1e-6);
}

TEST(PublishedCloud, SelfFilterDoesNotRemoveOverheadAndCanBeDisabled)
{
    Cloud input;
    input.push_back(point(0.f, 0.f, 0.1f));
    input.push_back(point(0.f, 0.f, 1.f));
    fast_lio::PublishedSelfFilter self;
    self.enabled = true;
    auto out = fast_lio::makePublishedCloud(
        input, Eigen::Affine3d::Identity(), {}, Eigen::Affine3d::Identity(), self);
    ASSERT_EQ(out->size(), 1u);
    EXPECT_FLOAT_EQ((*out)[0].z, 1.f);
    self.enabled = false;
    out = fast_lio::makePublishedCloud(
        input, Eigen::Affine3d::Identity(), {}, Eigen::Affine3d::Identity(), self);
    EXPECT_EQ(out->size(), 2u);
}

TEST(PublishedCloud, SelfFilterRejectsInvalidBounds)
{
    fast_lio::PublishedSelfFilter self;
    EXPECT_NO_THROW(fast_lio::validatePublishedSelfFilter(self));
    self.min_x = self.max_x;
    EXPECT_THROW(fast_lio::validatePublishedSelfFilter(self), std::invalid_argument);
    self = {};
    self.max_z = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(fast_lio::validatePublishedSelfFilter(self), std::invalid_argument);
}

TEST(EstimatorCloud, SelfFilterPreservesLidarCoordinatesPointTimesAndFullHeight)
{
    using TimedPoint = pcl::PointXYZINormal;
    pcl::PointCloud<TimedPoint> input;
    for (const auto& xyz : {Eigen::Vector3f(-0.6f, 0.f, 0.1f),
                           Eigen::Vector3f(1.f, 0.f, 0.1f),
                           Eigen::Vector3f(0.f, 0.f, 13.f)}) {
        TimedPoint p;
        p.x = xyz.x(); p.y = xyz.y(); p.z = xyz.z();
        p.intensity = 17.f;
        p.curvature = 12.5f + input.size();
        input.push_back(p);
    }
    Eigen::Affine3d extrinsic = Eigen::Affine3d::Identity();
    extrinsic.translation().x() = 0.2;
    fast_lio::PublishedSelfFilter self;
    self.enabled = true;
    EXPECT_EQ(fast_lio::removeRobotReturns(input, extrinsic, self), 1u);
    ASSERT_EQ(input.size(), 2u);
    EXPECT_FLOAT_EQ(input[0].x, 1.f);  // not transformed to body x=1.2
    EXPECT_FLOAT_EQ(input[0].curvature, 13.5f);
    EXPECT_FLOAT_EQ(input[0].intensity, 17.f);
    EXPECT_FLOAT_EQ(input[1].z, 13.f);  // no height crop in the estimator
    EXPECT_FLOAT_EQ(input[1].curvature, 14.5f);
    EXPECT_EQ(fast_lio::removeRobotReturns(input, extrinsic, self), 0u);
}

TEST(EstimatorCloud, DisabledSelfFilterPreservesInputAndEmptySelectionIsSafe)
{
    Cloud input;
    input.push_back(point(0.f, 0.f, 0.f));
    EXPECT_EQ(fast_lio::removeRobotReturns(input, Eigen::Affine3d::Identity(), {}), 0u);
    ASSERT_EQ(input.size(), 1u);
    fast_lio::PublishedSelfFilter self;
    self.enabled = true;
    EXPECT_EQ(fast_lio::removeRobotReturns(input, Eigen::Affine3d::Identity(), self), 1u);
    EXPECT_TRUE(input.empty());
    EXPECT_EQ(fast_lio::removeRobotReturns(input, Eigen::Affine3d::Identity(), self), 0u);
}
}  // namespace

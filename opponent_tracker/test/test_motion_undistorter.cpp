#include <gtest/gtest.h>
#include <limits>
#include "motionUndistorter.hpp"

namespace {
using Result = MotionUndistorter::Result;
using Eigen::Isometry3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
constexpr int64_t start = 1797518344488123456LL;
constexpr int64_t ms = 1000000;

TEST(MotionUndistorter, AlignsStaticTargetDuringTranslationAndRotation) {
    MotionUndistorter motion(1.0, 0.15);
    // 模拟一帧内的三维旋转、平移。静止物体在各采集时刻的 body 坐标不同。
    const auto pose = [](double t) {
        Isometry3d transform(Eigen::AngleAxisd(0.6 * t, Vector3d(1, 2, 3).normalized()));
        transform.translation() = Vector3d(3 + t, 1 - t, 0.5 * t);
        return transform;
    };
    for (int i : {0, 1}) {
        const auto sample = pose(i);
        ASSERT_TRUE(motion.addPose(start + i * 100 * ms, sample.translation(), Quaterniond(sample.linear())));
    }
    const Vector3d target(2, 4, 0.8);
    MotionUndistorter::TimedCloud input;
    for (int offset : {40, 100, 10, 65}) {
        pcl::PointXYZINormal point;
        point.curvature = offset;
        point.intensity = 2 * offset;
        point.getVector3fMap() = (pose(offset / 100.0).inverse() * target).cast<float>();
        input.push_back(point);
    }
    Isometry3d anchor(Eigen::AngleAxisd(-0.8, Vector3d::UnitZ()));
    anchor.translation() = Vector3d(0.3, -0.5, 0.8);
    CloudT output;
    ASSERT_EQ(motion.transform(input, start + 100 * ms, anchor, output), Result::Ok);
    ASSERT_EQ(input.size(), output.size());
    const Vector3d expected = anchor * (pose(1).inverse() * target);
    for (size_t i = 0; i < output.size(); ++i) {
        EXPECT_LT((output[i].getVector3fMap().cast<double>() - expected).norm(), 1e-6);
        EXPECT_EQ(output[i].intensity, input[i].intensity);
    }
}

TEST(MotionUndistorter, UsesAdjacentPosesAndInterpolatesFrameEnd) {
    MotionUndistorter motion(1.0, 0.15);
    for (int i : {0, 1, 2}) {
        motion.addPose(start + i * 60 * ms, {i == 1 ? 1.0 : 0.0, 0, 0}, Quaterniond::Identity());
    }
    MotionUndistorter::TimedCloud input(3, 1);
    input[0].curvature = 0;
    input[1].curvature = 60;
    input[2].curvature = 90;
    CloudT output;
    ASSERT_EQ(motion.transform(input, start + 90 * ms, Isometry3d::Identity(), output), Result::Ok);
    EXPECT_FLOAT_EQ(output[0].x, -0.5f);
    EXPECT_FLOAT_EQ(output[1].x, 0.5f);
    EXPECT_FLOAT_EQ(output[2].x, 0.0f);
}

TEST(MotionUndistorter, RejectsInvalidTimesAndMissingPosesThenRecovers) {
    MotionUndistorter motion(1.0, 0.15);
    const auto add = [&](int offset) {
        return motion.addPose(start + offset * ms, Vector3d::Zero(), Quaterniond::Identity());
    };
    MotionUndistorter::TimedCloud input(2, 1);
    CloudT output;
    const auto run = [&](int offset) {
        return motion.transform(input, start + offset * ms, Isometry3d::Identity(), output);
    };
    EXPECT_FALSE(motion.addPose(start, Vector3d::Zero(), {0, 0, 0, 0}));
    ASSERT_TRUE(add(0));
    EXPECT_FALSE(motion.hasReached(start + 100 * ms));
    input[1].curvature = 100;
    EXPECT_EQ(run(100), Result::MissingPose);
    ASSERT_TRUE(add(200));
    EXPECT_EQ(run(200), Result::MissingPose);  // 中间丢了一帧里程计
    ASSERT_TRUE(add(300));
    EXPECT_EQ(run(300), Result::Ok);
    for (float value : {0.f, -1.f, std::numeric_limits<float>::quiet_NaN()}) {
        input[1].curvature = value;
        EXPECT_EQ(run(300), Result::InvalidPointTime);
    }
    input[1].curvature = 100;
    ASSERT_TRUE(add(1400));
    EXPECT_EQ(run(300), Result::MissingPose);  // 超出缓存
    ASSERT_TRUE(add(100));
    EXPECT_FALSE(motion.hasReached(start + 300 * ms));  // 回放时间回退
    ASSERT_TRUE(add(250));
    EXPECT_EQ(run(250), Result::Ok);  // 恰好达到允许的 150 ms 间隔
}
}  // namespace

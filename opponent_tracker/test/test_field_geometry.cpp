#include <gtest/gtest.h>
#include "geometry/fieldGeometry.hpp"

namespace {
FieldGeometry makeGeometry(GeometryConfig config = GeometryConfig{true}) {
    return FieldGeometry(config, {-5.5,-5.5,5.5,5.5}, {-3,-3,3,3});
}

CloudT wall(float span, float shift, float slope, bool along_x = true) {
    CloudT cloud;
    for (int i = 0; i <= 40; ++i) {
        const float u = (i - 20) * span / 40;
        const float v = -1.5f + shift + slope*u;
        for (int j = 0; j < 7; ++j) {
            cloud.emplace_back(along_x ? u : v, along_x ? v : u, 0.55f + 0.04f*j, 1.f);
        }
    }
    return cloud;
}

TEST(FieldGeometry, FitsShiftedWallButKeepsAdjacentAndOutOfExtentPoints) {
    auto current = wall(2.4, 0.43, 0.08);
    current.emplace_back(0.f, -1.15f, 0.70f, 2.f); // 离墙 8 cm
    current.emplace_back(0.f, -1.07f, 1.12f, 3.f); // 在墙上方
    current.emplace_back(1.9f, -0.918f, 0.67f, 4.f); // 仅在延长线上
    CloudT roi = current, removed;
    auto stats = makeGeometry().filter(current, roi, &removed);
    ASSERT_EQ(stats.walls, 1);
    EXPECT_NEAR(stats.max_wall_shift, 0.43, 0.01);
    EXPECT_NEAR(stats.max_yaw_deg, 4.57, 0.05);
    EXPECT_EQ(removed.size(), stats.wall_points);
    ASSERT_EQ(roi.size(), 3u);
    EXPECT_EQ(roi[0].intensity, 2.f);
    EXPECT_FLOAT_EQ(roi[0].y, -1.15f);
    EXPECT_EQ(roi[1].intensity, 3.f);
    EXPECT_EQ(roi[2].intensity, 4.f);
}

TEST(FieldGeometry, RejectsShortCarEdgeAndDisconnectedPatches) {
    auto current = wall(0.7, -0.4, 0.03, false);
    auto roi = current;
    EXPECT_EQ(makeGeometry().filter(current, roi).walls, 0);
    EXPECT_EQ(roi.size(), current.size());
    current = wall(2.4, -0.4, 0.03, false);
    current.erase(std::remove_if(current.begin(), current.end(), [](const auto& p) {
        return std::abs(p.y) < 0.40;
    }), current.end());
    roi = current;
    EXPECT_EQ(makeGeometry().filter(current, roi).walls, 0);
    EXPECT_EQ(roi.size(), current.size());
}

TEST(FieldGeometry, RejectsLineWithoutVerticalSupportAndExcessRotation) {
    auto current = wall(2.4, 0.35, 0.0);
    for (auto& p : current) p.z = 0.71f;
    auto roi = current;
    makeGeometry().filter(current, roi);
    EXPECT_EQ(roi.size(), current.size());
    current = wall(2.4, 0.35, 0.30);
    roi = current;
    EXPECT_EQ(makeGeometry().filter(current, roi).walls, 0);
}

TEST(FieldGeometry, UsesRegisteredBoundaryForFloorAndPreservesTarget) {
    auto current = wall(2.4, 0.45, 0.0);
    CloudT roi;
    // 真实 L2 边界位于 y=-1.05，原先验会把这里的 L1 点当成 L2。
    for (int x = -10; x <= 10; ++x) {
        for (int y = 0; y <= 10; ++y) {
            roi.emplace_back(0.1f*x, -1.16f - 0.07f*y, 0.47f + 0.002f*x, 1.f);
        }
    }
    roi.emplace_back(0.f, -1.33f, 0.62f, 2.f);
    current += roi;
    auto stats = makeGeometry().filter(current, roi);
    EXPECT_EQ(stats.floors, 1);
    EXPECT_EQ(stats.floor_points, 231u);
    ASSERT_EQ(roi.size(), 1u);
    EXPECT_EQ(roi.front().intensity, 2.f);
}

TEST(FieldGeometry, GroundAndL2UseIndependentFitsAndKeepElevatedPoints) {
    CloudT current, roi;
    // 地面与 L2 有不同高差，平面上方 8 cm 的两个目标点应留下。
    for (float center : {4.0f, 0.0f}) {
        const float z = center > 0 ? 0.12f : 0.84f;
        for (int x = -8; x <= 8; ++x)
            for (int y = -5; y <= 5; ++y)
                current.emplace_back(center + 0.1f*x, 0.1f*y, z, 1.f);
        roi.emplace_back(center, 0.f, z, 1.f);
        roi.emplace_back(center, 0.f, z + 0.08f, 2.f);
    }
    current += roi;
    const auto stats = makeGeometry().filter(current, roi);
    EXPECT_EQ(stats.floors, 2);
    EXPECT_EQ(stats.floor_points, 2u);
    ASSERT_EQ(roi.size(), 2u);
    for (const auto& p : roi) EXPECT_EQ(p.intensity, 2.f);
}

TEST(FieldGeometry, RejectsSteepRampAndTinyRoof) {
    for (float step : {0.02f,0.10f}) {
        CloudT current;
        for (int x = -8; x <= 8; ++x)
            for (int y = -5; y <= 5; ++y)
                current.emplace_back(step*x, 2.22f + step*y, 0.60f + (step < 0.05f ? 0.f : step*x*0.2f), 1.f);
        auto roi = current;
        makeGeometry().filter(current, roi);
        EXPECT_EQ(current.size(), roi.size());
    }
}

TEST(FieldGeometry, NoCorrectionOnLostSupportOrWhenDisabled) {
    auto full = wall(2.3, -0.3, -0.07, false);
    CloudT roi = full, removed;
    auto geometry = makeGeometry();
    geometry.filter(full, roi, &removed);
    EXPECT_EQ(removed.size(), full.size());
    roi = full;
    geometry.filter(CloudT{}, roi, &removed);
    EXPECT_EQ(roi.size(), full.size());
    EXPECT_TRUE(removed.empty());
    makeGeometry(GeometryConfig{}).filter(full, roi, &removed);
    EXPECT_EQ(roi.size(), full.size());
    EXPECT_TRUE(removed.empty());
}

TEST(FieldGeometry, RejectsInvalidConfig) {
    GeometryConfig config{true};
    config.wall_tolerance = 0;
    EXPECT_THROW(makeGeometry(config), std::invalid_argument);
    config = GeometryConfig{true};
    config.max_tilt_deg = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(makeGeometry(config), std::invalid_argument);
}
} // namespace

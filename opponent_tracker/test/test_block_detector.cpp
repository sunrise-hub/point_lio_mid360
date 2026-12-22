#include <gtest/gtest.h>
#include "blockDetector.hpp"
#include "fieldRegions.hpp"

namespace {
const Rect blue(-1.8f, -4, -0.8f, -3);
const Rect red(-1.8f, 3, -0.8f, 4);

CloudT surface(const Rect& zone, int cells) {
    CloudT points;
    for (int i = 0; i < cells; ++i) {
        points.push_back(pcl::PointXYZI(zone.min_x + (i % 10 + 0.5f) * 0.1f,
                                       zone.min_y + (i / 10 + 0.5f) * 0.1f, 0.60f, 0));
    }
    return points;
}

TEST(BlockDetector, RequiresDistinctVisibleCellsInOurZoneAndResetsEachFrame) {
    for (const auto& zone : {blue, red}) {
        BlockDetector detector(zone, 0.6, {});
        auto points = surface(zone, 59);
        const auto repeated = points.front();
        for (int i = 0; i < 100; ++i) points.push_back(repeated);
        points += surface(zone.min_y < 0 ? red : blue, 100);
        points.push_back(pcl::PointXYZI(zone.max_x, zone.max_y, 0.64f, 0));
        points.push_back(pcl::PointXYZI(zone.max_x, zone.max_y, 0.56f, 0));
        points.push_back(pcl::PointXYZI(zone.max_x, zone.max_y, NAN, 0));
        EXPECT_EQ(detector.detect(points, {}).state, BlockState::UNKNOWN);
        points.push_back(pcl::PointXYZI(zone.max_x, zone.max_y, 0.63f, 0));
        const auto empty = detector.detect(points, {});
        EXPECT_EQ(empty.state, BlockState::EMPTY);
        EXPECT_TRUE(empty.positions.empty());
        const auto unknown = detector.detect({}, {});
        EXPECT_EQ(unknown.state, BlockState::UNKNOWN);
        EXPECT_TRUE(unknown.positions.empty());
    }
}

TEST(BlockDetector, DebugCountsEntireSurfaceWithoutChangingDecision) {
    BlockDetector detector(blue, 0.6, {});
    SurfaceCoverage coverage;
    for (int cells : {87, 100, 59, 60, 0}) {
        auto points = surface(blue, cells);
        points += surface(blue, cells);
        points += surface(red, 100);
        for (int count : {0, 1}) {
            const std::vector<Cluster> clusters(count);
            const auto normal = detector.detect(points, clusters);
            const auto result = detector.detect(points, clusters, &coverage);
            EXPECT_EQ(result.state, normal.state);
            EXPECT_EQ(result.positions.size(), normal.positions.size());
            EXPECT_EQ(coverage.visible, cells);
            EXPECT_EQ(coverage.total, 100);
            EXPECT_DOUBLE_EQ(coverage.ratio(), cells / 100.0);
            EXPECT_DOUBLE_EQ(coverage.threshold, 0.60);
        }
    }
}

TEST(BlockDetector, ReportsObservedMeansEvenWhenSurfaceIsVisible) {
    BlockDetector detector(blue, 0.6, {});
    std::vector<Cluster> clusters(2);
    clusters[0].mean_x = -1.55f;
    clusters[0].mean_y = -3.50f;
    clusters[1].mean_x = -1.10f;
    clusters[1].mean_y = -3.65f;
    const auto result = detector.detect(surface(blue, 100), clusters);
    EXPECT_EQ(result.state, BlockState::OCCUPIED);
    ASSERT_EQ(result.positions.size(), 2u);
    for (int i = 0; i < 2; ++i) {
        EXPECT_FLOAT_EQ(result.positions[i].x, clusters[i].mean_x);
        EXPECT_FLOAT_EQ(result.positions[i].y, clusters[i].mean_y);
    }
    EXPECT_TRUE(detector.detect({}, {}).positions.empty());
}

TEST(BlockDetector, UsesRawSurfaceAndFiltersLowResidualsBeforeClustering) {
    FieldConfig config;
    config.bounds = Rect(-5.5f, -5.5f, 5.5f, 5.5f);
    config.z_max = 2;
    config.transfer_red = red;
    config.transfer_blue = blue;
    config.transfer_surface_z = 0.6;
    FieldRegions field(config, false);
    BlockDetector detector(field.ownTransfer(), field.transferSurfaceZ(), {});
    auto frame = std::make_shared<CloudT>(surface(blue, 100));
    cloudExtraction extractor(frame, 0.02);
    const ClusterConfig blocks{0.04, 4, 3};
    const ClusterConfig vehicles{0.04, 5, 3};
    for (int i = 0; i < 12; ++i) {
        frame->push_back(pcl::PointXYZI(-1.55f + (i / 4) * 0.04f, -3.55f, 0.64f, 0));
    }
    const auto residuals = extractor.bgDiff(frame);
    ASSERT_EQ(residuals->size(), 12u);
    const auto low = field.roiProcess(*residuals, detector.minPointZ());
    EXPECT_TRUE(low.transfer->empty());
    EXPECT_TRUE(low.vehicles->empty());
    EXPECT_EQ(detector.detect(*frame, {}).state, BlockState::EMPTY);
    EXPECT_EQ(detector.detect(*residuals, {}).state, BlockState::UNKNOWN);
    // 同一平面投影含堆叠块的高点，保留一个簇。恰好达到最低高度的点也要参与。
    for (int i = 0; i < 12; ++i) {
        frame->push_back(pcl::PointXYZI(-1.55f + (i / 4) * 0.04f, -3.55f, i % 2 ? 1.30f : 0.65f, 0));
    }
    const auto roi = field.roiProcess(*extractor.bgDiff(frame), detector.minPointZ());
    ASSERT_EQ(roi.transfer->size(), 12u);
    EXPECT_TRUE(roi.vehicles->empty());
    EXPECT_TRUE(extractor.clustering(roi.transfer, blue, vehicles).empty());
    const auto candidates = extractor.clustering(roi.transfer, blue, blocks);
    const auto result = detector.detect(*frame, candidates);
    EXPECT_EQ(result.state, BlockState::OCCUPIED);
    ASSERT_EQ(result.positions.size(), 1u);
    EXPECT_NEAR(result.positions.front().x, -1.51, 1e-5);
}

TEST(BlockDetector, RejectsInvalidGridAndThresholds) {
    EXPECT_THROW(BlockDetector(blue, 0.6, {0.02, 0.03, 0.10, 0.60}), std::invalid_argument);
    EXPECT_THROW(BlockDetector(blue, 0.6, {0.05, 0.03, 0.0, 0.60}), std::invalid_argument);
    EXPECT_THROW(BlockDetector(blue, 0.6, {0.05, 0.03, 0.10, 0.0}), std::invalid_argument);
    EXPECT_THROW(BlockDetector(blue, 0.6, {0.05, 0.03, 0.10, 1.1}), std::invalid_argument);
}
}  // namespace

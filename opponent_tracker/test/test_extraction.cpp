#include <gtest/gtest.h>
#include "vehicleExtraction.hpp"
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"

namespace {
ExtractionConfig makeConfig() {
    ExtractionConfig config;
    config.voxel_size = 0.05;
    config.grid_size = 0.05;
    config.x_min = config.y_min = -5.5f;
    config.x_max = config.y_max = 5.5f;
    config.z_min = 0.1f;
    config.z_max = 3.0f;
    config.ground_red = Rect(-5.5f, 0, 5.5f, 5.5f);
    config.ground_blue = Rect(-5.5f, -5.5f, 5.5f, 0);
    config.total_l1 = Rect(-3, -3, 3, 3);
    config.exclude.fill(Rect(4.5f, 3.5f, 5.5f, 5.5f));
    return config;
}

CloudT::Ptr makeMap() {
    auto map = std::make_shared<CloudT>();
    map->push_back(pcl::PointXYZI(1, 2, 0.6f, 0));
    return map;
}

TEST(Extraction, PartitionsCurrentPointsByPriorVoxelWithoutUpdatingThePrior) {
    auto prior = std::make_shared<CloudT>();
    prior->push_back(pcl::PointXYZI(-4.02f, -5.02f, 0.0f, 1));
    vehicleExtraction extractor(prior, makeConfig(), false);
    auto frame = std::make_shared<CloudT>();
    frame->push_back(pcl::PointXYZI(-4.02f, -5.02f, 0.01f, 2));
    frame->push_back(pcl::PointXYZI(-4.02f, -5.02f, 0.20f, 3));
    frame->push_back(pcl::PointXYZI(NAN, 0, 0, 0));
    CloudT removed;
    for (int i = 0; i < 2; ++i) {
        const auto diff = extractor.bgDiff(frame, &removed);
        ASSERT_EQ(removed.size(), 1u);
        ASSERT_EQ(diff->size(), 1u);
        EXPECT_FLOAT_EQ(removed.front().intensity, 2);
        EXPECT_FLOAT_EQ(diff->front().intensity, 3);
    }
    EXPECT_EQ(extractor.bgDiff(frame)->size(), 1u);
}

TEST(Extraction, ChangingVoxelSizeDoesNotChangeClusteringGrid) {
    auto prior = std::make_shared<CloudT>();
    prior->push_back(pcl::PointXYZI(-4.08f, -5.02f, 0, 0));
    auto frame = std::make_shared<CloudT>();
    frame->push_back(pcl::PointXYZI(-4.08f, -5.02f, 0.03f, 0));
    for (int i = 0; i < 15; ++i) {
        frame->push_back(pcl::PointXYZI(-4.08f + (i / 5) * 0.05f, -5.02f, 0.2f + (i % 5) * 0.01f, 0));
    }
    auto config = makeConfig();
    for (double size : {0.05, 0.02}) {
        config.voxel_size = size;
        vehicleExtraction extractor(prior, config, false);
        const auto diff = extractor.bgDiff(frame);
        EXPECT_EQ(diff->size(), size == 0.05 ? 15u : 16u);
        const auto clusters = extractor.clustering(extractor.roiProcess(diff));
        ASSERT_EQ(clusters.size(), 1u);
        EXPECT_EQ(clusters.front().grid_count, 3);
        EXPECT_EQ(clusters.front().point_indices.size(), 15u);
    }
}

TEST(Extraction, RemovesBackgroundAndExclusionsButKeepsTransferZones) {
    vehicleExtraction extractor(makeMap(), makeConfig(), true);
    auto frame = makeMap();
    frame->header.frame_id = "map";
    frame->push_back(pcl::PointXYZI(4.5f, 3.5f, 1, 0));
    frame->push_back(pcl::PointXYZI(-5.51f, 2, 1, 0));
    frame->push_back(pcl::PointXYZI(4, 2, 0, 0));
    frame->push_back(pcl::PointXYZI(NAN, 2, 1, 0));
    for (float y : {3.5f, -3.5f}) frame->push_back(pcl::PointXYZI(-1.3f, y, 1, 0));
    const auto diff = extractor.bgDiff(frame);
    ASSERT_EQ(diff->size(), 5u);
    const auto roi = extractor.roiProcess(diff);
    ASSERT_EQ(roi->size(), 2u);
    EXPECT_EQ(roi->header.frame_id, "map");
    EXPECT_FLOAT_EQ(roi->front().y, 3.5f);
    EXPECT_FLOAT_EQ(roi->back().y, -3.5f);
}

TEST(Extraction, SwapsGroundIdsOnlyAndKeepsL1Priority) {
    for (bool red : {true, false}) {
        vehicleExtraction extractor(makeMap(), makeConfig(), red);
        std::vector<Cluster> clusters(4);
        clusters[0].mean_y = 4;
        clusters[1].mean_y = -4;
        clusters[2].mean_y = 2;
        clusters[3].mean_x = 4;
        extractor.setClusterId(clusters);
        EXPECT_EQ(clusters[0].id, red ? vehicle_ids::TR_SELF : vehicle_ids::TR_OTHER);
        EXPECT_EQ(clusters[1].id, red ? vehicle_ids::TR_OTHER : vehicle_ids::TR_SELF);
        EXPECT_EQ(clusters[2].id, vehicle_ids::BR_OTHER);
        EXPECT_EQ(clusters[3].id, -1);
    }
}

TEST(Extraction, RequiresEnoughDenseConnectedCells) {
    vehicleExtraction extractor(makeMap(), makeConfig(), true);
    auto points = std::make_shared<CloudT>();
    for (int i = 0; i < 15; ++i) {
        points->push_back(pcl::PointXYZI(4.02f + (i / 5) * 0.05f, 2, 1, 0));
    }
    auto clusters = extractor.clustering(points);
    ASSERT_EQ(clusters.size(), 1u);
    EXPECT_EQ(clusters[0].grid_count, 3);
    EXPECT_NEAR(clusters[0].mean_x, 4.07, 1e-5);
    points->points.pop_back();
    EXPECT_TRUE(extractor.clustering(points).empty());
}
}  // namespace

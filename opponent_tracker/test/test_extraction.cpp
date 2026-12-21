#include <gtest/gtest.h>
#include "fieldRegions.hpp"
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"

namespace {
ExtractionConfig makeConfig() {
    ExtractionConfig config;
    config.voxel_size = 0.05;
    config.grid_size = 0.05;
    return config;
}

FieldConfig makeFieldConfig() {
    FieldConfig config;
    config.bounds = Rect(-5.5f, -5.5f, 5.5f, 5.5f);
    config.transfer_red = Rect(-1.8f, 3, -0.8f, 4);
    config.transfer_blue = Rect(-1.8f, -4, -0.8f, -3);
    config.transfer_surface_z = 0.6f;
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
    cloudExtraction extractor(prior, makeConfig());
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
        cloudExtraction extractor(prior, config);
        FieldRegions field(makeFieldConfig(), false);
        const auto diff = extractor.bgDiff(frame);
        EXPECT_EQ(diff->size(), size == 0.05 ? 15u : 16u);
        const auto clusters = extractor.clustering(field.roiProcess(*diff).vehicles, field.bounds());
        ASSERT_EQ(clusters.size(), 1u);
        EXPECT_EQ(clusters.front().grid_count, 3);
        EXPECT_EQ(clusters.front().point_indices.size(), 15u);
    }
}

TEST(Extraction, ExcludesBothTransferZonesFromVehiclesAndKeepsOnlyOurSide) {
    cloudExtraction extractor(makeMap(), makeConfig());
    auto frame = makeMap();
    frame->header.frame_id = "map";
    frame->push_back(pcl::PointXYZI(4.5f, 3.5f, 1, 0));
    frame->push_back(pcl::PointXYZI(-5.51f, 2, 1, 0));
    frame->push_back(pcl::PointXYZI(4, 2, 0, 0));
    frame->push_back(pcl::PointXYZI(NAN, 2, 1, 0));
    for (float y : {3.5f, -3.5f}) frame->push_back(pcl::PointXYZI(-1.3f, y, 1, 0));
    const auto diff = extractor.bgDiff(frame);
    ASSERT_EQ(diff->size(), 5u);
    diff->push_back(pcl::PointXYZI(-1.3f, 3.5f, 0.60f, 0));
    diff->push_back(pcl::PointXYZI(-1.3f, -3.5f, 0.59f, 0));
    diff->push_back(pcl::PointXYZI(-1.3f, 2.99f, 1, 0));
    for (bool red : {true, false}) {
        FieldRegions field(makeFieldConfig(), red);
        const auto roi = field.roiProcess(*diff);
        ASSERT_EQ(roi.vehicles->size(), 1u);
        ASSERT_EQ(roi.transfer->size(), 1u);
        EXPECT_EQ(roi.vehicles->header.frame_id, "map");
        EXPECT_EQ(roi.transfer->header.frame_id, "map");
        EXPECT_FLOAT_EQ(roi.vehicles->front().y, 2.99f);
        EXPECT_FLOAT_EQ(roi.transfer->front().y, red ? 3.5f : -3.5f);
    }
}

TEST(Extraction, TransferClustersUseLocalIndicesAndIncludeEdgesWithoutFrameHistory) {
    cloudExtraction extractor(makeMap(), makeConfig());
    for (bool red : {true, false}) {
        FieldRegions field(makeFieldConfig(), red);
        CloudT frame;
        const auto& zone = field.ownTransfer();
        for (int i = 0; i < 15; ++i) {
            frame.push_back(pcl::PointXYZI(zone.min_x + 0.025f + (i / 5) * 0.05f, zone.min_y, 0.80f, 0));
            frame.push_back(pcl::PointXYZI(zone.max_x, zone.max_y - 0.025f - (i / 5) * 0.05f, 0.95f, 0));
        }
        const auto roi = field.roiProcess(frame);
        ASSERT_TRUE(roi.vehicles->empty());
        const auto blocks = extractor.clustering(roi.transfer, zone);
        ASSERT_EQ(blocks.size(), 2u);
        EXPECT_NEAR(blocks[0].mean_x, zone.min_x + 0.075f, 1e-5);
        EXPECT_NEAR(blocks[1].mean_x, zone.max_x, 1e-5);
        for (const auto& block : blocks) {
            EXPECT_EQ(block.id, -1);
            ASSERT_EQ(block.point_indices.size(), 15u);
            for (int i : block.point_indices) EXPECT_FLOAT_EQ(roi.transfer->at(i).z, block.z_max);
        }
        frame.clear();
        EXPECT_TRUE(extractor.clustering(field.roiProcess(frame).transfer, zone).empty());
    }
}

TEST(Extraction, SwapsGroundIdsOnlyAndKeepsL1Priority) {
    for (bool red : {true, false}) {
        FieldRegions field(makeFieldConfig(), red);
        std::vector<Cluster> clusters(4);
        clusters[0].mean_y = 4;
        clusters[1].mean_y = -4;
        clusters[2].mean_y = 2;
        clusters[3].mean_x = 4;
        field.setClusterId(clusters);
        EXPECT_EQ(clusters[0].id, red ? vehicle_ids::TR_SELF : vehicle_ids::TR_OTHER);
        EXPECT_EQ(clusters[1].id, red ? vehicle_ids::TR_OTHER : vehicle_ids::TR_SELF);
        EXPECT_EQ(clusters[2].id, vehicle_ids::BR_OTHER);
        EXPECT_EQ(clusters[3].id, -1);
    }
}

TEST(Extraction, RequiresEnoughDenseConnectedCells) {
    cloudExtraction extractor(makeMap(), makeConfig());
    auto points = std::make_shared<CloudT>();
    for (int i = 0; i < 15; ++i) {
        points->push_back(pcl::PointXYZI(4.02f + (i / 5) * 0.05f, 2, 1, 0));
    }
    auto clusters = extractor.clustering(points, makeFieldConfig().bounds);
    ASSERT_EQ(clusters.size(), 1u);
    EXPECT_EQ(clusters[0].grid_count, 3);
    EXPECT_NEAR(clusters[0].mean_x, 4.07, 1e-5);
    points->points.pop_back();
    EXPECT_TRUE(extractor.clustering(points, makeFieldConfig().bounds).empty());
}
}  // namespace

#include <gtest/gtest.h>
#include "fieldRegions.hpp"
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"

namespace {
const ClusterConfig cluster_config{0.05, 5, 3};
constexpr float block_min_z = 0.65f;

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

TEST(Extraction, TowerMarginOnlyChangesVehicleRoi) {
    const Rect tower(-1.5f, -1.5f, -1, -1);
    auto config = makeFieldConfig();
    CloudT frame;
    for (float y : {-1.53f, -1.56f, -3.2f}) frame.push_back(pcl::PointXYZI(-1.25f, y, 1, 0));
    config.exclude[0] = FieldRegions::towerExclusion(tower, 0);
    EXPECT_EQ(FieldRegions(config, false).roiProcess(frame, block_min_z).vehicles->size(), 2u);
    config.exclude[0] = FieldRegions::towerExclusion(tower, 0.05);
    FieldRegions field(config, false);
    const auto roi = field.roiProcess(frame, block_min_z);
    ASSERT_EQ(roi.vehicles->size(), 1u);
    EXPECT_FLOAT_EQ(roi.vehicles->front().y, -1.56f);
    EXPECT_EQ(roi.transfer->size(), 1u);
    EXPECT_EQ(field.vehicleIdAt(-1.25, -1.53), vehicle_ids::BR_OTHER);
    EXPECT_THROW(FieldRegions::towerExclusion(tower, -0.1), std::invalid_argument);
    EXPECT_THROW(FieldRegions::towerExclusion(tower, NAN), std::invalid_argument);
}

TEST(Extraction, DisplayHeightWeightsEachPointEquallyAcrossCells) {
    cloudExtraction extractor(makeMap(), 0.05);
    auto frame = std::make_shared<CloudT>();
    for (int i = 0; i < 3; ++i) frame->push_back(pcl::PointXYZI(0.02f, 0.02f, 0.7f, 0));
    frame->push_back(pcl::PointXYZI(0.07f, 0.02f, 1.1f, 0));
    const auto clusters = extractor.clustering(frame, Rect(0, 0, 1, 1), ClusterConfig{0.05, 1, 2});
    ASSERT_EQ(clusters.size(), 1u);
    EXPECT_NEAR(clusters[0].mean_z, 0.8f, 1e-6);
}

TEST(Extraction, SelfFilterUsesRawBodyCoordinatesAndPreservesMapPointOrder) {
    // body 原点在底盘右侧，绕 Z 轴旋转 90 度。帧尾点落在车内，不能提前丢掉时间。
    Eigen::Isometry3d base_from_body = Eigen::Isometry3d::Identity();
    base_from_body.linear() << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    base_from_body.translation().x() = 0.125;
    pcl::PointCloud<pcl::PointXYZINormal> body;
    CloudT map;
    for (float y : {0.0f, -0.126f, -0.125f, 0.376f, 0.25f}) {
        pcl::PointXYZINormal p;
        p.x = 0.0f;
        p.y = y;
        p.z = 0.1f;
        p.curvature = 25.0f * body.size();
        body.push_back(p);
        map.push_back(pcl::PointXYZI(4, -5, 1, p.curvature));
    }
    cloudExtraction::removeSelf(body, map, base_from_body, Rect(-0.25f, -0.25f, 0.25f, 0.25f));
    ASSERT_EQ(map.size(), 2u);
    EXPECT_FLOAT_EQ(map[0].intensity, 25.0f);
    EXPECT_FLOAT_EQ(map[1].intensity, 75.0f);
    EXPECT_FLOAT_EQ(body.back().curvature, 100.0f);
    EXPECT_FLOAT_EQ(map[0].x, 4.0f);
}

TEST(Extraction, SelfFilterHandlesInPlaceCloudAndEmptyResult) {
    const Rect footprint(-0.25f, -0.25f, 0.25f, 0.25f);
    const auto identity = Eigen::Isometry3d::Identity();
    CloudT body;
    for (float y : {-0.25f, 0.251f, 0.25f, -0.251f}) body.push_back(pcl::PointXYZI(0, y, 0, 1));
    cloudExtraction::removeSelf(body, body, identity, footprint);
    ASSERT_EQ(body.size(), 2u);
    EXPECT_FLOAT_EQ(body[0].y, 0.251f);
    EXPECT_FLOAT_EQ(body[1].y, -0.251f);
    cloudExtraction::removeSelf(body, body, identity, Rect(-1, -1, 1, 1));
    EXPECT_TRUE(body.empty());
    EXPECT_EQ(body.width, 0u);
}

TEST(Extraction, PartitionsCurrentPointsByPriorVoxelWithoutUpdatingThePrior) {
    auto prior = std::make_shared<CloudT>();
    prior->push_back(pcl::PointXYZI(-4.02f, -5.02f, 0.0f, 1));
    cloudExtraction extractor(prior, 0.05);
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

TEST(Extraction, DilationUsesOriginalVoxelsAndIncludesAllNeighborsAcrossZero) {
    auto prior = std::make_shared<CloudT>();
    for (int i = 0; i < 2; ++i) prior->push_back(pcl::PointXYZI(-0.025f, -0.025f, -0.025f, 0));
    auto frame = std::make_shared<CloudT>();
    frame->header.frame_id = "map";
    for (int x = -2; x <= 2; ++x) {
        for (int y = -2; y <= 2; ++y) {
            for (int z = -2; z <= 2; ++z) {
                frame->push_back(pcl::PointXYZI(x * 0.05f - 0.025f, y * 0.05f - 0.025f,
                                               z * 0.05f - 0.025f, 0));
            }
        }
    }
    CloudT background, extra;
    for (int radius : {1, 2, 0}) {
        cloudExtraction extractor(prior, 0.05, radius);
        const auto diff = extractor.bgDiff(frame, &background, &extra);
        const std::size_t width = 2 * radius + 1;
        EXPECT_EQ(background.size(), width * width * width);
        EXPECT_EQ(diff->size() + background.size(), frame->size());
        EXPECT_EQ(extra.size() + 1, background.size());
        EXPECT_EQ(extra.header.frame_id, "map");
        EXPECT_EQ(extractor.bgDiff(frame)->size(), diff->size());
    }
    EXPECT_THROW(cloudExtraction(prior, 0.05, -1), std::invalid_argument);
    EXPECT_THROW(cloudExtraction(prior, 0.05, 3), std::invalid_argument);
}

TEST(Extraction, VehiclesAndTransferShareDilatedBackgroundBeforeRoi) {
    auto prior = std::make_shared<CloudT>();
    auto frame = std::make_shared<CloudT>();
    for (float y : {-1.53f, -3.5f}) {
        // 相邻的两个原始格都要保留原始标记，上一格的膨胀不能覆盖下一格。
        for (float z : {0.575f, 0.625f}) prior->push_back(pcl::PointXYZI(-1.3f, y, z, 0));
        for (float z : {0.625f, 0.675f, 0.80f}) frame->push_back(pcl::PointXYZI(-1.3f, y, z, 0));
    }
    FieldRegions field(makeFieldConfig(), false);
    const auto original = field.roiProcess(*cloudExtraction(prior, 0.05, 0).bgDiff(frame), block_min_z);
    ASSERT_EQ(original.vehicles->size(), 2u);
    ASSERT_EQ(original.transfer->size(), 2u);
    CloudT extra;
    const auto diff = cloudExtraction(prior, 0.05, 1).bgDiff(frame, nullptr, &extra);
    ASSERT_EQ(extra.size(), 2u);
    for (const auto& point : extra) EXPECT_FLOAT_EQ(point.z, 0.675f);
    const auto roi = field.roiProcess(*diff, block_min_z);
    for (const auto& cloud : {roi.vehicles, roi.transfer}) {
        ASSERT_EQ(cloud->size(), 1u);
        EXPECT_FLOAT_EQ(cloud->front().z, 0.80f);
    }
}

TEST(Extraction, ChangingVoxelSizeDoesNotChangeClusteringGrid) {
    auto prior = std::make_shared<CloudT>();
    prior->push_back(pcl::PointXYZI(-4.08f, -5.02f, 0, 0));
    auto frame = std::make_shared<CloudT>();
    frame->push_back(pcl::PointXYZI(-4.08f, -5.02f, 0.03f, 0));
    for (int i = 0; i < 15; ++i) {
        frame->push_back(pcl::PointXYZI(-4.08f + (i / 5) * 0.05f, -5.02f, 0.2f + (i % 5) * 0.01f, 0));
    }
    for (double size : {0.05, 0.02}) {
        cloudExtraction extractor(prior, size);
        FieldRegions field(makeFieldConfig(), false);
        const auto diff = extractor.bgDiff(frame);
        EXPECT_EQ(diff->size(), size == 0.05 ? 15u : 16u);
        const auto clusters = extractor.clustering(field.roiProcess(*diff, block_min_z).vehicles, field.bounds(), cluster_config);
        ASSERT_EQ(clusters.size(), 1u);
        EXPECT_EQ(clusters.front().grid_count, 3);
        EXPECT_EQ(clusters.front().point_indices.size(), 15u);
    }
}

TEST(Extraction, ExcludesBothTransferZonesFromVehiclesAndKeepsOnlyOurSide) {
    cloudExtraction extractor(makeMap(), 0.05);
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
        const auto roi = field.roiProcess(*diff, block_min_z);
        ASSERT_EQ(roi.vehicles->size(), 1u);
        ASSERT_EQ(roi.transfer->size(), 1u);
        EXPECT_EQ(roi.vehicles->header.frame_id, "map");
        EXPECT_EQ(roi.transfer->header.frame_id, "map");
        EXPECT_FLOAT_EQ(roi.vehicles->front().y, 2.99f);
        EXPECT_FLOAT_EQ(roi.transfer->front().y, red ? 3.5f : -3.5f);
    }
}

TEST(Extraction, TransferClustersUseLocalIndicesAndIncludeEdgesWithoutFrameHistory) {
    cloudExtraction extractor(makeMap(), 0.05);
    for (bool red : {true, false}) {
        FieldRegions field(makeFieldConfig(), red);
        CloudT frame;
        const auto& zone = field.ownTransfer();
        for (int i = 0; i < 15; ++i) {
            frame.push_back(pcl::PointXYZI(zone.min_x + 0.025f + (i / 5) * 0.05f, zone.min_y, 0.80f, 0));
            frame.push_back(pcl::PointXYZI(zone.max_x, zone.max_y - 0.025f - (i / 5) * 0.05f, 0.95f, 0));
        }
        const auto roi = field.roiProcess(frame, block_min_z);
        ASSERT_TRUE(roi.vehicles->empty());
        const auto blocks = extractor.clustering(roi.transfer, zone, cluster_config);
        ASSERT_EQ(blocks.size(), 2u);
        EXPECT_NEAR(blocks[0].mean_x, zone.min_x + 0.075f, 1e-5);
        EXPECT_NEAR(blocks[1].mean_x, zone.max_x, 1e-5);
        for (const auto& block : blocks) {
            EXPECT_EQ(block.id, -1);
            ASSERT_EQ(block.point_indices.size(), 15u);
            for (int i : block.point_indices) EXPECT_FLOAT_EQ(roi.transfer->at(i).z, block.z_max);
        }
        frame.clear();
        EXPECT_TRUE(extractor.clustering(field.roiProcess(frame, block_min_z).transfer, zone, cluster_config).empty());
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
        EXPECT_EQ(field.vehicleIdAt(3.0, -2), vehicle_ids::BR_OTHER);
        EXPECT_EQ(field.vehicleIdAt(3.0, 2), vehicle_ids::BR_OTHER);
        EXPECT_EQ(field.vehicleIdAt(3.00000001, -2), red ? vehicle_ids::TR_OTHER : vehicle_ids::TR_SELF);
        EXPECT_EQ(field.vehicleIdAt(-5.51, 1), -1);
        EXPECT_EQ(field.vehicleIdAt(4, 0), -1);
    }
}

TEST(Extraction, SparseConnectivityCountsPointsPerComponentAfterBfs) {
    cloudExtraction extractor(makeMap(), 0.05);
    const Rect area(0, 0, 2, 2);
    const ClusterConfig sparse{0.07, 1, 3, 10};
    auto points = std::make_shared<CloudT>();
    // 两端各 4、5 点，中间仅 1 点斜向连接。隔开的 9 点和单格 12 点都不应通过。
    auto add = [&](float x, float y, int n) {
        for (int i = 0; i < n; ++i) points->push_back(pcl::PointXYZI(x, y, 1, 0));
    };
    add(0.03f, 0.03f, 4);
    add(0.10f, 0.10f, 1);
    add(0.17f, 0.17f, 5);
    for (float x : {0.73f, 0.80f, 0.87f}) add(x, 0.03f, 3);
    add(1.50f, 0.03f, 12);
    const auto clusters = extractor.clustering(points, area, sparse);
    ASSERT_EQ(clusters.size(), 1u);
    EXPECT_EQ(clusters[0].grid_count, 3);
    EXPECT_EQ(clusters[0].point_indices.size(), 10u);
    EXPECT_NEAR(clusters[0].mean_x, 0.107, 1e-6);
    EXPECT_TRUE(extractor.clustering(points, area, {0.07, 2, 3, 10}).empty());
    EXPECT_TRUE(extractor.clustering(points, area, {0.07, 1, 3, 11}).empty());
    EXPECT_THROW(extractor.clustering(points, area, {0.07, 1, 3, 0}), std::invalid_argument);
}

TEST(Extraction, SinglePointBridgeKeepsTwoDenseFacesTogether) {
    cloudExtraction extractor(makeMap(), 0.05);
    auto points = std::make_shared<CloudT>();
    // 两边各 3 个密集格，中间一格仅 1 点，旧的单格门槛会切断连接。
    for (int cell = 0; cell < 7; ++cell) {
        for (int i = 0; i < (cell == 3 ? 1 : 4); ++i) {
            points->push_back(pcl::PointXYZI(0.02f + cell * 0.05f, -1.53f, 1, 0));
        }
    }
    const auto bounds = makeFieldConfig().bounds;
    ASSERT_EQ(extractor.clustering(points, bounds, {0.05, 4, 3}).size(), 2u);
    const auto clusters = extractor.clustering(points, bounds, {0.07, 1, 3, 10});
    ASSERT_EQ(clusters.size(), 1u);
    EXPECT_EQ(clusters.front().point_indices.size(), 25u);
    EXPECT_NEAR(clusters.front().mean_x, 0.17, 1e-6);
}

TEST(Extraction, SameSparseThresholdsAcrossFieldBeforeIdClassification) {
    cloudExtraction extractor(makeMap(), 0.05);
    FieldRegions field(makeFieldConfig(), false);
    CloudT diff;
    // 两侧地面、L1 和内层台面各放一个相同的稀疏目标。
    for (float y : {-3.8f, -1.53f, 0.8f, 3.8f}) {
        for (int i = 0; i < 10; ++i) diff.push_back(pcl::PointXYZI(-0.30f + i * 0.025f, y, 1.7f, 0));
    }
    const auto roi = field.roiProcess(diff, block_min_z);
    auto clusters = extractor.clustering(roi.vehicles, field.bounds(), {0.07, 1, 3, 10});
    ASSERT_EQ(clusters.size(), 4u);
    field.setClusterId(clusters);
    for (const auto& cluster : clusters) {
        EXPECT_EQ(cluster.point_indices.size(), 10u);
        const int expected = cluster.mean_y < -3 ? vehicle_ids::TR_SELF :
                             cluster.mean_y > 3 ? vehicle_ids::TR_OTHER : vehicle_ids::BR_OTHER;
        EXPECT_EQ(cluster.id, expected);
    }
}

TEST(Extraction, RequiresEnoughDenseConnectedCells) {
    cloudExtraction extractor(makeMap(), 0.05);
    auto points = std::make_shared<CloudT>();
    for (int i = 0; i < 15; ++i) {
        points->push_back(pcl::PointXYZI(4.02f + (i / 5) * 0.05f, 2, 1, 0));
    }
    auto clusters = extractor.clustering(points, makeFieldConfig().bounds, cluster_config);
    ASSERT_EQ(clusters.size(), 1u);
    EXPECT_EQ(clusters[0].grid_count, 3);
    EXPECT_NEAR(clusters[0].mean_x, 4.07, 1e-5);
    points->points.pop_back();
    EXPECT_TRUE(extractor.clustering(points, makeFieldConfig().bounds, cluster_config).empty());
}
}  // namespace

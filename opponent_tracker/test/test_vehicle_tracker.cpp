#include <gtest/gtest.h>
#include "vehicleTracker.hpp"
#include "vehicle_tracking_interfaces/src/vehicle_ids.hpp"

namespace {
Cluster observation(float x, int id = vehicle_ids::TR_SELF, float variance = 0.01f) {
    Cluster c;
    c.id = id;
    c.mean_x = x;
    c.mean_y = -4;
    c.variance_x = c.variance_y = variance;
    return c;
}

void startTrack(VehicleTracker& tracker) {
    tracker.update({observation(0)}, 1.0);
    tracker.update({observation(0)}, 1.1);
}

TEST(VehicleTracker, DisplayHeightFollowsOnlyTheAcceptedCandidate) {
    VehicleTracker tracker;
    TrackerDebug info;
    auto match = observation(0, vehicle_ids::BR_OTHER);
    auto other = observation(0.18f, vehicle_ids::BR_OTHER);
    other.mean_z = 1.6f;
    tracker.update({match}, 1.0, &info);
    const auto& height = info.tracks[vehicle_ids::BR_OTHER].matched_mean_z;
    EXPECT_FALSE(height);
    match.mean_z = 0.81f;
    tracker.update({other, match}, 1.1, &info);
    ASSERT_TRUE(height);
    EXPECT_FLOAT_EQ(*height, 0.81f);
    match.mean_z = 0.93f;
    tracker.update({match, other}, 1.2, &info);
    ASSERT_TRUE(height);
    EXPECT_FLOAT_EQ(*height, 0.93f);
    other.mean_x = 5;
    tracker.update({other}, 1.3, &info);
    EXPECT_FALSE(height);
    tracker.update({}, 1.4, &info);
    EXPECT_FALSE(height);
}

TEST(VehicleTracker, AllIdsCanInitializeWithoutL1AndMissingFrameIsAllowed) {
    VehicleTracker tracker;
    const std::vector<Cluster> frame{observation(0), observation(1, 1), observation(2, 2),
                                     observation(3, -1), observation(4, 3)};
    EXPECT_TRUE(tracker.snapshot(0).empty());
    tracker.update(frame, 1.0);
    EXPECT_TRUE(tracker.snapshot(1.0).empty());
    tracker.update({}, 1.1);
    tracker.update(frame, 1.3);
    const auto targets = tracker.snapshot(1.3);
    ASSERT_EQ(targets.size(), 3u);
    for (int i = 0; i < 3; ++i) {
        EXPECT_EQ(targets[i].id, i);
        EXPECT_EQ(targets[i].x, i);
        EXPECT_EQ(targets[i].age_since_update, 0);
    }
}

TEST(VehicleTracker, DebugExplainsInitializationAndRejectionWithoutChangingTrack) {
    VehicleTracker tracker, reference;
    TrackerDebug debug;
    const auto& self = debug.tracks[0];
    const auto frame = [&](double time, const std::vector<Cluster>& clusters, TrackStep expected) {
        tracker.update(clusters, time, &debug);
        reference.update(clusters, time);
        EXPECT_EQ(self.step, expected);
        const auto actual = tracker.snapshot(time);
        const auto normal = reference.snapshot(time);
        ASSERT_EQ(actual.size(), normal.size());
        if (!normal.empty()) {
            EXPECT_DOUBLE_EQ(actual.front().x, normal.front().x);
            EXPECT_DOUBLE_EQ(actual.front().age_since_update, normal.front().age_since_update);
        }
    };
    frame(1.0, {observation(1)}, TrackStep::First);
    frame(1.6, {observation(1)}, TrackStep::InitTimeout);
    frame(1.7, {observation(0)}, TrackStep::InitTooFar);
    frame(1.8, {observation(0)}, TrackStep::Initialized);
    frame(1.9, {observation(6), observation(4)}, TrackStep::Gated);
    ASSERT_TRUE(self.min_d2);
    EXPECT_GT(*self.min_d2, debug.gate_d2);
    EXPECT_EQ(self.candidates, 2u);
    EXPECT_EQ(self.passed, 0u);
    EXPECT_EQ(self.missed, 1u);
    frame(2.0, {observation(0, -1), observation(0, 0, -1)}, TrackStep::NoCandidate);
    EXPECT_EQ(debug.unclassified, 1u);
    EXPECT_EQ(self.invalid, 1u);
    EXPECT_FALSE(self.min_d2);
    frame(2.1, {observation(0), observation(10)}, TrackStep::Updated);
    ASSERT_TRUE(self.min_d2);
    EXPECT_DOUBLE_EQ(*self.min_d2, 0.0);
    EXPECT_EQ(self.passed, 1u);
    EXPECT_EQ(self.missed, 0u);
    frame(2.1, {}, TrackStep::Ignored);
    EXPECT_FALSE(self.min_d2);
    frame(5.2, {}, TrackStep::Waiting);
    EXPECT_TRUE(self.reset);
}

TEST(VehicleTracker, ConfirmationMustMatchSpaceAndTime) {
    VehicleTracker tracker;
    tracker.update({observation(0)}, 1);
    tracker.update({}, 1.4);
    tracker.update({observation(0)}, 1.6);
    EXPECT_TRUE(tracker.snapshot(1.6).empty());
    tracker.update({observation(1)}, 1.7);
    EXPECT_TRUE(tracker.snapshot(1.7).empty());
    tracker.update({observation(1.2), observation(1.1)}, 1.8);
    const auto result = tracker.snapshot(1.8);
    ASSERT_EQ(result.size(), 1u);
    EXPECT_NEAR(result[0].x, 1.1, 1e-6);
}

TEST(VehicleTracker, DoesNotFuseInitializationFrameTwiceAndRejectsOutliers) {
    VehicleTracker tracker;
    startTrack(tracker);
    // 初始位置方差未被重复融合压小时，这次观测的 d² 约为 4.96，能通过 5.991 门限。
    tracker.update({observation(0.6)}, 1.2);
    auto targets = tracker.snapshot(1.2);
    ASSERT_EQ(targets.size(), 1u);
    EXPECT_GT(targets[0].x, 0.5);
    EXPECT_EQ(targets[0].age_since_update, 0.0);
    const auto prediction = tracker.snapshot(1.3);
    tracker.update({observation(5), observation(5, 0, 9999.f)}, 1.3);
    targets = tracker.snapshot(1.3);
    ASSERT_EQ(targets.size(), 1u);
    EXPECT_DOUBLE_EQ(prediction.at(0).x, targets[0].x);
    EXPECT_NEAR(targets[0].age_since_update, 0.1, 1e-8);
}

TEST(VehicleTracker, EmptyAndRejectedFramesProduceSamePredictionAndGate) {
    // 本例需要在 0.6 s 未更新时比较两个预测位置。
    TrackerConfig config;
    config.publish_timeout_s = 0.8;
    VehicleTracker empty(config), rejected(config);
    for (int i = 0; i < 15; ++i) {
        empty.update({observation(0)}, 1 + 0.1 * i);
        rejected.update({observation(0)}, 1 + 0.1 * i);
    }
    for (int i = 15; i < 20; ++i) {
        empty.update({}, 1 + 0.1 * i);
        rejected.update({observation(5)}, 1 + 0.1 * i);
    }
    for (float x : {0.55f, 0.2f}) {
        auto a = empty;
        auto b = rejected;
        a.update({observation(x)}, 3);
        b.update({observation(x)}, 3);
        const auto lhs = a.snapshot(3).at(0);
        const auto rhs = b.snapshot(3).at(0);
        EXPECT_DOUBLE_EQ(lhs.x, rhs.x);
        EXPECT_DOUBLE_EQ(lhs.age_since_update, rhs.age_since_update);
        EXPECT_EQ(lhs.age_since_update == 0, x == 0.2f);
    }
}

TEST(VehicleTracker, FlatFaceUsesNoiseFloorForBothAssociationAndUpdate) {
    VehicleTracker tracker, reference;
    startTrack(tracker);
    startTrack(reference);
    Cluster face = observation(0.15f);
    face.variance_y = 0;
    face.mean_y += 0.05f;
    tracker.update({face}, 1.2);
    face.variance_y = TrackerConfig{}.min_measurement_variance;
    reference.update({face}, 1.2);
    const auto target = tracker.snapshot(1.2).at(0);
    EXPECT_EQ(target.age_since_update, 0);
    EXPECT_DOUBLE_EQ(target.y, reference.snapshot(1.2).at(0).y);
    EXPECT_LT(target.y, face.mean_y);
}

TEST(VehicleTracker, OutOfOrderOrDuplicateDoesNotFuseOrCountMisses) {
    VehicleTracker tracker;
    startTrack(tracker);
    tracker.update({observation(0.12)}, 1.2);
    const double x = tracker.snapshot(1.2).at(0).x;
    tracker.update({observation(0.12)}, 1.2);
    tracker.update({}, 1.1);
    tracker.update({}, 0.8);
    tracker.update({}, NAN);
    EXPECT_DOUBLE_EQ(x, tracker.snapshot(1.2).at(0).x);
    tracker.reset();
    EXPECT_TRUE(tracker.snapshot(1.2).empty());
    startTrack(tracker);
    EXPECT_EQ(tracker.snapshot(1.1).size(), 1u);
}

TEST(VehicleTracker, PublicationStopsButOneObservationCanResumeBeforeReset) {
    VehicleTracker tracker;
    startTrack(tracker);
    // 即便帧率很高，漏检次数也不应提前重置或延长有效期。
    for (int k = 1; k <= 40; ++k) tracker.update({}, 1.1 + k * 0.005);
    EXPECT_EQ(tracker.snapshot(1.449).size(), 1u);
    EXPECT_TRUE(tracker.snapshot(1.1 + 0.35).empty());
    tracker.update({observation(5)}, 1.6);
    EXPECT_TRUE(tracker.snapshot(1.6).empty());
    TrackerDebug info;
    tracker.update({observation(0)}, 1.8, &info);
    EXPECT_EQ(info.tracks[0].step, TrackStep::Updated);
    EXPECT_EQ(tracker.snapshot(1.8).size(), 1u);
}

TEST(VehicleTracker, TimeoutFromLastObservationRequiresTwoFreshObservations) {
    for (bool with_timer : {false, true}) {
        VehicleTracker tracker;
        startTrack(tracker);
        TrackerDebug info;
        if (with_timer) {
            EXPECT_TRUE(tracker.snapshot(2.1, &info).empty());
            EXPECT_EQ(info.tracks[0].reset, TrackReset::Timeout);
        }
        tracker.update({observation(0)}, 2.1, &info);
        EXPECT_EQ(info.tracks[0].reset.has_value(), !with_timer);
        EXPECT_EQ(info.tracks[0].step, TrackStep::First);
        EXPECT_TRUE(tracker.snapshot(2.1).empty());
        tracker.update({observation(0)}, 2.2);
        EXPECT_EQ(tracker.snapshot(2.2).size(), 1u);
    }
}

TEST(VehicleTracker, BoundaryClearsOnlyCrossingIdAtFrameOrTimerEvenWhenHidden) {
    for (double timer : {0.0, 1.4, 1.7}) {
        VehicleTracker tracker({}, [](double x, double) { return x <= 0.3 ? 0 : 1; });
        TrackerDebug info;
        const std::vector<Cluster> frame{observation(0), observation(1, 1)};
        tracker.update(frame, 1.0);
        tracker.update(frame, 1.1);
        tracker.update({observation(0.2), observation(1, 1)}, 1.2);
        ASSERT_EQ(tracker.snapshot(1.2).size(), 2u);
        if (timer > 0) {
            const auto targets = tracker.snapshot(timer, &info);
            EXPECT_EQ(info.tracks[0].reset, TrackReset::OutsideRegion);
            EXPECT_FALSE(info.tracks[1].reset);
            if (timer < 1.55) {
                ASSERT_EQ(targets.size(), 1u);
                EXPECT_EQ(targets.front().id, 1);
            } else {
                EXPECT_TRUE(targets.empty());
            }
        }
        tracker.update(frame, 1.75, &info);
        if (timer == 0.0) {
            EXPECT_EQ(info.tracks[0].reset, TrackReset::OutsideRegion);
        }
        EXPECT_EQ(info.tracks[0].step, TrackStep::First);
        EXPECT_EQ(info.tracks[1].step, TrackStep::Updated);
        EXPECT_EQ(tracker.snapshot(1.75).size(), 1u);
        tracker.update(frame, 1.85);
        EXPECT_EQ(tracker.snapshot(1.85).size(), 2u);
    }
}

// 先把主轨在原点观测稳定，让远处的候选无法直接通过马氏门控。
VehicleTracker stableTrack(TrackerConfig config = {}) {
    VehicleTracker tracker(config);
    for (int i = 0; i <= 30; ++i) tracker.update({observation(0)}, 0.1 * i);
    return tracker;
}

TEST(VehicleTracker, StationaryPublishesUntilUniqueMovingCandidateTakesOver) {
    auto tracker = stableTrack();
    TrackerDebug debug;
    const auto& d = debug.tracks[0];
    for (int i = 0; i <= 6; ++i) {
        auto moving = observation(2 + i * 0.06f);
        moving.mean_z = 1.2f;
        const double t = 3.1 + 0.1 * i;
        tracker.update({moving, observation(0)}, t, &debug);
        if (i < 6) {
            EXPECT_TRUE(d.stationary);
            EXPECT_EQ(d.step, TrackStep::Updated);
            EXPECT_DOUBLE_EQ(tracker.snapshot(t).at(0).x, 0);
        }
    }
    EXPECT_EQ(d.step, TrackStep::ReplacedStatic);
    EXPECT_TRUE(d.has_moved);
    EXPECT_FLOAT_EQ(d.matched_mean_z.value(), 1.2f);
    EXPECT_NEAR(tracker.snapshot(3.8).at(0).x, 2.36, 1e-5);
}

TEST(VehicleTracker, MotionHistorySurvivesStopAndShortOcclusion) {
    for (float step : {0.02f, 0.06f}) {
        VehicleTracker tracker;
        TrackerDebug debug;
        for (int i = 0; i <= 20; ++i) tracker.update({observation(i * step)}, 0.1 * i, &debug);
        ASSERT_TRUE(debug.tracks[0].has_moved);
        for (int i = 21; i <= 55; ++i) tracker.update({observation(20 * step)}, 0.1 * i);
        tracker.update({}, 5.6);
        EXPECT_TRUE(tracker.snapshot(5.9).empty());
        for (int i = 0; i < 32; ++i) {
            tracker.update({observation(20 * step), observation(-2 - i * 0.06f)}, 6 + i * 0.1, &debug);
            EXPECT_EQ(debug.tracks[0].step, TrackStep::Updated);
            EXPECT_TRUE(debug.tracks[0].has_moved);
        }
        EXPECT_NEAR(tracker.snapshot(9.1).at(0).x, 20 * step, 0.01);
    }
}

TEST(VehicleTracker, RecoveryNeedsUniqueContinuousNearbyMotionAndResetsVelocity) {
    for (bool log : {false, true}) {
        auto tracker = stableTrack();
        TrackerDebug debug;
        tracker.update({observation(0), observation(0.55)}, 3.1);
        for (int i = 1; i <= 6; ++i) {
            auto c = observation(0.55f + i * 0.06f);
            c.mean_z = 0.72f;
            tracker.update({c}, 3.1 + i * 0.1, log ? &debug : nullptr);
            if (i == 5) { EXPECT_TRUE(tracker.snapshot(3.6).empty()); }
        }
        if (log) {
            EXPECT_EQ(debug.tracks[0].step, TrackStep::Recovered);
            EXPECT_EQ(debug.tracks[0].missed, 0u);
            EXPECT_FLOAT_EQ(debug.tracks[0].matched_mean_z.value(), 0.72f);
        }
        EXPECT_NEAR(tracker.snapshot(3.9).at(0).x, 0.91, 1e-5);
    }
}

TEST(VehicleTracker, RejectsAmbiguousDistantInterruptedOrPreexistingBackups) {
    enum Scenario { Two, Distant, Gap, Preexisting, Static, Jitter, NormalMatch };
    for (auto scenario : {Two, Distant, Gap, Preexisting, Static, Jitter, NormalMatch}) {
        SCOPED_TRACE(scenario);
        TrackerConfig config;
        config.candidate.stationary_time_s = 10;  // 只检查 B，排除 C 的影响。
        auto tracker = stableTrack(config);
        TrackerDebug debug;
        if (scenario == Preexisting) tracker.update({observation(0), observation(0.5)}, 3.05);
        for (int i = 0; i <= 7; ++i) {
            float x = (scenario == Distant ? 0.72f : 0.5f) + 0.055f * i;
            if (scenario == Static) x = 0.5f;
            if (scenario == Jitter) x = 0.5f + 0.05f * i + (i % 2 ? 0.13f : 0);
            std::vector<Cluster> frame{observation(x)};
            if (scenario == Two) frame.push_back(observation(-x));
            if (scenario == Gap && i == 3) frame.clear();
            if (i == 0 || (scenario == NormalMatch && i == 6)) frame.push_back(observation(0));
            tracker.update(frame, 3.1 + i * 0.1, &debug);
            EXPECT_NE(debug.tracks[0].step, TrackStep::Recovered);
            if (scenario == NormalMatch && i == 6) { EXPECT_EQ(debug.tracks[0].step, TrackStep::Updated); }
        }
    }
}

TEST(VehicleTracker, NoRecoveryBeforePublicationStopsOrAfterReset) {
    TrackerConfig config;
    config.publish_timeout_s = 0.85;
    auto tracker = stableTrack(config);
    TrackerDebug debug;
    for (int i = 1; i <= 8; ++i) {
        tracker.update({observation(0.5f + 0.055f * i)}, 3 + 0.1 * i, &debug);
        EXPECT_EQ(debug.tracks[0].step, TrackStep::Gated);
    }
    tracker.update({observation(1)}, 4.0, &debug);
    EXPECT_EQ(debug.tracks[0].step, TrackStep::First);
    EXPECT_TRUE(tracker.snapshot(4.0).empty());
}

TEST(VehicleTracker, KnownSeparateStaticClusterCannotInheritPrediction) {
    auto tracker = stableTrack();
    TrackerDebug debug;
    for (int i = 1; i <= 25; ++i)
        tracker.update({observation(0), observation(0.38f, 0, 0.04f)}, 3 + 0.1 * i);
    tracker.update({observation(0.38f, 0, 0.04f)}, 5.6, &debug);
    EXPECT_EQ(debug.tracks[0].step, TrackStep::StaticRejected);
    EXPECT_EQ(debug.tracks[0].static_rejected, 1u);
    EXPECT_DOUBLE_EQ(tracker.snapshot(5.6).at(0).x, 0);
    tracker.update({observation(0)}, 5.7, &debug);
    EXPECT_EQ(debug.tracks[0].step, TrackStep::Updated);
}

TEST(VehicleTracker, FormerlyStationaryTargetMayMoveWithoutLosingTrack) {
    auto tracker = stableTrack();
    TrackerDebug debug;
    for (int i = 1; i <= 15; ++i) {
        tracker.update({observation(i * 0.045f)}, 3.0 + 0.1 * i, &debug);
        EXPECT_EQ(debug.tracks[0].step, TrackStep::Updated);
    }
    EXPECT_TRUE(debug.tracks[0].has_moved);
    EXPECT_FALSE(debug.tracks[0].stationary);
    tracker.reset();
    tracker.update({observation(0)}, 0.0, &debug);
    EXPECT_EQ(debug.tracks[0].step, TrackStep::First);
    EXPECT_FALSE(debug.tracks[0].has_moved);
}

TEST(VehicleTracker, TwoMovingAlternativesCannotReplaceStationaryTarget) {
    auto tracker = stableTrack();
    TrackerDebug debug;
    for (int i = 0; i < 12; ++i) {
        const float x = 2 + i * 0.06f;
        tracker.update({observation(x), observation(0), observation(-x)}, 3.1 + i * 0.1, &debug);
        EXPECT_EQ(debug.tracks[0].step, TrackStep::Updated);
        EXPECT_TRUE(debug.tracks[0].stationary);
    }
}

// 主轨从固定簇切到运动簇后丢失，固定簇在主轨重置前一直可见。
VehicleTracker lostBesideStatic() {
    auto tracker = stableTrack();
    for (int i = 0; i <= 6; ++i)
        tracker.update({observation(0), observation(2 + i * 0.06f)}, 3.1 + 0.1 * i);
    for (int i = 1; i <= 9; ++i) tracker.update({observation(0)}, 3.7 + 0.1 * i);
    return tracker;
}

TEST(VehicleTracker, StaticExclusionSurvivesTimerAndFrameResetButStillNeedsTwoNewObservations) {
    for (bool timer : {false, true}) {
        auto tracker = lostBesideStatic();
        TrackerDebug debug;
        if (timer) { EXPECT_TRUE(tracker.snapshot(4.7).empty()); }
        tracker.update({observation(0)}, 4.7, &debug);
        EXPECT_EQ(debug.tracks[0].step, TrackStep::InitStaticRejected);
        EXPECT_EQ(debug.tracks[0].static_rejected, 1u);
        auto car = observation(2);
        car.mean_z = 1.25f;
        tracker.update({observation(0), car}, 4.8, &debug);
        EXPECT_EQ(debug.tracks[0].step, TrackStep::First);
        EXPECT_TRUE(tracker.snapshot(4.8).empty());
        car.mean_x += 0.1f;
        tracker.update({observation(0), car}, 4.9, &debug);
        EXPECT_EQ(debug.tracks[0].step, TrackStep::Initialized);
        EXPECT_FLOAT_EQ(debug.tracks[0].matched_mean_z.value(), car.mean_z);
        EXPECT_NEAR(tracker.snapshot(4.9).at(0).x, 2.1, 1e-5);
    }
}

TEST(VehicleTracker, ExclusionExpiresAfterGapMotionOrClockReset) {
    for (bool reset : {false, true}) {
        auto tracker = lostBesideStatic();
        if (reset) tracker.reset();
        const double t = reset ? 1.0 : 5.7;
        tracker.update({observation(0)}, t);
        EXPECT_TRUE(tracker.snapshot(t).empty());
        tracker.update({observation(0)}, t + 0.1);
        EXPECT_EQ(tracker.snapshot(t + 0.1).size(), 1u);
    }
    auto tracker = lostBesideStatic();
    for (int i = 0; i <= 7; ++i) tracker.update({observation(i * 0.06f)}, 4.7 + i * 0.1);
    EXPECT_NEAR(tracker.snapshot(5.4).at(0).x, 0.42, 1e-5);
}

TEST(VehicleTracker, FixedSpotSurvivesFragmentationWithoutJoiningMotionTracks) {
    auto tracker = lostBesideStatic();
    TrackerDebug debug;
    // 两个位置间距超过单步续接门限，仍属于同一已知固定物。
    for (int i = 0; i < 8; ++i) {
        tracker.update({observation(i % 2 ? -0.19f : 0.19f)}, 5.1 + i * 0.1, &debug);
        EXPECT_EQ(debug.tracks[0].step, TrackStep::InitStaticRejected);
        EXPECT_TRUE(tracker.snapshot(5.1 + i * 0.1).empty());
    }
    tracker.update({observation(0)}, 14.0, &debug);
    EXPECT_EQ(debug.tracks[0].step, TrackStep::First);
}

TEST(VehicleTracker, ContinuityRequiresThreeSharedObservationsAndEndsAtReset) {
    CandidateManager history;
    const CandidateConfig config;
    Cluster car = observation(0), part = observation(0.4);
    for (int i = 0; i <= 10; ++i) {
        car.mean_x = i * 0.06f;
        part.mean_x = car.mean_x + 0.4f;
        history.update({&part, &car}, 0.1 * i, config);
        if (i == 10) {
            EXPECT_TRUE(history.continuesPrimary(1));
            EXPECT_FALSE(history.continuesPrimary(0));
        }
        history.accept(1, Association::Normal, config);
    }
    history.resetPrimary();
    history.update({&part, &car}, 1.1, config);
    EXPECT_FALSE(history.continuesPrimary(1));
}

TEST(VehicleTracker, PreferContinuityOnlyWhenTwoGatedScoresAreClose) {
    for (bool close : {true, false}) {
        VehicleTracker tracker;
        TrackerDebug debug;
        for (int i = 0; i <= 20; ++i) tracker.update({observation(0.06f * i, 0, 0.0025f)}, 0.1 * i);
        auto previous = observation(close ? 1.21f : 1.12f, 0, 0.0025f);
        previous.mean_z = 0.8f;
        tracker.update({observation(1.26f, 0, 0.0025f), previous}, 2.1, &debug);
        EXPECT_EQ(debug.tracks[0].step, TrackStep::Updated);
        EXPECT_EQ(debug.tracks[0].preferred_continuity, close);
        EXPECT_FLOAT_EQ(debug.tracks[0].matched_mean_z.value(), close ? 0.8f : 0.f);
    }
}

TEST(VehicleTracker, ReinitializationPrefersContinuingMotionOverCloserPair) {
    auto tracker = stableTrack();
    TrackerDebug debug;
    for (int i = 1; i <= 11; ++i) {
        tracker.update({observation(4), observation(2 + i * 0.06f)}, 3 + 0.1 * i, &debug);
        if (i == 10) { EXPECT_EQ(debug.tracks[0].step, TrackStep::First); }
    }
    EXPECT_EQ(debug.tracks[0].step, TrackStep::Initialized);
    EXPECT_TRUE(debug.tracks[0].has_moved);
    EXPECT_NEAR(tracker.snapshot(4.1).at(0).x, 2.66, 1e-5);
}

TEST(VehicleTracker, StandingAloneCanReinitializeWithoutEvidenceOfAnotherMovingTarget) {
    auto tracker = stableTrack();
    for (int i = 1; i <= 25; ++i)
        tracker.update({observation(0), observation(2)}, 3 + 0.1 * i);
    for (int i = 1; i <= 10; ++i) tracker.update({observation(2)}, 5.5 + 0.1 * i);
    EXPECT_TRUE(tracker.snapshot(6.5).empty());
    tracker.update({observation(2)}, 6.6);
    EXPECT_DOUBLE_EQ(tracker.snapshot(6.6).at(0).x, 2.0);
}

TEST(VehicleTracker, EarlySplitRequiresBriefAlignedMotion) {
    enum Scenario { Aligned, Opposite, Long, Diverging };
    for (auto scenario : {Aligned, Opposite, Long, Diverging}) {
        SCOPED_TRACE(scenario);
        auto tracker = stableTrack();
        TrackerDebug debug;
        const int overlap = scenario == Long ? 6 : 3;
        bool recovered = false;
        for (int i = 0; i <= overlap + 7; ++i) {
            auto part = observation(i * 0.06f);
            part.mean_y += 0.5f;
            if (scenario == Diverging) part.mean_y += i * 0.08f;
            std::vector<Cluster> frame{part};
            if (i <= overlap) frame.push_back(observation((scenario == Opposite ? -1 : 1) * i * 0.06f));
            tracker.update(frame, 3.1 + 0.1 * i, &debug);
            if (debug.tracks[0].step == TrackStep::Recovered) {
                EXPECT_GE(i - overlap, 5);
                recovered = true;
            }
        }
        EXPECT_EQ(recovered, scenario == Aligned);
    }
}

TEST(VehicleTracker, SlidingFaceDoesNotDisplacePrimaryButConstantWidthMotionCan) {
    for (bool along_x : {false, true}) {
        for (bool sliding : {false, true}) {
            auto tracker = stableTrack();
            TrackerDebug debug;
            for (int i = 0; i <= 6; ++i) {
                auto face = observation(2, 0, 0.0001f);
                const float width = 0.12f + (sliding ? 0.02f * i : 0.f);
                (along_x ? face.mean_x : face.mean_y) += 0.06f * i;
                (along_x ? face.variance_x : face.variance_y) = width * width;
                tracker.update({face, observation(0)}, 3.1 + 0.1 * i, &debug);
            }
            EXPECT_EQ(debug.tracks[0].step, sliding ? TrackStep::Updated : TrackStep::ReplacedStatic);
        }
    }
}

TEST(VehicleTracker, RejectsInvalidTimeouts) {
    TrackerConfig c;
    c.publish_timeout_s = 0;
    EXPECT_THROW(VehicleTracker{c}, std::invalid_argument);
    c.publish_timeout_s = 0.35;
    c.reset_timeout_s = 0.3;
    EXPECT_THROW(VehicleTracker{c}, std::invalid_argument);
    c.reset_timeout_s = NAN;
    EXPECT_THROW(VehicleTracker{c}, std::invalid_argument);
}

TEST(VehicleTracker, InvalidMeasurementsAndParameters) {
    VehicleTracker tracker;
    for (double t : {1., 1.1, 1.2}) {
        tracker.update({observation(NAN), observation(1, 0, -1), observation(1, 0, INFINITY)}, t);
    }
    EXPECT_TRUE(tracker.snapshot(1.2).empty());
    TrackerConfig config;
    config.min_measurement_variance = 1.0;
    EXPECT_THROW(VehicleTracker{config}, std::invalid_argument);
}
}  // namespace

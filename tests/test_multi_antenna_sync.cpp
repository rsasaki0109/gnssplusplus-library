#include <gtest/gtest.h>

#include <libgnss++/fusion/multi_antenna_sync.hpp>

using namespace libgnss;
using attitude::MultiAntennaSynchronizer;

namespace {

ObservationData part(double tow) {
    ObservationData epoch(GNSSTime(2300, tow));
    epoch.observations.resize(1);
    return epoch;
}

TEST(MultiAntennaSyncTest, AnEpochGoesOutWhenEveryAntennaHasSentIt) {
    MultiAntennaSynchronizer sync(3, 0.1);
    sync.push(0, part(10.0), 0.00);
    sync.push(2, part(10.006), 0.01);  // whole milliseconds off, as receivers without clock steering are
    EXPECT_FALSE(sync.pop(0.02));
    sync.push(1, part(10.0), 0.03);
    const auto epoch = sync.pop(0.03);
    ASSERT_TRUE(epoch);
    EXPECT_EQ(epoch->present, 3u);
    EXPECT_DOUBLE_EQ(epoch->first_arrival_s, 0.00);
    EXPECT_DOUBLE_EQ(epoch->last_arrival_s, 0.03);
    EXPECT_FALSE(sync.pop(9.0));
    EXPECT_FALSE(sync.deadline());
}

TEST(MultiAntennaSyncTest, ASilentAntennaDelaysTheOthersByTheWaitOnly) {
    MultiAntennaSynchronizer sync(3, 0.1);
    for (int k = 0; k < 20; ++k) {
        const double t = 0.05 * k;
        sync.push(0, part(10.0 + t), t);
        sync.push(1, part(10.0 + t), t);
        ASSERT_TRUE(sync.deadline());
        const auto epoch = sync.pop(t + 1e-6);
        ASSERT_EQ(epoch.has_value(), k >= 2) << k;
        if (epoch) {
            EXPECT_NEAR(epoch->first_arrival_s, t - 0.1, 1e-9);
            EXPECT_EQ(epoch->present, 2u);
            ASSERT_EQ(epoch->antennas.size(), 3u);
            EXPECT_TRUE(epoch->antennas[2].observations.empty());
        }
    }
    sync.push(2, part(10.0), 1.0);  // too late
    EXPECT_EQ(sync.late(), 1u);
}

TEST(MultiAntennaSyncTest, ALaterEpochOrTheEndOfAnAntennaCompletesTheOlderOnes) {
    MultiAntennaSynchronizer sync(2);  // no limit: recordings
    sync.push(0, part(10.0), 0.0);
    sync.push(0, part(11.0), 0.0);
    sync.push(0, part(11.0), 0.0);  // twice
    EXPECT_EQ(sync.late(), 1u);
    EXPECT_FALSE(sync.pop(1e9));
    sync.push(1, part(10.5), 0.0);
    const double times[] = {10.0, 10.5};
    for (const double t : times) {
        const auto epoch = sync.pop(0.0);
        ASSERT_TRUE(epoch);
        EXPECT_DOUBLE_EQ(epoch->time.tow, t);
        EXPECT_EQ(epoch->present, 1u);
    }
    EXPECT_FALSE(sync.pop(1e9));
    sync.close(1);
    const auto last = sync.pop(0.0);
    ASSERT_TRUE(last);
    EXPECT_DOUBLE_EQ(last->time.tow, 11.0);
}

}  // namespace

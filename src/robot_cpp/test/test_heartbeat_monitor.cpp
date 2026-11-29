#include <gtest/gtest.h>

#include "robot_cpp/services/heartbeat_monitor.hpp"

namespace robot_cpp::services {

TEST(HeartbeatMonitorTest, AcceptsContinuousSequence) {
    HeartbeatMonitor monitor;

    EXPECT_TRUE(monitor.observe(1));
    EXPECT_TRUE(monitor.observe(2));
    EXPECT_TRUE(monitor.observe(3));

    EXPECT_EQ(monitor.received_count(), 3U);
}

TEST(HeartbeatMonitorTest, DetectsDiscontinuity) {
    HeartbeatMonitor monitor;

    EXPECT_TRUE(monitor.observe(1));
    EXPECT_FALSE(monitor.observe(3));
}

TEST(HeartbeatMonitorTest, RecoversAfterDiscontinuity) {
    HeartbeatMonitor monitor;

    EXPECT_TRUE(monitor.observe(1));
    EXPECT_FALSE(monitor.observe(3));
    EXPECT_TRUE(monitor.observe(4));
}

}  // namespace robot_cpp::services

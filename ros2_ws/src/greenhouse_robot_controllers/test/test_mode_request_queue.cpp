// Review bug 4 (2026-12-22): every request is written once, with a 0 after it.
#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "mode_request_queue.hpp"

using greenhouse_robot_controllers::ModeRequestQueue;

namespace
{
std::vector<double> cycles(ModeRequestQueue & q, int n) {std::vector<double> v; for (int i = 0; i < n; ++i) {v.push_back(q.next());} return v;}
}  // namespace

TEST(ModeRequestQueue, EachRequestOnceWithAZeroAfterIt)
{
  ModeRequestQueue q; EXPECT_EQ(q.next(), 0.0);
  EXPECT_TRUE(q.push(5)); EXPECT_TRUE(q.push(1)); EXPECT_TRUE(q.push(1));
  EXPECT_EQ(cycles(q, 8), (std::vector<double>{5, 0, 1, 0, 1, 0, 0, 0}));
}
TEST(ModeRequestQueue, HoldDropsWhatWasWaiting)
{
  ModeRequestQueue q; q.push(1); q.push(3); q.push(2);
  EXPECT_EQ(cycles(q, 4), (std::vector<double>{2, 0, 0, 0})) << "a homing that was still waiting must not start after HOLD";
}
TEST(ModeRequestQueue, NonsenseIsRefused)
{
  ModeRequestQueue q;
  for (double v : {0.0, 6.0, -1.0, 2.5, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {EXPECT_FALSE(q.push(v)) << v;}
  EXPECT_EQ(q.next(), 0.0);
  for (size_t i = 0; i < ModeRequestQueue::kMax; ++i) {EXPECT_TRUE(q.push(1));}
  EXPECT_FALSE(q.push(1)); EXPECT_TRUE(q.push(2)) << "HOLD always gets in";
}

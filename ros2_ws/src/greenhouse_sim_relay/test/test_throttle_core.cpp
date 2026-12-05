#include <gtest/gtest.h>

#include "../src/throttle_core.hpp"

using greenhouse_sim_relay::parseRoute;
using greenhouse_sim_relay::RateGate;

TEST(Route, ParsesInOutRate)
{
  const auto r = parseRoute("/clock:/clock_py:250");
  EXPECT_EQ(r.in, "/clock");
  EXPECT_EQ(r.out, "/clock_py");
  EXPECT_DOUBLE_EQ(r.max_hz, 250.0);
}

TEST(Route, RejectsMalformed)
{
  EXPECT_THROW(parseRoute("/clock:/clock_py"), std::invalid_argument);
  EXPECT_THROW(parseRoute("/clock:/clock:100"), std::invalid_argument);
  EXPECT_THROW(parseRoute("/a:/b:0"), std::invalid_argument);
  EXPECT_THROW(parseRoute("/a:/b:x"), std::invalid_argument);
  EXPECT_THROW(parseRoute("/a:/b:1:2"), std::invalid_argument);
}

TEST(RateGate, OneKilohertzInputGivesTheCap)
{
  RateGate g(100.0);
  int n = 0;
  for (int i = 0; i < 1000; ++i) {n += g.pass(i * 0.001);}      // 1 s of 1 kHz input
  EXPECT_GE(n, 99);
  EXPECT_LE(n, 101);
}

TEST(RateGate, SlowerInputPassesUnchanged)
{
  RateGate g(100.0);
  int n = 0;
  for (int i = 0; i < 50; ++i) {n += g.pass(i * 0.02);}         // 50 Hz input
  EXPECT_EQ(n, 50);
}

TEST(RateGate, InputAtTheCapIsNotHalvedByJitter)
{
  RateGate g(250.0);
  int n = 0;
  for (int i = 0; i < 250; ++i) {n += g.pass(i * 0.004 + ((i % 2) ? 0.00002 : -0.00002));}
  EXPECT_EQ(n, 250);
}

#include <gtest/gtest.h>

#include <random>
#include <vector>

#include "greenhouse_robot_hardware/protocol.hpp"
#include "greenhouse_robot_hardware/kinematics.hpp"

using namespace gh_hw;

TEST(Protocol, Crc16CcittFalseCheckValue)
{
  const uint8_t s[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  EXPECT_EQ(crc16_ccitt(s, sizeof(s)), 0x29B1);   // catalogue check value of CRC-16/CCITT-FALSE
}

TEST(Protocol, CobsRoundTripAndNoZeroInside)
{
  std::mt19937 rng(7);
  for (size_t n : {1u, 2u, 253u, 254u, 255u, 256u, 400u, 508u}) {
    for (int rep = 0; rep < 20; ++rep) {
      std::vector<uint8_t> in(n), enc(n + n / 254 + 2), dec(n + 8);
      for (auto & b : in) {b = static_cast<uint8_t>(rng() % 4 == 0 ? 0 : rng());}
      const size_t k = cobs_encode(in.data(), n, enc.data());
      ASSERT_EQ(enc[k - 1], 0);
      for (size_t i = 0; i + 1 < k; ++i) {ASSERT_NE(enc[i], 0) << "zero inside a COBS frame";}
      const size_t m = cobs_decode(enc.data(), k - 1, dec.data(), dec.size());
      ASSERT_EQ(m, n);
      ASSERT_TRUE(std::equal(in.begin(), in.end(), dec.begin()));
    }
  }
}

TEST(Protocol, CommandAndStateRoundTripThroughSplitter)
{
  CommandMsg c; c.host_time_us = 123456789012ull; c.t_exec_us = 987654321ull; c.mode = ModeRequest::HOME_ARM;
  for (int i = 0; i < kNumAxes; ++i) {c.axis[i].ref = 0.1f * i - 0.2f; c.axis[i].ref_dot = -0.01f * i; c.axis[i].cmd = AxisCmd::TRACK;}
  StateMsg s; s.esp_time_us = 42; s.status = ST_ENABLED | ST_POS_VALID_ARM; s.fault_code = F_STEP_LOSS_ELBOW;
  s.axis[ELBOW].steps = -123456; s.axis[ELBOW].counts = 98765; s.axis[ELBOW].pos = -1.25f; s.wheel_counts[1] = 7; s.gyro[2] = 0.5f;

  uint8_t stream[2 * kMaxFrame]; size_t n = encode_frame(c, 11, stream); n += encode_frame(s, 12, stream + n);
  int got = 0; FrameSplitter sp; uint8_t buf[kMaxPacket];
  // feed in awkward chunks, as a UART would deliver them
  for (size_t i = 0; i < n; i += 7) {
    sp.feed(stream + i, std::min<size_t>(7, n - i), [&](const uint8_t * f, size_t k) {
      Packet p; ASSERT_TRUE(decode_frame(f, k, buf, p));
      if (got == 0) {
        CommandMsg d; ASSERT_TRUE(parse(p, d)); EXPECT_EQ(p.seq, 11);
        EXPECT_EQ(d.host_time_us, c.host_time_us); EXPECT_EQ(d.t_exec_us, c.t_exec_us); EXPECT_EQ(d.mode, ModeRequest::HOME_ARM);
        for (int i2 = 0; i2 < kNumAxes; ++i2) {EXPECT_FLOAT_EQ(d.axis[i2].ref, c.axis[i2].ref); EXPECT_EQ(d.axis[i2].cmd, AxisCmd::TRACK);}
        StateMsg wrong; EXPECT_FALSE(parse(p, wrong));
      } else {
        StateMsg d; ASSERT_TRUE(parse(p, d)); EXPECT_EQ(p.seq, 12);
        EXPECT_EQ(d.status, s.status); EXPECT_EQ(d.fault_code, s.fault_code); EXPECT_EQ(d.axis[ELBOW].steps, -123456);
        EXPECT_EQ(d.axis[ELBOW].counts, 98765); EXPECT_FLOAT_EQ(d.axis[ELBOW].pos, -1.25f); EXPECT_EQ(d.wheel_counts[1], 7);
        EXPECT_FLOAT_EQ(d.gyro[2], 0.5f);
      }
      ++got;
    });
  }
  EXPECT_EQ(got, 2);
}

TEST(Protocol, CorruptionIsRejected)
{
  StateMsg s; s.esp_time_us = 1; uint8_t f[kMaxFrame], buf[kMaxPacket];
  const size_t n = encode_frame(s, 3, f);
  int rejected = 0;
  for (size_t i = 0; i + 1 < n; ++i) {               // flip one bit in every byte (keep it non-zero)
    uint8_t g[kMaxFrame]; std::copy(f, f + n, g); g[i] ^= 0x10; if (g[i] == 0) {continue;}
    Packet p; StateMsg d;
    if (!decode_frame(g, n - 1, buf, p) || !parse(p, d)) {++rejected;}
  }
  EXPECT_GE(rejected, static_cast<int>(n) - 3);      // CRC-16 catches all single-bit errors
  Packet p; EXPECT_FALSE(decode_frame(f, 3, buf, p)); // truncated
}

// Review 2026-12-22 (N2): the splitter passes frames up to kMaxFrame bytes, the packet buffer holds kMaxPacket. Line noise without a zero byte must not write past it.
TEST(Protocol, ALongCorruptFrameNeverWritesPastThePacketBuffer)
{
  std::mt19937 rng(3); int longest = 0;
  for (size_t n = kMaxPacket - 4; n <= kMaxFrame; ++n) {
    for (int rep = 0; rep < 50; ++rep) {
      std::vector<uint8_t> f(n), buf(kMaxPacket + 64, 0xA5);
      for (auto & b : f) {b = static_cast<uint8_t>(1 + rng() % 254);}
      for (size_t i = 0; i < n; i += 255) {f[i] = static_cast<uint8_t>(n - i >= 255 ? 0xFF : n - i);}   // valid block codes: the whole frame decodes
      Packet p; EXPECT_FALSE(decode_frame(f.data(), n, buf.data(), p));
      int past = 0; for (size_t i = kMaxPacket; i < buf.size(); ++i) {past += buf[i] != 0xA5;}
      longest = std::max(longest, past);
    }
  }
  EXPECT_EQ(longest, 0) << "bytes written behind the 512-byte buffer";
}

TEST(Protocol, SE1_KingpinCountsAndOkBitRoundTrip)
{
  StateMsg m; m.kingpin_counts[0] = 1234; m.kingpin_counts[1] = 4095; m.status = ST_KINGPIN_OK;
  uint8_t f[kMaxFrame], buf[kMaxPacket]; const size_t n = encode_frame(m, 7, f); ASSERT_GT(n, 0u);
  FrameSplitter sp; StateMsg out; bool got = false;
  sp.feed(f, n, [&](const uint8_t * fr, size_t k) {Packet p; got = decode_frame(fr, k, buf, p) && parse(p, out);});
  ASSERT_TRUE(got); EXPECT_EQ(out.kingpin_counts[0], 1234); EXPECT_EQ(out.kingpin_counts[1], 4095); EXPECT_TRUE(out.status & ST_KINGPIN_OK);
  EXPECT_NEAR(kingpin_angle(0, kingpin_counts(0, 0.3)), 0.3, 2 * M_PI / (kKingpinCpr * kKingpinGear));
}

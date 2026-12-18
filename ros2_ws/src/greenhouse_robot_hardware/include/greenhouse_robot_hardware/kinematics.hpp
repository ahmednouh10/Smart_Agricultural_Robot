// Host-side helpers shared by the SystemInterface and the tests: steering linkage table, clock-offset estimate.
#pragma once
#include <cmath>
#include <cstdint>

#include "greenhouse_robot_hardware/hw_config.hpp"

namespace gh_hw
{

// Single-track (Ackermann centre) angle of a kingpin pair; same formula as steering_linkage.bicycle() and the
// DifferentialEffortController (steering_mode nut).
inline double single_track(double dl, double dr)
{
  const double tl = std::tan(dl), tr = std::tan(dr);
  return (std::fabs(tl + tr) > 1e-9 && tl * tr > 0) ? std::atan(2 * tl * tr / (tl + tr)) : 0.5 * (dl + dr);
}

// piecewise-linear y(x) on a strictly increasing x table, clamped at the ends
inline double interp(const double * x, const double * y, int n, double v)
{
  if (v <= x[0]) {return y[0];}
  if (v >= x[n - 1]) {return y[n - 1];}
  int lo = 0, hi = n - 1;
  while (hi - lo > 1) {const int m = (lo + hi) / 2; (x[m] <= v ? lo : hi) = m;}
  const double t = (v - x[lo]) / (x[hi] - x[lo]);
  return y[lo] + t * (y[hi] - y[lo]);
}
inline double nut_from_single_track(double delta) {return interp(kSteerSingleTrack, kSteerNut, kSteerTableN, delta);}
inline double left_from_nut(double s) {return interp(kSteerNut, kSteerLeft, kSteerTableN, s);}
inline double right_from_nut(double s) {return interp(kSteerNut, kSteerRight, kSteerTableN, s);}

// calibrated kingpin angle [rad] from a steering-angle encoder's raw counts (k: 0 right, 1 left; gear = encoder turns per kingpin turn;
// absolute within one encoder turn). Shared by the firmware core, the Pi and the simulation.
inline double kingpin_angle(int k, int32_t counts)
{
  if (!kHasKingpinEncoders) {return 0.0;}
  int32_t c = (counts - kKingpinZero[k]) % kKingpinCpr; if (c >= kKingpinCpr / 2) {c -= kKingpinCpr;} else if (c < -kKingpinCpr / 2) {c += kKingpinCpr;}
  return kKingpinDir[k] * c * 2.0 * M_PI / (kKingpinCpr * kKingpinGear);
}
// raw counts (0..cpr-1) an ideal encoder gives for a kingpin angle (fake ESP32, tests, simulation)
inline int32_t kingpin_counts(int k, double angle)
{
  if (!kHasKingpinEncoders) {return 0;}
  const int32_t c = kKingpinZero[k] + static_cast<int32_t>(std::lround(kKingpinDir[k] * angle * kKingpinGear * kKingpinCpr / (2.0 * M_PI)));
  return ((c % kKingpinCpr) + kKingpinCpr) % kKingpinCpr;
}

// NTP-style clock offset (esp - host) from COMMAND/STATE round trips: keep the sample with the smallest round-trip
// delay among the last N (its offset error is at most half that delay).
class ClockSync
{
public:
  static constexpr int N = 64;
  static constexpr double kMaxOneWay = 1000.0;   // us, longest believable travel time of a command (frame time + USB poll)
  // t1 host send, t2 esp receive, t3 esp send, t4 host receive [us]
  void add(uint64_t t1, uint64_t t2, uint64_t t3, uint64_t t4)
  {
    if (t1 == 0 || t4 < t1 || t3 < t2) {return;}
    const double delay = static_cast<double>(t4 - t1) - static_cast<double>(t3 - t2);
    d_[i_] = delay; f_[i_] = static_cast<double>(t2) - static_cast<double>(t1); i_ = (i_ + 1) % N; n_ = n_ < N ? n_ + 1 : N;
    int b = 0; for (int k = 1; k < n_; ++k) {if (d_[k] < d_[b]) {b = k;}}
    best_delay_ = d_[b];
    // The way back includes up to 10 ms in which STATE waits in the serial buffer for the next read(), so half of the round trip is not the one-way
    // time (step 5: the estimate was up to 5 ms wrong, depending on the phase of the two 100 Hz loops). A command does not wait: its fastest trip counts.
    double f = f_[0]; for (int k = 1; k < n_; ++k) {f = f_[k] < f ? f_[k] : f;}
    offset_ = f - (0.5 * best_delay_ < kMaxOneWay ? 0.5 * best_delay_ : kMaxOneWay);
  }
  bool valid() const {return n_ > 0;}
  int samples() const {return n_;}
  double offset_us() const {return offset_;}
  double delay_us() const {return best_delay_;}
  void reset() {n_ = 0; i_ = 0;}

private:
  double d_[N]{}, f_[N]{}; int n_ = 0, i_ = 0; double offset_ = 0.0, best_delay_ = 0.0;
};

}  // namespace gh_hw

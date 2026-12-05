// ArmOwnership: exactly one commander of arm_controller at a time (INTERFACES.md section 4, BT_DESIGN.md 4.4).
// Pure C++ (no ROS), thread-safe. States: Idle, PlannedMotion, ServoActive, Cancelling, Halted, Homing.
#pragma once
#include <cstdint>
#include <mutex>
#include <string>

namespace greenhouse_bt
{

enum class ArmState { Idle, PlannedMotion, ServoActive, Cancelling, Halted, Homing };

const char * toString(ArmState s);

class ArmOwnership
{
public:
  struct Grant
  {
    bool ok = false;
    bool retry = false;          // true: the arm is Cancelling, ask again (a cancel is still in flight)
    std::uint64_t token = 0;
    std::string why;             // set when !ok
  };

  // Idle -> PlannedMotion. Clears the at-pre-cut flag (any other motion start invalidates it).
  Grant acquirePlanned();
  // Idle -> ServoActive, only when the at-pre-cut flag is set (a successful MoveToPreCut and nothing since).
  Grant acquireServo();
  // Idle -> Homing.
  Grant acquireHoming();
  // PlannedMotion | ServoActive | Homing | Cancelling -> Idle, only when the token is the current owner's.
  // A stale token (after halt() or a newer owner) is ignored and returns false.
  bool release(std::uint64_t token);
  // PlannedMotion | ServoActive | Homing -> Cancelling (a cancel request is in flight). Token must match.
  bool markCancelling(std::uint64_t token);
  // any -> Halted (SafeStop). Invalidates every token.
  void halt();
  // Halted -> Idle (operator reset). Returns false in any other state.
  bool resetFromHalted();

  void setAtPreCut(bool v);
  bool atPreCut() const;
  ArmState state() const;
  std::uint64_t owner() const;

private:
  Grant deny(const std::string & why, bool retry = false) const;
  mutable std::mutex m_;
  ArmState state_ = ArmState::Idle;
  std::uint64_t owner_ = 0;
  std::uint64_t next_token_ = 1;
  bool at_precut_ = false;
};

}  // namespace greenhouse_bt

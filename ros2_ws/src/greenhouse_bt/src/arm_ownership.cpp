#include "greenhouse_bt/arm_ownership.hpp"

namespace greenhouse_bt
{

const char * toString(ArmState s)
{
  switch (s) {
    case ArmState::Idle: return "Idle";
    case ArmState::PlannedMotion: return "PlannedMotion";
    case ArmState::ServoActive: return "ServoActive";
    case ArmState::Cancelling: return "Cancelling";
    case ArmState::Halted: return "Halted";
    case ArmState::Homing: return "Homing";
  }
  return "?";
}

ArmOwnership::Grant ArmOwnership::deny(const std::string & why, bool retry) const
{
  Grant g;
  g.ok = false;
  g.retry = retry;
  g.why = "arm ownership: " + why + " (state " + toString(state_) + ")";
  return g;
}

ArmOwnership::Grant ArmOwnership::acquirePlanned()
{
  std::lock_guard<std::mutex> lk(m_);
  if (state_ == ArmState::Cancelling) {return deny("planned motion requested while a cancel is in flight", true);}
  if (state_ != ArmState::Idle) {return deny("planned motion requested but the arm is not idle");}
  state_ = ArmState::PlannedMotion;
  owner_ = next_token_++;
  at_precut_ = false;
  Grant g;
  g.ok = true;
  g.token = owner_;
  return g;
}

ArmOwnership::Grant ArmOwnership::acquireServo()
{
  std::lock_guard<std::mutex> lk(m_);
  if (state_ == ArmState::Cancelling) {return deny("servo requested while a cancel is in flight", true);}
  if (state_ != ArmState::Idle) {return deny("servo requested but the arm is not idle");}
  if (!at_precut_) {return deny("servo requested but the arm is not at the pre-cut pose");}
  state_ = ArmState::ServoActive;
  owner_ = next_token_++;
  Grant g;
  g.ok = true;
  g.token = owner_;
  return g;
}

ArmOwnership::Grant ArmOwnership::acquireHoming()
{
  std::lock_guard<std::mutex> lk(m_);
  if (state_ != ArmState::Idle) {return deny("homing requested but the arm is not idle");}
  state_ = ArmState::Homing;
  owner_ = next_token_++;
  at_precut_ = false;
  Grant g;
  g.ok = true;
  g.token = owner_;
  return g;
}

bool ArmOwnership::release(std::uint64_t token)
{
  std::lock_guard<std::mutex> lk(m_);
  if (token == 0 || token != owner_) {return false;}
  if (state_ != ArmState::PlannedMotion && state_ != ArmState::ServoActive &&
    state_ != ArmState::Homing && state_ != ArmState::Cancelling)
  {
    return false;
  }
  state_ = ArmState::Idle;
  owner_ = 0;
  return true;
}

bool ArmOwnership::markCancelling(std::uint64_t token)
{
  std::lock_guard<std::mutex> lk(m_);
  if (token == 0 || token != owner_) {return false;}
  if (state_ != ArmState::PlannedMotion && state_ != ArmState::ServoActive && state_ != ArmState::Homing) {
    return false;
  }
  state_ = ArmState::Cancelling;
  return true;
}

void ArmOwnership::halt()
{
  std::lock_guard<std::mutex> lk(m_);
  state_ = ArmState::Halted;
  owner_ = 0;
  at_precut_ = false;
}

bool ArmOwnership::resetFromHalted()
{
  std::lock_guard<std::mutex> lk(m_);
  if (state_ != ArmState::Halted) {return false;}
  state_ = ArmState::Idle;
  owner_ = 0;
  return true;
}

void ArmOwnership::setAtPreCut(bool v)
{
  std::lock_guard<std::mutex> lk(m_);
  at_precut_ = v;
}

bool ArmOwnership::atPreCut() const
{
  std::lock_guard<std::mutex> lk(m_);
  return at_precut_;
}

ArmState ArmOwnership::state() const
{
  std::lock_guard<std::mutex> lk(m_);
  return state_;
}

std::uint64_t ArmOwnership::owner() const
{
  std::lock_guard<std::mutex> lk(m_);
  return owner_;
}

}  // namespace greenhouse_bt

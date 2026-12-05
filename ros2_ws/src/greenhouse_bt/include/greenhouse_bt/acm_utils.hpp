// Allowed-collision-matrix helpers on the moveit_msgs message (no moveit_core link needed).
// Why: a diff PlanningScene REPLACES the whole ACM when entry_names is not empty (board O1, verified in setPlanningSceneDiffMsg),
// so ScopedAllowOctomap always sends the complete matrix: the saved original with a few entries changed.
#pragma once
#include <string>
#include <vector>

#include "moveit_msgs/msg/allowed_collision_matrix.hpp"

namespace greenhouse_bt
{

constexpr const char * kOctomapName = "<octomap>";  // PlanningScene::OCTOMAP_NS

// Set the (name, other) entries symmetric to `value`. Adds missing names (new rows/columns default to false).
void setAllowed(
  moveit_msgs::msg::AllowedCollisionMatrix & acm, const std::string & name,
  const std::vector<std::string> & others, bool value);

// Names (other than itself) that are allowed against `name`: explicit entries and default entries.
std::vector<std::string> allowedAgainst(const moveit_msgs::msg::AllowedCollisionMatrix & acm, const std::string & name);

// Set every entry of `name` (explicit and default) to false.
void clearAllowed(moveit_msgs::msg::AllowedCollisionMatrix & acm, const std::string & name);

// Same names in the same order and identical values (used to prove "restored == saved original").
bool sameMatrix(const moveit_msgs::msg::AllowedCollisionMatrix & a, const moveit_msgs::msg::AllowedCollisionMatrix & b);

// Split "a;b,c" into ["a","b","c"].
std::vector<std::string> splitLinks(const std::string & s);

}  // namespace greenhouse_bt

#include "greenhouse_bt/acm_utils.hpp"

#include <algorithm>
#include <cstddef>

namespace greenhouse_bt
{

namespace
{
using Acm = moveit_msgs::msg::AllowedCollisionMatrix;

int indexOf(const Acm & acm, const std::string & n)
{
  for (std::size_t i = 0; i < acm.entry_names.size(); ++i) {
    if (acm.entry_names[i] == n) {return static_cast<int>(i);}
  }
  return -1;
}

// Make the matrix square and consistent before we edit it (a malformed message must not crash the executor).
void normalise(Acm & acm)
{
  const std::size_t n = acm.entry_names.size();
  acm.entry_values.resize(n);
  for (auto & row : acm.entry_values) {row.enabled.resize(n, false);}
  acm.default_entry_values.resize(acm.default_entry_names.size(), false);
}

int ensure(Acm & acm, const std::string & n)
{
  normalise(acm);
  int i = indexOf(acm, n);
  if (i >= 0) {return i;}
  acm.entry_names.push_back(n);
  for (auto & row : acm.entry_values) {row.enabled.push_back(false);}
  moveit_msgs::msg::AllowedCollisionEntry e;
  e.enabled.assign(acm.entry_names.size(), false);
  acm.entry_values.push_back(e);
  return static_cast<int>(acm.entry_names.size()) - 1;
}
}  // namespace

void setAllowed(Acm & acm, const std::string & name, const std::vector<std::string> & others, bool value)
{
  for (const auto & o : others) {
    const int a = ensure(acm, name);
    const int b = ensure(acm, o);
    acm.entry_values[a].enabled[b] = value;
    acm.entry_values[b].enabled[a] = value;
  }
}

std::vector<std::string> allowedAgainst(const Acm & acm, const std::string & name)
{
  std::vector<std::string> out;
  const int a = indexOf(acm, name);
  if (a >= 0 && static_cast<std::size_t>(a) < acm.entry_values.size()) {
    const auto & row = acm.entry_values[a].enabled;
    for (std::size_t j = 0; j < acm.entry_names.size() && j < row.size(); ++j) {
      if (row[j] && static_cast<int>(j) != a) {out.push_back(acm.entry_names[j]);}
    }
    if (row.size() > static_cast<std::size_t>(a) && row[a]) {out.push_back(name);}
  }
  for (std::size_t i = 0; i < acm.default_entry_names.size() && i < acm.default_entry_values.size(); ++i) {
    if (acm.default_entry_names[i] == name && acm.default_entry_values[i]) {out.push_back("<default>");}
  }
  // column check: another row may allow `name` without the symmetric entry (a malformed matrix is still unsafe)
  if (a >= 0) {
    for (std::size_t i = 0; i < acm.entry_values.size(); ++i) {
      const auto & row = acm.entry_values[i].enabled;
      if (static_cast<int>(i) != a && static_cast<std::size_t>(a) < row.size() && row[a] &&
        std::find(out.begin(), out.end(), acm.entry_names[i]) == out.end())
      {
        out.push_back(acm.entry_names[i]);
      }
    }
  }
  return out;
}

void clearAllowed(Acm & acm, const std::string & name)
{
  normalise(acm);
  const int a = indexOf(acm, name);
  if (a >= 0) {
    std::fill(acm.entry_values[a].enabled.begin(), acm.entry_values[a].enabled.end(), false);
    for (auto & row : acm.entry_values) {row.enabled[a] = false;}
  }
  for (std::size_t i = 0; i < acm.default_entry_names.size(); ++i) {
    if (acm.default_entry_names[i] == name) {acm.default_entry_values[i] = false;}
  }
}

bool sameMatrix(const Acm & a, const Acm & b)
{
  if (a.entry_names != b.entry_names) {return false;}
  if (a.entry_values.size() != b.entry_values.size()) {return false;}
  for (std::size_t i = 0; i < a.entry_values.size(); ++i) {
    if (a.entry_values[i].enabled != b.entry_values[i].enabled) {return false;}
  }
  return a.default_entry_names == b.default_entry_names && a.default_entry_values == b.default_entry_values;
}

std::vector<std::string> splitLinks(const std::string & s)
{
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (c == ';' || c == ',' || c == ' ') {
      if (!cur.empty()) {out.push_back(cur);}
      cur.clear();
    } else {
      cur.push_back(c);
    }
  }
  if (!cur.empty()) {out.push_back(cur);}
  return out;
}

}  // namespace greenhouse_bt

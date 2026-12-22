// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef FRICTION_COMPENSATION_CONTROLLER__EFFORT_REFERENCE_HPP_
#define FRICTION_COMPENSATION_CONTROLLER__EFFORT_REFERENCE_HPP_
#include <array>
#include <cmath>
#include <cstdint>

namespace friction_compensation_controller
{
struct EffortReference
{
  std::array<double, 6> values{};
  int64_t stamp_ns{0};
  uint64_t sequence{0};
};

inline bool valid_effort_reference(const EffortReference & reference)
{
  for (double value : reference.values) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return reference.stamp_ns > 0;
}

class EffortReferenceGate
{
public:
  // RT owner consumes one message once, for all six joints together. A gate
  // closure or stale/invalid input also consumes it, preventing later replay.
  std::array<double, 6> consume(
    const EffortReference & reference, int64_t now_ns,
    int64_t period_ns, bool enabled)
  {
    if (reference.sequence <= consumed_) {
      return {};
    }
    consumed_ = reference.sequence;
    const auto age = now_ns - reference.stamp_ns;
    if (!enabled || !valid_effort_reference(reference) || period_ns <= 0 || age < 0 ||
      age > period_ns)
    {
      return {};
    }
    return reference.values;
  }

private:
  uint64_t consumed_{0};
};
}  // namespace friction_compensation_controller

#endif  // FRICTION_COMPENSATION_CONTROLLER__EFFORT_REFERENCE_HPP_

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

#ifndef FRICTION_COMPENSATION_CONTROLLER__POSITION_VELOCITY_OBSERVER_HPP_
#define FRICTION_COMPENSATION_CONTROLLER__POSITION_VELOCITY_OBSERVER_HPP_
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

namespace friction_compensation_controller
{
// Fixed storage, no allocation in update. Estimates the centre of a trailing
// window, NOT current velocity: callers must account for age at reversals.
class PositionVelocityObserver
{
public:
  static constexpr size_t joints = 6;
  static constexpr size_t capacity = 256;
  using Position = std::array<double, joints>;
  enum class Status
  {
    Warming,
    Valid,
    InvalidInput,
    ClockReset,
    Gap,
    Capacity
  };
  struct Result
  {
    bool valid = false;
    double age = std::numeric_limits<double>::quiet_NaN();
    Position velocity{}, recent_displacement{};
    Status status = Status::Warming;
    Result() {velocity.fill(std::numeric_limits<double>::quiet_NaN());}
  };
  explicit PositionVelocityObserver(double window = .05, double maximum_gap = .05)
  : window_(window), gap_(maximum_gap)
  {
    if (!std::isfinite(window) || !std::isfinite(maximum_gap) || window <= 0. ||
      maximum_gap <= 0.)
    {
      throw std::invalid_argument("Invalid position velocity observer settings");
    }
  }
  void reset()
  {
    first_ = 0;
    size_ = 0;
  }
  Result update(double stamp, const Position & q)
  {
    Result out;
    bool finite = std::isfinite(stamp);
    for (double x : q) {
      finite = finite && std::isfinite(x);
    }
    if (!finite) {
      reset();
      out.status = Status::InvalidInput;
      return out;
    }
    if (size_ && stamp <= at(size_ - 1).t) {
      reset();
      out.status = Status::ClockReset;
      return out;
    }
    if (size_ && stamp - at(size_ - 1).t > gap_) {
      reset();
      out.status = Status::Gap;
    }
    // Seconds converted from ROS nanoseconds may round either way at an exact
    // sample boundary. Avoid alternating between five and six ticks of travel
    // at 400 Hz. This tolerance only applies to selecting history samples.
    constexpr double clock_resolution = 1e-6;
    while (size_ > 1 && stamp - at(1).t >= window_ - clock_resolution) {
      pop();
    }
    if (size_ == capacity) {
      reset();
      out.status = Status::Capacity;
      return out;
    }
    samples_[(first_ + size_) % capacity] = {stamp, q};
    ++size_;
    if (size_ < 5 || stamp - at(0).t < .9 * window_) {
      return out;
    }
    double mean = 0.;
    for (size_t i = 0; i < size_; ++i) {
      mean += at(i).t - stamp;
    }
    mean /= size_;
    double denominator = 0.;
    Position numerator{};
    size_t recent = 0;
    for (size_t i = 0; i < size_; ++i) {
      const double x = at(i).t - stamp - mean;
      denominator += x * x;
      if (stamp - at(i).t >= .0125 - clock_resolution) {
        recent = i;
      }
      for (size_t j = 0; j < joints; ++j) {
        numerator[j] += x * (at(i).q[j] - q[j]);
      }
    }
    if (denominator <= 1e-14) {
      return out;
    }
    for (size_t j = 0; j < joints; ++j) {
      out.velocity[j] = numerator[j] / denominator;
      out.recent_displacement[j] = q[j] - at(recent).q[j];
    }
    out.valid = true;
    out.status = Status::Valid;
    out.age = -mean;
    return out;
  }

private:
  struct Sample
  {
    double t = 0.;
    Position q{};
  };
  std::array<Sample, capacity> samples_{};
  double window_, gap_;
  size_t first_ = 0, size_ = 0;
  const Sample & at(size_t i) const {return samples_[(first_ + i) % capacity];}
  void pop()
  {
    first_ = (first_ + 1) % capacity;
    --size_;
  }
};
}  // namespace friction_compensation_controller
#endif  // FRICTION_COMPENSATION_CONTROLLER__POSITION_VELOCITY_OBSERVER_HPP_

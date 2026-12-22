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

#ifndef FRICTION_COMPENSATION_CONTROLLER__FRICTION_TABLE_HPP_
#define FRICTION_COMPENSATION_CONTROLLER__FRICTION_TABLE_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace friction_compensation_controller
{

// All vectors are built once at configuration. The two axes of the table are
// |velocity| and the signed, static arm gravity at the current configuration.
// Each direction has its own table (speed-major) and four low-speed harmonics.
struct FrictionTable
{
  struct Direction
  {
    std::vector<double> table, ripple;
  };
  std::vector<double> speeds, gravity;
  Direction positive, negative;
  double fraction = 0.;

  void validate() const
  {
    const auto finite = [](const auto & values)
      {
        return std::all_of(values.begin(), values.end(),
                 [](double v) {return std::isfinite(v);});
      };
    const auto increasing = [&](const auto & values)
      {
        return finite(values) &&
               std::adjacent_find(values.begin(), values.end(),
                 [](double x, double y) {return x >= y;}) == values.end();
      };
    if (speeds.size() < 2 || speeds.front() <= 0. || !increasing(speeds) || gravity.empty() ||
      !increasing(gravity) || !std::isfinite(fraction) || fraction < 0. || fraction > 1.)
    {
      throw std::invalid_argument("Invalid speed, gravity or compensation fraction");
    }
    for (const auto * d : {&positive, &negative}) {
      if (d->table.size() != speeds.size() * gravity.size() || d->ripple.size() != 8 ||
        !finite(d->table) || !finite(d->ripple) ||
        std::any_of(d->table.begin(), d->table.end(), [](double v) {return v < 0.;}))
      {
        throw std::invalid_argument("Invalid directional friction coefficients");
      }
    }
  }

  double magnitude(double q, double velocity, double g) const
  {
    if (!std::isfinite(q) || !std::isfinite(velocity) || !std::isfinite(g)) {
      return 0.;
    }
    const auto & direction = velocity > 0. ? positive : negative;
    const double speed = std::abs(velocity);
    const auto v = bracket(speeds, speed);
    const auto load = bracket(gravity, g);
    const auto row = [&](size_t i)
      {
        const auto offset = i * gravity.size();
        return load.mix(direction.table[offset + load.lo], direction.table[offset + load.hi]);
      };
    const double mean = v.mix(row(v.lo), row(v.hi));
    if (speed >= .3) {
      return mean;
    }
    const auto & r = direction.ripple;
    const double phase = 99. * q;
    const double low = std::min(1., (.3 - speed) / .2);
    const double high = std::clamp((.07 - speed) / .03, 0., 1.);
    const double ripple = low * (r[0] * std::cos(phase) + r[1] * std::sin(phase) +
      r[2] * std::cos(2. * phase) + r[3] * std::sin(2. * phase) +
      r[4] * std::cos(4. * phase) + r[5] * std::sin(4. * phase)) +
      high * (r[6] * std::cos(20. * phase) + r[7] * std::sin(20. * phase));
    return mean + std::clamp(ripple, -.25 * mean, .25 * mean);
  }

private:
  struct Interval
  {
    size_t lo, hi;
    double u;
    double mix(double x, double y) const {return x + (y - x) * u;}
  };

  static Interval bracket(const std::vector<double> & axis, double x)
  {
    const auto last = axis.size() - 1;
    if (x <= axis.front()) {
      return {0, 0, 0.};
    }
    if (x >= axis.back()) {
      return {last, last, 0.};
    }
    const size_t hi = std::lower_bound(axis.begin(), axis.end(), x) - axis.begin();
    return {hi - 1, hi, (x - axis[hi - 1]) / (axis[hi] - axis[hi - 1])};
  }
};

// A zero-mean sinusoid with immediate attenuation and a gradual return at rest.
class RestDither
{
public:
  double update(double amplitude, double frequency, double velocity, double dt, bool enabled)
  {
    if (!enabled || !(amplitude > 0. && amplitude <= 2.4) ||
      (frequency != 5. && frequency != 10.) || !std::isfinite(velocity) ||
      !(dt > 0. && dt <= .02))
    {
      reset();
      return 0.;
    }
    constexpr double full_speed = .003, cut_off_speed = .020, ramp_seconds = .5;
    constexpr double two_pi = 6.2831853071795864769;
    const double x = std::clamp(
      (std::abs(velocity) - full_speed) / (cut_off_speed - full_speed), 0., 1.);
    envelope_ = std::min(1. - x * x * (3. - 2. * x), envelope_ + dt / ramp_seconds);
    phase_ = std::fmod(phase_ + two_pi * frequency * dt, two_pi);
    return amplitude * envelope_ * std::sin(phase_);
  }

  void reset()
  {
    phase_ = 0.;
    envelope_ = 0.;
  }

private:
  double phase_ = 0., envelope_ = 0.;
};

// The fitted quantity describes sliding. Do not use a target position error
// to guess a direction at rest. The short displacement vetoes a stale sign
// from the trailing velocity estimate at stops and reversals.
class MotionAssistance
{
public:
  double update(
    double magnitude, double fraction, double velocity, double recent_displacement,
    double dt, bool enabled)
  {
    if (!enabled || !std::isfinite(magnitude) || !std::isfinite(fraction) ||
      !std::isfinite(velocity) || !std::isfinite(recent_displacement) ||
      !(dt > 0. && dt <= .02) || std::abs(velocity) <= .0008 ||
      velocity * recent_displacement <= 0.)
    {
      reset();
      return 0.;
    }
    // Require sustained motion on entry. An isolated encoder step can
    // otherwise look like low speed throughout the displacement window.
    if (velocity * duration_ < 0.) {
      reset();
    }
    duration_ = std::copysign(std::min(.04, std::abs(duration_) + dt), velocity);
    if (std::abs(duration_) <= .02) {
      return 0.;
    }
    const double u = std::clamp((std::abs(velocity) - .0008) / .0024, 0., 1.);
    const double gain = u * u * (3. - 2. * u);
    // Allow gradual engagement, immediate release. Never store a torque or a
    // direction-dependent offset to apply when motion has stopped.
    scale_ = std::copysign(std::min(gain, std::abs(scale_) + dt / .025), velocity);
    return fraction * magnitude * scale_;
  }

  void reset()
  {
    scale_ = 0.;
    duration_ = 0.;
  }

private:
  double scale_ = 0., duration_ = 0.;
};

}  // namespace friction_compensation_controller

#endif  // FRICTION_COMPENSATION_CONTROLLER__FRICTION_TABLE_HPP_

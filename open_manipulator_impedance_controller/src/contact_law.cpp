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

#include "joint_contact_controller/contact_law.hpp"
#include <osqp.h>
#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace omy_contact
{
namespace
{
// For a fixed acceleration a the optimal slack is its distance to [soft_lo, soft_hi].
// Eliminate it exactly. The remaining strictly convex problem has six box-constrained
// variables and a piecewise quadratic cost. No heap allocation in the control loop.
bool solve_reduced(
  const Matrix & h, const Vector & g, const Vector & lo, const Vector & hi,
  const Vector & soft_lo, const Vector & soft_hi, const Settings & s,
  Vector & a, Result & out)
{
  const double w = s.error_slack_weight;
  Vector x = a.cwiseMax(lo).cwiseMin(hi);
  for (int pass = 0; pass < std::min(12, s.solver_iterations); ++pass) {
    // Exact coordinate minimizers identify the active bounds and slack signs.
    // Continue from the sweep, never from an unverified active-set solution.
    for (int i = 0; i < 6; ++i) {
      const double d = h(i, i);
      double y = x[i] - (h.row(i).dot(x) + g[i]) / d;
      const double edge = std::clamp(y, soft_lo[i], soft_hi[i]);
      if (edge != y) {
        y = edge + d / (d + w) * (y - edge);
      }
      x[i] = std::clamp(y, lo[i], hi[i]);
    }
    Matrix system = h;
    Vector rhs = -g;
    for (int i = 0; i < 6; ++i) {
      if (x[i] == lo[i] || x[i] == hi[i]) {
        rhs -= system.col(i) * x[i];
        system.row(i).setZero();
        system.col(i).setZero();
        system(i, i) = 1.;
        rhs[i] = x[i];
      } else if (x[i] < soft_lo[i] || x[i] > soft_hi[i]) {
        system(i, i) += w;
        rhs[i] += w * std::clamp(x[i], soft_lo[i], soft_hi[i]);
      }
    }
    const Eigen::LDLT<Matrix> factor(system);
    if (factor.info() != Eigen::Success || !factor.isPositive()) {
      return false;
    }
    Vector candidate = factor.solve(rhs);
    if (!candidate.allFinite()) {
      return false;
    }
    candidate = candidate.cwiseMax(lo).cwiseMin(hi);
    const Vector excess = candidate - candidate.cwiseMax(soft_lo).cwiseMin(soft_hi);
    Vector residual = h * candidate + g + w * excess;
    if (!residual.allFinite()) {
      return false;
    }
    // KKT stationarity for the original cost, including one-sided bound reactions.
    for (int i = 0; i < 6; ++i) {
      if ((candidate[i] == lo[i] && residual[i] > 0.) ||
        (candidate[i] == hi[i] && residual[i] < 0.))
      {
        residual[i] = 0.;
      }
    }
    if (residual.lpNorm<Eigen::Infinity>() <= s.solver_tolerance) {
      a = candidate;
      out.reduced_solve = true;
      out.iterations = pass + 1;
      out.solver_status = OSQP_SOLVED;
      out.dual_residual = residual.lpNorm<Eigen::Infinity>();
      out.primal_residual = 0.;
      out.error_slack = excess.cwiseAbs();
      return true;
    }
  }
  return false;
}
}  // namespace

struct ContactLaw::Solver
{
  OSQPWorkspace * work{nullptr};
  std::array<c_float, 27> p{};
  std::array<c_int, 27> pi{};
  std::array<c_int, 13> pp{};
  std::array<c_float, 36> a{};
  std::array<c_int, 36> ai{};
  std::array<c_int, 13> ap{};
  std::array<c_float, 12> gradient{}, primal{};
  std::array<c_float, 24> lower{}, upper{}, dual{};
  csc P{}, A{};
  ~Solver()
  {
    if (work) {
      osqp_cleanup(work);
    }
  }
  bool setup(const Settings & s)
  {
    int k = 0;
    for (int col = 0; col < 12; ++col) {
      pp[col] = k;
      if (col < 6) {
        for (int row = 0; row <= col; ++row) {
          pi[k] = row;
          p[k++] = row == col ? 1. : 0.;
        }
      } else {
        pi[k] = col;
        p[k++] = s.error_slack_weight;
      }
    }
    pp[12] = k;
    k = 0;
    for (int col = 0; col < 12; ++col) {
      ap[col] = k;
      const int j = col % 6;
      ai[k] = col;
      a[k++] = 1.;
      ai[k] = 12 + j;
      a[k++] = col < 6 ? 1. : -1.;
      ai[k] = 18 + j;
      a[k++] = -1.;
    }
    ap[12] = k;
    P.m = 12;
    P.n = 12;
    P.nz = -1;
    P.nzmax = 27;
    P.p = pp.data();
    P.i = pi.data();
    P.x = p.data();
    A.m = 24;
    A.n = 12;
    A.nz = -1;
    A.nzmax = 36;
    A.p = ap.data();
    A.i = ai.data();
    A.x = a.data();
    lower.fill(-OSQP_INFTY);
    upper.fill(OSQP_INFTY);
    for (int i = 6; i < 12; ++i) {
      lower[i] = 0.;
    }
    OSQPData data{};
    data.n = 12;
    data.m = 24;
    data.P = &P;
    data.A = &A;
    data.q = gradient.data();
    data.l = lower.data();
    data.u = upper.data();
    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = 0;
    settings.polish = 0;
    settings.warm_start = 1;
    settings.adaptive_rho = 1;
    settings.adaptive_rho_interval = 25;
    settings.max_iter = s.solver_iterations;
    settings.eps_abs = s.solver_tolerance;
    settings.eps_rel = 0.;
    settings.check_termination = 5;
    return osqp_setup(&work, &data, &settings) == 0;
  }
};

ContactLaw::ContactLaw() = default;
ContactLaw::~ContactLaw() = default;

bool ContactLaw::configure(const Settings & s)
{
  active_ = false;
  for (const auto * v : {&s.stiffness, &s.damping, &s.inner_stiffness, &s.inner_damping,
      &s.task_limit, &s.correction_limit, &s.motion_limit, &s.nominal_error})
  {
    if (!v->allFinite() || (v->array() < 0.).any()) {
      return false;
    }
  }
  if ((s.inner_stiffness.array() <= 0.).any() || (s.inner_damping.array() <= 0.).any() ||
    (s.motion_limit.array() <= 0.).any() || (s.correction_limit.array() <= 0.).any() ||
    (s.nominal_error.array() <= 0.).any() || !std::isfinite(s.error_slack_weight) ||
    s.error_slack_weight <= 0. || !std::isfinite(s.max_period) || s.max_period <= 0. ||
    s.max_period > .05 || !std::isfinite(s.solver_tolerance) || s.solver_tolerance <= 0. ||
    s.solver_tolerance > .001 || s.solver_iterations < 1 || s.solver_iterations > 10000)
  {
    return false;
  }
  auto candidate = std::make_unique<Solver>();
  if (!candidate->setup(s)) {
    return false;
  }
  settings_ = s;
  solver_ = std::move(candidate);
  return true;
}

bool ContactLaw::activate(const Vector & q, const Vector & v)
{
  active_ = false;
  if (!solver_ || !q.allFinite() || !v.allFinite()) {
    return false;
  }
  position_ = q;
  velocity_ = v;
  solver_->primal.fill(0.);
  solver_->dual.fill(0.);
  if (osqp_warm_start(solver_->work, solver_->primal.data(), solver_->dual.data()) != 0) {
    return false;
  }
  active_ = true;
  return true;
}

bool ContactLaw::step(
  const Vector & q, const Vector & v, const Vector & goal,
  const Matrix & inertia, const Vector & coriolis, double dt, Result & out,
  const Vector & feedforward)
{
  out = Result{};
  if (!active_ || !q.allFinite() || !v.allFinite() || !goal.allFinite() ||
    !inertia.allFinite() || !coriolis.allFinite() || !feedforward.allFinite() ||
    !std::isfinite(dt) || dt < 1e-5 || dt > settings_.max_period ||
    (inertia - inertia.transpose()).norm() > 1e-7)
  {
    out.failure = 1;
    return false;
  }
  Eigen::LDLT<Matrix> mass(inertia);
  if (mass.info() != Eigen::Success || !mass.isPositive() || mass.vectorD().minCoeff() < 1e-8) {
    out.failure = 1;
    return false;
  }
  const auto & s = settings_;
  const Vector raw_task =
    s.stiffness.cwiseProduct(goal - position_) - s.damping.cwiseProduct(velocity_);
  const Vector task = raw_task.cwiseMax(-s.task_limit).cwiseMin(s.task_limit);
  const Vector common = task + coriolis + feedforward;
  // Gravity is already compensated at the actual pose by the base controller.
  // The nominal equation is M*a+C=common, hence a_free=M^-1*(task+feedforward).
  const Vector free_acceleration = mass.solve(task + feedforward);
  const Matrix weight = inertia / (inertia.trace() / 6.);
  const Vector gradient = -weight * free_acceleration;
  const Vector predicted_actual = q + dt * v;
  const Vector error0 = position_ + dt * velocity_ - predicted_actual;
  out.predicted_error = error0;
  const Vector b =
    s.inner_stiffness.cwiseProduct(error0) + s.inner_damping.cwiseProduct(velocity_ - v);
  const Vector coefficient = dt * dt * s.inner_stiffness + dt * s.inner_damping;
  Vector lo, hi;
  for (int i = 0; i < 6; ++i) {
    lo[i] = std::max({(-s.correction_limit[i] - b[i]) / coefficient[i],
          (-s.motion_limit[i] - common[i] - b[i]) / coefficient[i]});
    hi[i] = std::min({(s.correction_limit[i] - b[i]) / coefficient[i],
          (s.motion_limit[i] - common[i] - b[i]) / coefficient[i]});
    if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i] > hi[i]) {
      out.failure = 2;
      return false;
    }
  }
  const Vector soft_lo = (-s.nominal_error - error0) / (dt * dt);
  const Vector soft_hi = (s.nominal_error - error0) / (dt * dt);
  if (!soft_lo.allFinite() || !soft_hi.allFinite() || !gradient.allFinite() ||
    !free_acceleration.allFinite())
  {
    out.failure = 1;
    return false;
  }
  const auto start = std::chrono::steady_clock::now();
  Vector a = free_acceleration;
  const bool solved = solve_full(
    weight, gradient, lo, hi, soft_lo, soft_hi, free_acceleration, a, out);
  out.solve_time_s =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  if (!solved) {
    return false;
  }
  out.error_slack *= dt * dt;
  // Remove only solver-level roundoff, not an after-the-fact torque saturation.
  a = a.cwiseMax(lo).cwiseMin(hi);
  out.acceleration = a;
  out.task = common;
  out.correction = b + coefficient.cwiseProduct(a);
  out.effort = out.task + out.correction;
  const Vector next_velocity = velocity_ + dt * a;
  const Vector next_position = position_ + dt * next_velocity;
  if (!out.effort.allFinite() || !next_position.allFinite() || !next_velocity.allFinite()) {
    out.failure = 3;
    return false;
  }
  position_ = next_position;
  velocity_ = next_velocity;
  out.nominal_position = position_;
  out.nominal_velocity = velocity_;
  return true;
}

// Preserve the normal OSQP path. Switch formulations if its iteration budget runs out.
bool ContactLaw::solve_full(
  const Matrix & weight, const Vector & gradient, const Vector & lo, const Vector & hi,
  const Vector & soft_lo, const Vector & soft_hi, const Vector & free_acceleration,
  Vector & a, Result & out)
{
  const auto & s = settings_;
  for (int i = 0; i < 6; ++i) {
    solver_->lower[i] = lo[i];
    solver_->upper[i] = hi[i];
    solver_->upper[12 + i] = soft_hi[i];
    solver_->upper[18 + i] = -soft_lo[i];
    solver_->gradient[i] = gradient[i];
  }
  int k = 0;
  for (int col = 0; col < 6; ++col) {
    for (int row = 0; row <= col; ++row) {
      solver_->p[k++] = weight(row, col);
    }
  }
  if (osqp_update_P(solver_->work, solver_->p.data(), nullptr, 27) != 0 ||
    osqp_update_lin_cost(solver_->work, solver_->gradient.data()) != 0 ||
    osqp_update_bounds(solver_->work, solver_->lower.data(), solver_->upper.data()) != 0)
  {
    out.failure = 3;
    return false;
  }
  // A contact reversal can make the previous dual iterate a poor warm start.
  // Retry at most once from a feasible point of THIS QP, never from an old torque.
  int total_iterations = 0;
  for (int attempt = 0; attempt < 2; ++attempt) {
    if (osqp_solve(solver_->work) != 0) {
      out.failure = 3;
      return false;
    }
    total_iterations += solver_->work->info->iter;
    out.solver_status = solver_->work->info->status_val;
    out.primal_residual = solver_->work->info->pri_res;
    out.dual_residual = solver_->work->info->dua_res;
    if (attempt == 0 && out.solver_status == OSQP_MAX_ITER_REACHED &&
      solve_reduced(weight, gradient, lo, hi, soft_lo, soft_hi, s, a, out))
    {
      out.iterations += total_iterations;
      return true;
    }
    if (out.solver_status != OSQP_MAX_ITER_REACHED || attempt == 1) {
      break;
    }
    solver_->dual.fill(0.);
    for (int i = 0; i < 6; ++i) {
      const double initial = std::clamp(free_acceleration[i], lo[i], hi[i]);
      solver_->primal[i] = initial;
      solver_->primal[6 + i] =
        std::max({0., initial - solver_->upper[12 + i], -initial - solver_->upper[18 + i]});
    }
    // In OSQP 0.6 a warm start and a rho update both retain MAX_ITER_REACHED.
    // Reload the identical cost to reset solve status so the second call also
    // checks its approximate termination criteria when it exhausts its budget.
    if (osqp_update_lin_cost(solver_->work, solver_->gradient.data()) != 0 ||
      osqp_update_rho(solver_->work, 0.1) != 0 ||
      osqp_warm_start(solver_->work, solver_->primal.data(), solver_->dual.data()) != 0)
    {
      out.failure = 3;
      return false;
    }
  }
  out.iterations = total_iterations;
  const double residual_tolerance = 10. * s.solver_tolerance;
  if ((out.solver_status != OSQP_SOLVED && out.solver_status != OSQP_SOLVED_INACCURATE) ||
    !std::isfinite(solver_->work->info->pri_res) ||
    !std::isfinite(solver_->work->info->dua_res) ||
    solver_->work->info->pri_res > residual_tolerance ||
    solver_->work->info->dua_res > residual_tolerance)
  {
    out.failure = 3;
    return false;
  }
  for (int i = 0; i < 6; ++i) {
    a[i] = solver_->work->solution->x[i];
    out.error_slack[i] = solver_->work->solution->x[6 + i];
    const double slack = solver_->work->solution->x[6 + i];
    if (slack < -residual_tolerance ||
      a[i] - slack > solver_->upper[12 + i] + residual_tolerance ||
      -a[i] - slack > solver_->upper[18 + i] + residual_tolerance)
    {
      out.failure = 3;
      return false;
    }
  }
  if (!a.allFinite() || !out.error_slack.allFinite() ||
    (a.array() < lo.array() - 10. * s.solver_tolerance).any() ||
    (a.array() > hi.array() + 10. * s.solver_tolerance).any())
  {
    out.failure = 3;
    return false;
  }
  return true;
}
}  // namespace omy_contact

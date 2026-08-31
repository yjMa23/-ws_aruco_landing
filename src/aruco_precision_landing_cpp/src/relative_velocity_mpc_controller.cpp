// Copyright 2026 user
// SPDX-License-Identifier: Apache-2.0

#include "aruco_precision_landing_cpp/relative_velocity_mpc_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <OsqpEigen/Constants.hpp>
#include <osqp/osqp.h>

namespace aruco_precision_landing_cpp
{
namespace
{

bool positive_finite(double value)
{
  return std::isfinite(value) && value > 0.0;
}

struct CscStorage
{
  OSQPCscMatrix matrix{};
  std::vector<OSQPFloat> values;
  std::vector<OSQPInt> row_indices;
  std::vector<OSQPInt> column_pointers;

  void assign(const Eigen::SparseMatrix<double> & source)
  {
    Eigen::SparseMatrix<double> compressed = source;
    compressed.makeCompressed();
    values.resize(static_cast<std::size_t>(compressed.nonZeros()));
    row_indices.resize(static_cast<std::size_t>(compressed.nonZeros()));
    column_pointers.resize(static_cast<std::size_t>(compressed.cols() + 1));
    for (Eigen::Index index = 0; index < compressed.nonZeros(); ++index) {
      values[static_cast<std::size_t>(index)] = static_cast<OSQPFloat>(compressed.valuePtr()[index]);
      row_indices[static_cast<std::size_t>(index)] = static_cast<OSQPInt>(compressed.innerIndexPtr()[index]);
    }
    for (Eigen::Index index = 0; index <= compressed.cols(); ++index) {
      column_pointers[static_cast<std::size_t>(index)] =
        static_cast<OSQPInt>(compressed.outerIndexPtr()[index]);
    }
    OSQPCscMatrix_set_data(
      &matrix,
      static_cast<OSQPInt>(compressed.rows()),
      static_cast<OSQPInt>(compressed.cols()),
      static_cast<OSQPInt>(compressed.nonZeros()),
      values.data(), row_indices.data(), column_pointers.data());
  }
};

RelativeMpcStatus map_status(OSQPInt status)
{
  switch (status) {
    case OSQP_SOLVED: return RelativeMpcStatus::kSolved;
    case OSQP_SOLVED_INACCURATE: return RelativeMpcStatus::kSolvedInaccurate;
    case OSQP_PRIMAL_INFEASIBLE:
    case OSQP_PRIMAL_INFEASIBLE_INACCURATE: return RelativeMpcStatus::kPrimalInfeasible;
    case OSQP_DUAL_INFEASIBLE:
    case OSQP_DUAL_INFEASIBLE_INACCURATE: return RelativeMpcStatus::kDualInfeasible;
    case OSQP_MAX_ITER_REACHED: return RelativeMpcStatus::kMaximumIterations;
    case OSQP_TIME_LIMIT_REACHED: return RelativeMpcStatus::kTimeLimit;
    case OSQP_NON_CVX: return RelativeMpcStatus::kNonConvex;
    default: return RelativeMpcStatus::kSolverError;
  }
}

}  // namespace

class RelativeVelocityMpcController::Impl
{
public:
  explicit Impl(RelativeVelocityMpcParameters parameters)
  : parameters_(std::move(parameters))
  {
    validate_parameters();
    const std::size_t horizon = static_cast<std::size_t>(parameters_.horizon_steps);
    state_offset_ = 0U;
    input_offset_ = 2U * (horizon + 1U);
    variable_count_ = input_offset_ + 2U * horizon;
    initial_row_ = 0U;
    dynamics_row_ = 2U;
    velocity_row_ = dynamics_row_ + 2U * horizon;
    increment_row_ = velocity_row_ + 2U * horizon;
    constraint_count_ = increment_row_ + 2U * horizon;
    build_hessian();
    build_constraint_matrix();
    gradient_.assign(variable_count_, 0.0);
    lower_bounds_.assign(constraint_count_, 0.0);
    upper_bounds_.assign(constraint_count_, 0.0);
  }

  ~Impl() {cleanup();}

  void validate_parameters() const
  {
    if (!positive_finite(parameters_.sample_period_s) ||
      parameters_.horizon_steps < 2 || parameters_.horizon_steps > 200 ||
      !parameters_.position_weights.allFinite() ||
      (parameters_.position_weights.array() < 0.0).any() ||
      !parameters_.terminal_position_weights.allFinite() ||
      (parameters_.terminal_position_weights.array() < 0.0).any() ||
      !parameters_.relative_velocity_weights.allFinite() ||
      (parameters_.relative_velocity_weights.array() <= 0.0).any() ||
      !parameters_.velocity_increment_weights.allFinite() ||
      (parameters_.velocity_increment_weights.array() < 0.0).any() ||
      !positive_finite(parameters_.maximum_velocity_mps) ||
      !positive_finite(parameters_.maximum_velocity_increment_mps) ||
      parameters_.maximum_iterations <= 0 ||
      !positive_finite(parameters_.absolute_tolerance) ||
      !positive_finite(parameters_.relative_tolerance) ||
      !positive_finite(parameters_.time_limit_s))
    {
      throw std::invalid_argument("relative_velocity_mpc parameters are invalid");
    }
  }

  std::size_t state_index(std::size_t step, std::size_t component) const
  {
    return state_offset_ + 2U * step + component;
  }

  std::size_t input_index(std::size_t step, std::size_t component) const
  {
    return input_offset_ + 2U * step + component;
  }

  void build_hessian()
  {
    const std::size_t horizon = static_cast<std::size_t>(parameters_.horizon_steps);
    std::vector<Eigen::Triplet<double>> triplets;
    for (std::size_t step = 0; step <= horizon; ++step) {
      const Eigen::Vector2d & weights =
        step == horizon ? parameters_.terminal_position_weights : parameters_.position_weights;
      for (std::size_t component = 0; component < 2U; ++component) {
        triplets.emplace_back(
          static_cast<Eigen::Index>(state_index(step, component)),
          static_cast<Eigen::Index>(state_index(step, component)),
          2.0 * weights[static_cast<Eigen::Index>(component)]);
      }
    }
    for (std::size_t step = 0; step < horizon; ++step) {
      for (std::size_t component = 0; component < 2U; ++component) {
        const double increment_weight =
          parameters_.velocity_increment_weights[static_cast<Eigen::Index>(component)];
        const double increment_contributions = step + 1U < horizon ? 2.0 : 1.0;
        const double diagonal = 2.0 * (
          parameters_.relative_velocity_weights[static_cast<Eigen::Index>(component)] +
          increment_contributions * increment_weight);
        triplets.emplace_back(
          static_cast<Eigen::Index>(input_index(step, component)),
          static_cast<Eigen::Index>(input_index(step, component)), diagonal);
        if (step > 0U && increment_weight > 0.0) {
          const auto previous = static_cast<Eigen::Index>(input_index(step - 1U, component));
          const auto current = static_cast<Eigen::Index>(input_index(step, component));
          triplets.emplace_back(previous, current, -2.0 * increment_weight);
          triplets.emplace_back(current, previous, -2.0 * increment_weight);
        }
      }
    }
    hessian_.resize(
      static_cast<Eigen::Index>(variable_count_), static_cast<Eigen::Index>(variable_count_));
    hessian_.setFromTriplets(triplets.begin(), triplets.end());
    hessian_.makeCompressed();

    std::vector<Eigen::Triplet<double>> upper;
    for (int column = 0; column < hessian_.outerSize(); ++column) {
      for (Eigen::SparseMatrix<double>::InnerIterator entry(hessian_, column); entry; ++entry) {
        if (entry.row() <= entry.col()) {
          upper.emplace_back(entry.row(), entry.col(), entry.value());
        }
      }
    }
    hessian_upper_.resize(hessian_.rows(), hessian_.cols());
    hessian_upper_.setFromTriplets(upper.begin(), upper.end());
    hessian_upper_.makeCompressed();
  }

  void build_constraint_matrix()
  {
    const std::size_t horizon = static_cast<std::size_t>(parameters_.horizon_steps);
    std::vector<Eigen::Triplet<double>> triplets;
    for (std::size_t component = 0; component < 2U; ++component) {
      triplets.emplace_back(
        static_cast<Eigen::Index>(initial_row_ + component),
        static_cast<Eigen::Index>(state_index(0U, component)), 1.0);
    }
    for (std::size_t step = 0; step < horizon; ++step) {
      for (std::size_t component = 0; component < 2U; ++component) {
        const std::size_t row = dynamics_row_ + 2U * step + component;
        triplets.emplace_back(
          static_cast<Eigen::Index>(row),
          static_cast<Eigen::Index>(state_index(step + 1U, component)), 1.0);
        triplets.emplace_back(
          static_cast<Eigen::Index>(row),
          static_cast<Eigen::Index>(state_index(step, component)), -1.0);
        triplets.emplace_back(
          static_cast<Eigen::Index>(row),
          static_cast<Eigen::Index>(input_index(step, component)), parameters_.sample_period_s);
      }
    }
    for (std::size_t step = 0; step < horizon; ++step) {
      for (std::size_t component = 0; component < 2U; ++component) {
        triplets.emplace_back(
          static_cast<Eigen::Index>(velocity_row_ + 2U * step + component),
          static_cast<Eigen::Index>(input_index(step, component)), 1.0);
        const std::size_t row = increment_row_ + 2U * step + component;
        triplets.emplace_back(
          static_cast<Eigen::Index>(row),
          static_cast<Eigen::Index>(input_index(step, component)), 1.0);
        if (step > 0U) {
          triplets.emplace_back(
            static_cast<Eigen::Index>(row),
            static_cast<Eigen::Index>(input_index(step - 1U, component)), -1.0);
        }
      }
    }
    constraint_matrix_.resize(
      static_cast<Eigen::Index>(constraint_count_), static_cast<Eigen::Index>(variable_count_));
    constraint_matrix_.setFromTriplets(triplets.begin(), triplets.end());
    constraint_matrix_.makeCompressed();
  }

  bool input_valid(const RelativeVelocityMpcInput & input) const
  {
    return input.relative_position_xy.allFinite() && input.deck_velocity_xy.allFinite() &&
           input.previous_velocity_command_xy.allFinite() && positive_finite(input.dt_s) &&
           std::abs(input.dt_s - parameters_.sample_period_s) <= 1.0e-6;
  }

  void update_vectors(const RelativeVelocityMpcInput & input)
  {
    const std::size_t horizon = static_cast<std::size_t>(parameters_.horizon_steps);
    std::fill(gradient_.begin(), gradient_.end(), static_cast<OSQPFloat>(0.0));
    std::fill(lower_bounds_.begin(), lower_bounds_.end(), static_cast<OSQPFloat>(-OsqpEigen::INFTY));
    std::fill(upper_bounds_.begin(), upper_bounds_.end(), static_cast<OSQPFloat>(OsqpEigen::INFTY));

    for (std::size_t step = 0; step < horizon; ++step) {
      for (std::size_t component = 0; component < 2U; ++component) {
        const Eigen::Index axis = static_cast<Eigen::Index>(component);
        gradient_[input_index(step, component)] = static_cast<OSQPFloat>(
          -2.0 * parameters_.relative_velocity_weights[axis] * input.deck_velocity_xy[axis]);
      }
    }
    for (std::size_t component = 0; component < 2U; ++component) {
      const Eigen::Index axis = static_cast<Eigen::Index>(component);
      gradient_[input_index(0U, component)] += static_cast<OSQPFloat>(
        -2.0 * parameters_.velocity_increment_weights[axis] *
        input.previous_velocity_command_xy[axis]);
      const auto value = static_cast<OSQPFloat>(input.relative_position_xy[axis]);
      lower_bounds_[initial_row_ + component] = value;
      upper_bounds_[initial_row_ + component] = value;
    }
    for (std::size_t step = 0; step < horizon; ++step) {
      for (std::size_t component = 0; component < 2U; ++component) {
        const Eigen::Index axis = static_cast<Eigen::Index>(component);
        const auto rhs = static_cast<OSQPFloat>(
          parameters_.sample_period_s * input.deck_velocity_xy[axis]);
        lower_bounds_[dynamics_row_ + 2U * step + component] = rhs;
        upper_bounds_[dynamics_row_ + 2U * step + component] = rhs;
        lower_bounds_[velocity_row_ + 2U * step + component] =
          static_cast<OSQPFloat>(-parameters_.maximum_velocity_mps);
        upper_bounds_[velocity_row_ + 2U * step + component] =
          static_cast<OSQPFloat>(parameters_.maximum_velocity_mps);
        const double center = step == 0U ? input.previous_velocity_command_xy[axis] : 0.0;
        lower_bounds_[increment_row_ + 2U * step + component] = static_cast<OSQPFloat>(
          step == 0U ? center - parameters_.maximum_velocity_increment_mps :
          -parameters_.maximum_velocity_increment_mps);
        upper_bounds_[increment_row_ + 2U * step + component] = static_cast<OSQPFloat>(
          step == 0U ? center + parameters_.maximum_velocity_increment_mps :
          parameters_.maximum_velocity_increment_mps);
      }
    }
  }

  void cleanup()
  {
    if (solver_ != nullptr) {
      osqp_cleanup(solver_);
      solver_ = nullptr;
    }
    initialized_ = false;
    have_warm_start_ = false;
    last_primal_.clear();
    last_dual_.clear();
  }

  bool initialize()
  {
    cleanup();
    if (std::string(osqp_version()) != "1.0.0") {
      return false;
    }
    update_vectors(RelativeVelocityMpcInput{});
    p_storage_.assign(hessian_upper_);
    a_storage_.assign(constraint_matrix_);
    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = 0;
    settings.allocate_solution = 1;
    settings.warm_starting = parameters_.warm_start_enabled ? 1 : 0;
    settings.max_iter = static_cast<OSQPInt>(parameters_.maximum_iterations);
    settings.eps_abs = static_cast<OSQPFloat>(parameters_.absolute_tolerance);
    settings.eps_rel = static_cast<OSQPFloat>(parameters_.relative_tolerance);
    settings.time_limit = static_cast<OSQPFloat>(parameters_.time_limit_s);
    settings.polishing = 0;
    const OSQPInt status = osqp_setup(
      &solver_, &p_storage_.matrix, gradient_.data(), &a_storage_.matrix,
      lower_bounds_.data(), upper_bounds_.data(),
      static_cast<OSQPInt>(constraint_count_), static_cast<OSQPInt>(variable_count_), &settings);
    initialized_ = status == 0 && solver_ != nullptr;
    return initialized_;
  }

  RelativeVelocityMpcResult solve(const RelativeVelocityMpcInput & input)
  {
    RelativeVelocityMpcResult result;
    if (!initialized_ || solver_ == nullptr) {
      return result;
    }
    if (!input_valid(input)) {
      result.status = RelativeMpcStatus::kInvalidInput;
      return result;
    }
    update_vectors(input);
    if (osqp_update_data_vec(
        solver_, gradient_.data(), lower_bounds_.data(), upper_bounds_.data()) != 0)
    {
      result.status = RelativeMpcStatus::kSolverError;
      return result;
    }
    if (parameters_.warm_start_enabled && have_warm_start_) {
      if (osqp_warm_start(solver_, last_primal_.data(), last_dual_.data()) == 0) {
        result.warm_start_applied = true;
      } else {
        osqp_cold_start(solver_);
      }
    } else {
      osqp_cold_start(solver_);
    }
    result.solver_called = true;
    const auto start = std::chrono::steady_clock::now();
    const OSQPInt solve_status = osqp_solve(solver_);
    const auto end = std::chrono::steady_clock::now();
    const double wall_ms = std::chrono::duration<double, std::milli>(end - start).count();
    if (solve_status != 0 || solver_->info == nullptr) {
      result.status = RelativeMpcStatus::kSolverError;
      result.solve_time_ms = wall_ms;
      return result;
    }
    result.status = map_status(solver_->info->status_val);
    result.iteration_count = static_cast<int>(solver_->info->iter);
    result.objective = static_cast<double>(solver_->info->obj_val);
    result.solve_time_ms =
      std::isfinite(solver_->info->solve_time) && solver_->info->solve_time >= 0.0 ?
      1000.0 * static_cast<double>(solver_->info->solve_time) : wall_ms;
    if (result.status != RelativeMpcStatus::kSolved || solver_->solution == nullptr ||
      solver_->solution->x == nullptr || solver_->solution->y == nullptr)
    {
      return result;
    }
    Eigen::VectorXd solution(static_cast<Eigen::Index>(variable_count_));
    for (std::size_t index = 0; index < variable_count_; ++index) {
      solution[static_cast<Eigen::Index>(index)] = solver_->solution->x[index];
    }
    if (!solution.allFinite()) {
      result.status = RelativeMpcStatus::kInvalidSolution;
      return result;
    }
    const std::size_t horizon = static_cast<std::size_t>(parameters_.horizon_steps);
    result.predicted_relative_positions.reserve(horizon + 1U);
    result.predicted_velocity_commands.reserve(horizon);
    for (std::size_t step = 0; step <= horizon; ++step) {
      result.predicted_relative_positions.push_back(
        solution.segment<2>(static_cast<Eigen::Index>(state_index(step, 0U))));
    }
    for (std::size_t step = 0; step < horizon; ++step) {
      result.predicted_velocity_commands.push_back(
        solution.segment<2>(static_cast<Eigen::Index>(input_index(step, 0U))));
    }
    result.first_velocity_command_xy = result.predicted_velocity_commands.front();
    if (!result.first_velocity_command_xy.allFinite()) {
      result.status = RelativeMpcStatus::kInvalidSolution;
      return result;
    }
    last_primal_.resize(variable_count_);
    last_dual_.resize(constraint_count_);
    for (std::size_t index = 0; index < variable_count_; ++index) {
      last_primal_[index] = solver_->solution->x[index];
    }
    for (std::size_t index = 0; index < constraint_count_; ++index) {
      last_dual_[index] = solver_->solution->y[index];
    }
    have_warm_start_ = parameters_.warm_start_enabled;
    result.success = true;
    result.fallback_required = false;
    return result;
  }

  bool initialized() const {return initialized_;}
  std::size_t variable_count() const {return variable_count_;}
  std::size_t constraint_count() const {return constraint_count_;}

  void reset()
  {
    have_warm_start_ = false;
    last_primal_.clear();
    last_dual_.clear();
    if (solver_ != nullptr) {
      osqp_cold_start(solver_);
    }
  }

  RelativeVelocityMpcParameters parameters_;
  std::size_t state_offset_{0U};
  std::size_t input_offset_{0U};
  std::size_t variable_count_{0U};
  std::size_t initial_row_{0U};
  std::size_t dynamics_row_{0U};
  std::size_t velocity_row_{0U};
  std::size_t increment_row_{0U};
  std::size_t constraint_count_{0U};
  Eigen::SparseMatrix<double> hessian_;
  Eigen::SparseMatrix<double> hessian_upper_;
  Eigen::SparseMatrix<double> constraint_matrix_;
  std::vector<OSQPFloat> gradient_;
  std::vector<OSQPFloat> lower_bounds_;
  std::vector<OSQPFloat> upper_bounds_;
  CscStorage p_storage_;
  CscStorage a_storage_;
  OSQPSolver * solver_{nullptr};
  bool initialized_{false};
  bool have_warm_start_{false};
  std::vector<OSQPFloat> last_primal_;
  std::vector<OSQPFloat> last_dual_;
};

RelativeVelocityMpcController::RelativeVelocityMpcController(
  const RelativeVelocityMpcParameters & parameters)
: impl_(std::make_unique<Impl>(parameters)) {}

RelativeVelocityMpcController::~RelativeVelocityMpcController() = default;
RelativeVelocityMpcController::RelativeVelocityMpcController(RelativeVelocityMpcController &&) noexcept = default;
RelativeVelocityMpcController & RelativeVelocityMpcController::operator=(RelativeVelocityMpcController &&) noexcept = default;

bool RelativeVelocityMpcController::initialize() {return impl_->initialize();}
RelativeVelocityMpcResult RelativeVelocityMpcController::solve(const RelativeVelocityMpcInput & input)
{return impl_->solve(input);}
void RelativeVelocityMpcController::reset() {impl_->reset();}
bool RelativeVelocityMpcController::initialized() const {return impl_->initialized();}
std::size_t RelativeVelocityMpcController::variable_count() const {return impl_->variable_count();}
std::size_t RelativeVelocityMpcController::constraint_count() const {return impl_->constraint_count();}

}  // namespace aruco_precision_landing_cpp

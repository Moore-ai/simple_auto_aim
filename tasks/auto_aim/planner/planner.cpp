#include "planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "tinympc/tiny_api.hpp"
#include "tools/ballistic_solver.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
namespace
{
bool finite_solver_result(const TinySolver * solver)
{
  return solver && solver->solution && solver->work && solver->solution->x.allFinite() &&
    solver->solution->u.allFinite() && solver->work->x.allFinite() && solver->work->u.allFinite();
}

bool valid_plan(const Plan & plan)
{
  return std::isfinite(plan.target_yaw) && std::isfinite(plan.target_pitch) &&
    std::isfinite(plan.yaw) && std::isfinite(plan.yaw_vel) && std::isfinite(plan.yaw_acc) &&
    std::isfinite(plan.pitch) && std::isfinite(plan.pitch_vel) && std::isfinite(plan.pitch_acc) &&
    plan.debug_xyza.allFinite() && std::isfinite(plan.fly_time);
}

Plan invalid_plan(const char * reason)
{
  tools::logger()->warn("[Planner] MPC plan rejected: {}", reason);
  return {};
}
}  // namespace

Planner::Planner(const std::string & config_path, ConfigScope scope)
{
  auto yaml = tools::load(config_path);
  if (scope == ConfigScope::buff_mpc) {
    const auto mpc = yaml["buff_v2"]["mpc"];
    rho_ = tools::read<double>(mpc, "rho");
    max_iter_ = tools::read<int>(mpc, "max_iter");
    setup_yaw_solver(mpc);
    setup_pitch_solver(mpc);
    return;
  }
  const auto ballistic_model =
    yaml["ballistic_model"].as<std::string>("vacuum");
  tools::BallisticSolverConfig ballistic_config;
  ballistic_config.njust_air_resistance =
    yaml["njust_air_resistance"].as<double>(ballistic_config.njust_air_resistance);
  ballistic_config.climber_air_resistance_k =
    yaml["climber_air_resistance_k"].as<double>(ballistic_config.climber_air_resistance_k);
  ballistic_solver_ = tools::make_ballistic_solver(ballistic_model, ballistic_config);
  yaw_offset_ = tools::read<double>(yaml, "yaw_offset") / 57.3;
  pitch_offset_ = tools::read<double>(yaml, "pitch_offset") / 57.3;
  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");
  if (yaml["decision_speed_enable"]) decision_speed_enable_ = yaml["decision_speed_enable"].as<bool>();
  if (yaml["extra_delay"]) extra_delay_ = yaml["extra_delay"].as<double>();
  if (yaml["speed_hysteresis"]) speed_hysteresis_ = yaml["speed_hysteresis"].as<double>();
  const auto anti_spin_requested =
    yaml["anti_spin_enable"] && yaml["anti_spin_enable"].as<bool>();
  anti_spin_enable_ = decision_speed_enable_ && anti_spin_requested;
  if (anti_spin_enable_) {
    anti_spin_fire_thresh_ = tools::read<double>(yaml, "anti_spin_fire_thresh");
    const auto wait_armor = tools::read<std::string>(yaml, "anti_spin_wait_armor");
    if (wait_armor == "low") {
      anti_spin_wait_armor_ = WaitArmorHeight::low;
    } else if (wait_armor == "high") {
      anti_spin_wait_armor_ = WaitArmorHeight::high;
    } else {
      throw std::runtime_error("anti_spin_wait_armor must be 'low' or 'high'");
    }
  }
  outpost_wait_enable_ = yaml["outpost_wait_enable"].as<bool>(false);
  if (outpost_wait_enable_) {
    const auto wait_armor = tools::read<std::string>(yaml, "outpost_wait_armor");
    if (wait_armor == "low") {
      outpost_wait_armor_ = WaitArmorHeight::low;
    } else if (wait_armor == "medium") {
      outpost_wait_armor_ = WaitArmorHeight::medium;
    } else if (wait_armor == "high") {
      outpost_wait_armor_ = WaitArmorHeight::high;
    } else {
      throw std::runtime_error("outpost_wait_armor must be 'low', 'medium' or 'high'");
    }
    outpost_wait_fire_thresh_ = tools::read<double>(yaml, "outpost_wait_fire_thresh");
  }
  if (const auto iteration_yaml = yaml["fly_time_iteration"]; iteration_yaml) {
    fly_time_iteration_enabled_ = tools::read<bool>(iteration_yaml, "enable");
    if (iteration_yaml["max_iteration"]) {
      fly_time_iteration_max_iteration_ =
        std::max(tools::read<int>(iteration_yaml, "max_iteration"), 1);
    }
    if (iteration_yaml["convergence_threshold"]) {
      fly_time_iteration_convergence_threshold_ =
        std::max(tools::read<double>(iteration_yaml, "convergence_threshold"), 0.0);
    }
  }
  if (const auto selection_yaml = yaml["armor_selection_hysteresis"]; selection_yaml) {
    ArmorSelectionHysteresisConfig selection_config;
    selection_config.enable = tools::read<bool>(selection_yaml, "enable");
    selection_config.switch_confirm_frames =
      tools::read<int>(selection_yaml, "switch_confirm_frames");
    armor_selection_hysteresis_enabled_ = selection_config.enable;
    armor_selector_ = ArmorSelectionHysteresis(selection_config);
  }
  if (decision_speed_enable_) {
    tools::logger()->info("[Planner] decision speed delay: enable=true, center={:.1f}, hyst={:.1f}, low={:.3f}, high={:.3f}",
                          decision_speed_, speed_hysteresis_, low_speed_delay_time_, high_speed_delay_time_);
  } else {
    tools::logger()->info("[Planner] decision speed delay: enable=false, fixed delay={:.3f}", extra_delay_);
  }
  if (anti_spin_requested && !anti_spin_enable_) {
    tools::logger()->warn(
      "[Planner] anti-spin disabled because decision_speed_enable=false");
  }
  rho_ = tools::read<double>(yaml, "rho");
  max_iter_ = tools::read<int>(yaml, "max_iter");

  // 读取 AIMD 自适应延迟配置
  auto aimd_yaml = yaml["aimd"];
  tools::AdaptiveDelayController::Config aimd_cfg;
  aimd_cfg.enable = aimd_yaml ? tools::read<bool>(aimd_yaml, "enable") : false;
  if (aimd_cfg.enable) {
    aimd_cfg.initial_delay = tools::read<double>(aimd_yaml, "initial_delay");
    aimd_cfg.min_delay = tools::read<double>(aimd_yaml, "min_delay");
    aimd_cfg.max_delay = tools::read<double>(aimd_yaml, "max_delay");
    aimd_cfg.add_step = tools::read<double>(aimd_yaml, "add_step");
    aimd_cfg.mul_factor = tools::read<double>(aimd_yaml, "mul_factor");
    aimd_cfg.fire_wait_threshold = tools::read<int>(aimd_yaml, "fire_wait_threshold");
    aimd_cfg.max_linear_speed = tools::read<double>(aimd_yaml, "max_linear_speed");
    aimd_cfg.max_angular_speed = tools::read<double>(aimd_yaml, "max_angular_speed");
  }
  aimd_ctrl_.init(aimd_cfg);
  aimd_enabled_ = aimd_cfg.enable;
  bullet_speed_min_ = tools::read<double>(yaml, "bullet_speed_min");
  bullet_speed_max_ = tools::read<double>(yaml, "bullet_speed_max");
  bullet_speed_default_ = tools::read<double>(yaml, "bullet_speed_default");

  // 读取机动自适应配置
  auto maneuver_yaml = yaml["maneuver_adapt"];
  if (maneuver_yaml) {
    maneuver_.enable = tools::read<bool>(maneuver_yaml, "enable");
    if (maneuver_.enable) {
      maneuver_.nis_threshold = std::max(tools::read<double>(maneuver_yaml, "nis_threshold"), 1.0);
      maneuver_.damping_factor = std::clamp(tools::read<double>(maneuver_yaml, "damping_factor"), 0.0, 1.0);
      maneuver_.ema_alpha = std::clamp(tools::read<double>(maneuver_yaml, "ema_alpha"), 0.01, 1.0);
    }
  }

  setup_yaw_solver(yaml);
  setup_pitch_solver(yaml);
}

Plan Planner::plan(const Trajectory & trajectory, double yaw0, double distance)
{
  if (!trajectory.allFinite() || !std::isfinite(yaw0) || !std::isfinite(distance)) {
    return invalid_plan("invalid reference trajectory");
  }

  // 1. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << trajectory(0, 0), trajectory(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = trajectory.block(0, 0, 2, HORIZON);
  const auto yaw_status = tiny_solve(yaw_solver_);
  if (yaw_status != 0 && !yaw_nonconvergence_logged_) {
    tools::logger()->warn(
      "[Planner] Yaw MPC did not converge: status={}, iterations={}, using finite partial solution",
      yaw_status,
      yaw_solver_ ? yaw_solver_->solution->iter : 0);
    yaw_nonconvergence_logged_ = true;
  } else if (yaw_status == 0) {
    yaw_nonconvergence_logged_ = false;
  }
  if (!finite_solver_result(yaw_solver_)) {
    tools::logger()->warn(
      "[Planner] Yaw MPC output is invalid: status={}, iterations={}", yaw_status,
      yaw_solver_ ? yaw_solver_->solution->iter : 0);
    return {};
  }

  // 2. Solve pitch
  x0 << trajectory(2, 0), trajectory(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = trajectory.block(2, 0, 2, HORIZON);
  const auto pitch_status = tiny_solve(pitch_solver_);
  if (pitch_status != 0 && !pitch_nonconvergence_logged_) {
    tools::logger()->warn(
      "[Planner] Pitch MPC did not converge: status={}, iterations={}, using finite partial solution",
      pitch_status,
      pitch_solver_ ? pitch_solver_->solution->iter : 0);
    pitch_nonconvergence_logged_ = true;
  } else if (pitch_status == 0) {
    pitch_nonconvergence_logged_ = false;
  }
  if (!finite_solver_result(pitch_solver_)) {
    tools::logger()->warn(
      "[Planner] Pitch MPC output is invalid: status={}, iterations={}", pitch_status,
      pitch_solver_ ? pitch_solver_->solution->iter : 0);
    return {};
  }

  Plan result;
  result.control = true;
  result.target_yaw = tools::limit_rad(trajectory(0, HALF_HORIZON) + yaw0);
  result.target_pitch = trajectory(2, HALF_HORIZON);
  result.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  result.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  result.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);
  result.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  result.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  result.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);
  result.distance = distance;
  result.debug_valid = true;
  if (!valid_plan(result)) return invalid_plan("non-finite MPC output");
  return result;
}

Plan Planner::plan(Target target, double bullet_speed)
{
  // 0. Check bullet speed
  if (!std::isfinite(bullet_speed)) return invalid_plan("non-finite bullet speed");
  if (bullet_speed < bullet_speed_min_ || bullet_speed > bullet_speed_max_) {
    tools::logger()->warn(
      "[Planner] Bullet speed {:.2f} outside [{:.2f}, {:.2f}], using default {:.2f}", bullet_speed,
      bullet_speed_min_, bullet_speed_max_, bullet_speed_default_);
    bullet_speed = bullet_speed_default_;
  }

  update_high_speed_state(target.state());
  const auto outpost_wait = outpost_wait_enable_ && target.outpost_state_v2().has_value();
  const auto anti_spin = anti_spin_enable_ && high_speed_state_ &&
    target.name != ArmorName::outpost && target.armor_xyza_list().size() == 4;
  auto selected_armor = outpost_wait ? select_outpost_armor(target) : -1;

  // 1. Predict fly_time
  Eigen::Vector3d xyz;
  auto min_dist = 1e10;
  if (outpost_wait) {
    xyz = outpost_wait_aim_point(target, selected_armor);
  } else if (anti_spin) {
    xyz = anti_spin_aim_point(target);
  } else {
    for (auto & xyza : target.armor_xyza_list()) {
      auto dist = xyza.head<3>().norm();
      if (dist < min_dist) {
        min_dist = dist;
        xyz = xyza.head<3>();
      }
    }
  }
  // The solver takes horizontal range and height separately.
  const auto bullet_traj = ballistic_solver_->solve(bullet_speed, xyz.head<2>().norm(), xyz.z());
  if (!bullet_traj || !std::isfinite(bullet_traj->fly_time)) {
    return invalid_plan("invalid bullet trajectory");
  }
  auto fly_time = bullet_traj->fly_time;
  if (fly_time_iteration_enabled_) {
    for (int i = 0; i < fly_time_iteration_max_iteration_; ++i) {
      auto future_target = target;
      future_target.predict(fly_time);

      Eigen::Vector3d future_xyz;
      auto future_min_dist = 1e10;
      if (outpost_wait) {
        future_xyz = outpost_wait_aim_point(future_target, selected_armor);
      } else if (anti_spin) {
        future_xyz = anti_spin_aim_point(future_target);
      } else {
        for (const auto & xyza : future_target.armor_xyza_list()) {
          const auto dist = xyza.head<3>().norm();
          if (dist < future_min_dist) {
            future_min_dist = dist;
            future_xyz = xyza.head<3>();
          }
        }
      }
      const auto future_bullet_traj =
        ballistic_solver_->solve(bullet_speed, future_xyz.head<2>().norm(), future_xyz.z());
      if (!future_bullet_traj || !std::isfinite(future_bullet_traj->fly_time)) {
        return invalid_plan("invalid iterative bullet trajectory");
      }

      const auto next_fly_time = future_bullet_traj->fly_time;
      const auto converged =
        std::abs(next_fly_time - fly_time) < fly_time_iteration_convergence_threshold_;
      fly_time = next_fly_time;
      if (converged) break;
    }
  }
  target.predict(fly_time);
  const auto target_state = target.state();
  const auto target_center_distance =
    std::hypot(target_state.center_x(), target_state.center_y());
  auto fire_target = target;
  const auto anti_spin_target_converged = !anti_spin || fire_target.convergened();
  if (!outpost_wait && !anti_spin && armor_selection_hysteresis_enabled_) {
    selected_armor = select_armor(target);
  }

  // 2. Get trajectory
  double yaw0;
  Trajectory traj;
  try {
    yaw0 = aim(target, bullet_speed, selected_armor, anti_spin)(0);
    traj = get_trajectory(target, yaw0, bullet_speed, selected_armor, anti_spin);
  } catch (const std::exception & e) {
    tools::logger()->warn("[Planner] Unsolvable target at bullet speed {:.2f}: {}", bullet_speed, e.what());
    return {};
  }
  if (!traj.allFinite() || !std::isfinite(yaw0)) return invalid_plan("non-finite reference trajectory");

  // 3. 机动自适应：NIS 高时衰减轨迹速度，使跟踪更平滑
  if (maneuver_.enable) {
    double nis = target.last_nis();
    if (std::isfinite(nis)) {
      nis_avg_ = maneuver_.ema_alpha * nis + (1.0 - maneuver_.ema_alpha) * nis_avg_;
      double alpha = std::clamp(nis_avg_ / maneuver_.nis_threshold, 0.0, 1.0);
      double damp = 1.0 - alpha * maneuver_.damping_factor;
      traj.row(1) *= damp;
      traj.row(3) *= damp;
    }
  }

  auto result = this->plan(traj, yaw0, target_center_distance);
  if (!result.control) return result;
  result.debug_xyza = debug_xyza;
  result.debug_armor_pitch = armor_mount_pitch(target.name);
  result.fly_time = fly_time;
  result.anti_spin_active = anti_spin;
  result.outpost_wait_active = outpost_wait;

  auto shoot_offset_ = 2;
  fire_target.predict(DT * shoot_offset_);
  result.fire =
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;
  if (anti_spin) {
    result.fire = result.fire && anti_spin_target_converged && anti_spin_fire_ready(fire_target);
  }
  if (outpost_wait) {
    result.fire = result.fire && outpost_wait_fire_ready(fire_target, selected_armor);
  }
  if (!valid_plan(result)) return invalid_plan("non-finite MPC output");
  return result;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) {
    armor_selector_.clear();
    aimd_ctrl_.reset();
    last_fire_advice_ = false;
    nis_avg_ = 0.0;
    return {false};
  }

  // 转速阈值延迟（带滞回）
  const auto state = target->state();
  double delay_time;
  if (decision_speed_enable_) {
    update_high_speed_state(state);
    delay_time = high_speed_state_ ? high_speed_delay_time_ : low_speed_delay_time_;
  } else {
    delay_time = extra_delay_;
  }

  // AIMD 自适应延迟
  if (aimd_enabled_) {
    double v_ang = std::abs(state.yaw_rate());
    double v_lin = std::hypot(state.velocity_x(), state.velocity_y());
    aimd_ctrl_.update(last_fire_advice_, v_lin, v_ang);
    delay_time = aimd_ctrl_.getDelay();
  }

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  auto result = plan(*target, bullet_speed);
  if (decision_speed_enable_) result.high_speed_mode = high_speed_state_;
  last_fire_advice_ = result.fire;
  return result;
}

void Planner::setup_yaw_solver(const YAML::Node & yaml)
{
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  const auto setup_status =
    tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), rho_, 2, 1, HORIZON, 0);
  if (setup_status != 0) {
    tools::logger()->error("[Planner] Failed to initialize yaw MPC solver: status={}", setup_status);
    throw std::runtime_error("failed to initialize yaw MPC solver");
  }

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  const auto bound_status = tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);
  if (bound_status != 0) {
    tools::logger()->error("[Planner] Failed to configure yaw MPC constraints: status={}", bound_status);
    throw std::runtime_error("failed to configure yaw MPC constraints");
  }

  yaw_solver_->settings->max_iter = max_iter_;
}

void Planner::setup_pitch_solver(const YAML::Node & yaml)
{
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  const auto setup_status =
    tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), rho_, 2, 1, HORIZON, 0);
  if (setup_status != 0) {
    tools::logger()->error("[Planner] Failed to initialize pitch MPC solver: status={}", setup_status);
    throw std::runtime_error("failed to initialize pitch MPC solver");
  }

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  const auto bound_status = tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);
  if (bound_status != 0) {
    tools::logger()->error("[Planner] Failed to configure pitch MPC constraints: status={}", bound_status);
    throw std::runtime_error("failed to configure pitch MPC constraints");
  }

  pitch_solver_->settings->max_iter = max_iter_;
}

int Planner::select_armor(const Target & target)
{
  std::vector<double> scores;
  for (const auto & xyza : target.armor_xyza_list()) scores.push_back(xyza.head<2>().norm());
  return armor_selector_.select(scores);
}

void Planner::update_high_speed_state(const TargetState & state)
{
  if (!decision_speed_enable_) {
    high_speed_state_ = false;
    return;
  }

  const auto speed = std::abs(state.yaw_rate());
  if (high_speed_state_) {
    if (speed < decision_speed_ - speed_hysteresis_) high_speed_state_ = false;
  } else if (speed > decision_speed_ + speed_hysteresis_) {
    high_speed_state_ = true;
  }
}

std::optional<bool> Planner::anti_spin_waits_long_axis(const Target & target) const
{
  const auto odd_is_high = target.armor_is_high(1);
  if (!odd_is_high) return std::nullopt;
  return (anti_spin_wait_armor_ == WaitArmorHeight::high) == *odd_is_high;
}

Eigen::Vector3d Planner::anti_spin_aim_point(const Target & target) const
{
  const auto state = target.state();
  const Eigen::Vector2d center(state.center_x(), state.center_y());
  const auto center_dist = center.norm();
  const auto long_axis = anti_spin_waits_long_axis(target);
  // Like outpost waiting, retain the reference height/radius until identity is known.
  const auto radius = state.radius(long_axis.value_or(false));
  const auto passing_dist = std::max(center_dist - radius, 0.0);
  const auto passing_xy = center_dist > 0.0 ? center * (passing_dist / center_dist) : center;
  const auto height = long_axis ? state.armor_height(*long_axis) : state.center_z();
  return {passing_xy.x(), passing_xy.y(), height};
}

bool Planner::anti_spin_fire_ready(const Target & target) const
{
  const auto state = target.state();
  const auto center_xy = Eigen::Vector2d(state.center_x(), state.center_y());
  const auto center_dist = center_xy.norm();
  const auto center_yaw = std::atan2(center_xy.y(), center_xy.x());
  const auto armors = target.armor_xyza_list();
  for (std::size_t id = 0; id < armors.size(); ++id) {
    const auto high = target.armor_is_high(static_cast<int>(id));
    if (!high || *high != (anti_spin_wait_armor_ == WaitArmorHeight::high)) continue;
    const auto & armor = armors[id];
    if (armor.head<2>().norm() > center_dist) continue;
    if (std::abs(tools::limit_rad(armor[3] - center_yaw)) < anti_spin_fire_thresh_) return true;
  }
  return false;
}

int Planner::select_outpost_armor(Target & target) const
{
  // Convergence alone does not guarantee that both V2 height offsets have been observed.
  if (!target.convergened() || !target.all_armor_ids_seen()) return -1;
  const auto armors = target.armor_xyza_list();
  std::array<int, OUTPOST_ARMOR_COUNT> ids{0, 1, 2};
  std::sort(ids.begin(), ids.end(), [&](int lhs, int rhs) {
    return armors[lhs].z() < armors[rhs].z();
  });
  if (armors[ids[1]].z() - armors[ids[0]].z() < 1e-6 ||
      armors[ids[2]].z() - armors[ids[1]].z() < 1e-6) {
    return -1;
  }
  if (outpost_wait_armor_ == WaitArmorHeight::low) return ids[0];
  if (outpost_wait_armor_ == WaitArmorHeight::medium) return ids[1];
  return ids[2];
}

Eigen::Vector3d Planner::outpost_wait_aim_point(const Target & target, int selected_armor) const
{
  const auto state = target.state();
  const Eigen::Vector2d center(state.center_x(), state.center_y());
  const auto center_dist = center.norm();
  const auto passing_dist = std::max(center_dist - state.radius(), 0.0);
  const auto passing_xy = center_dist > 0.0 ? center * (passing_dist / center_dist) : center;
  const auto height = selected_armor >= 0 ? target.armor_xyza_list()[selected_armor].z() :
                                          state.center_z();
  return {passing_xy.x(), passing_xy.y(), height};
}

bool Planner::outpost_wait_fire_ready(const Target & target, int selected_armor) const
{
  if (selected_armor < 0) return false;
  const auto state = target.state();
  const auto armor = target.armor_xyza_list()[selected_armor];
  const auto center_dist = std::hypot(state.center_x(), state.center_y());
  if (armor.head<2>().norm() > center_dist) return false;
  const auto center_yaw = std::atan2(state.center_y(), state.center_x());
  const auto armor_yaw = std::atan2(armor.y(), armor.x());
  return std::abs(tools::limit_rad(armor_yaw - center_yaw)) < outpost_wait_fire_thresh_;
}

Eigen::Matrix<double, 2, 1> Planner::aim(
  const Target & target, double bullet_speed, int selected_armor, bool anti_spin)
{
  Eigen::Vector3d xyz;
  double yaw;
  auto min_dist = 1e10;

  const auto outpost_wait = outpost_wait_enable_ && target.outpost_state_v2().has_value();
  if (outpost_wait) {
    const auto state = target.state();
    xyz = outpost_wait_aim_point(target, selected_armor);
    yaw = std::atan2(state.center_y(), state.center_x());
  } else if (anti_spin) {
    const auto state = target.state();
    xyz = anti_spin_aim_point(target);
    yaw = std::atan2(state.center_y(), state.center_x());
  }

  const auto armors = target.armor_xyza_list();
  if (!outpost_wait && !anti_spin && selected_armor >= 0 &&
      selected_armor < static_cast<int>(armors.size())) {
    const auto & xyza = armors[selected_armor];
    xyz = xyza.head<3>();
    yaw = xyza[3];
  } else if (!outpost_wait && !anti_spin) {
    for (const auto & xyza : armors) {
      auto dist = xyza.head<3>().norm();
      if (dist < min_dist) {
        min_dist = dist;
        xyz = xyza.head<3>();
        yaw = xyza[3];
      }
    }
  }
  debug_xyza = Eigen::Vector4d(xyz.x(), xyz.y(), xyz.z(), yaw);

  auto azim = std::atan2(xyz.y(), xyz.x());
  const auto bullet_traj = ballistic_solver_->solve(bullet_speed, xyz.head<2>().norm(), xyz.z());
  if (!bullet_traj) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset_), -bullet_traj->pitch - pitch_offset_};
}

Trajectory Planner::get_trajectory(
  Target & target, double yaw0, double bullet_speed, int selected_armor, bool anti_spin)
{
  Trajectory traj;

  target.predict(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = aim(target, bullet_speed, selected_armor, anti_spin);

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto yaw_pitch = aim(target, bullet_speed, selected_armor, anti_spin);

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto yaw_pitch_next = aim(target, bullet_speed, selected_armor, anti_spin);

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  return traj;
}

}  // namespace auto_aim

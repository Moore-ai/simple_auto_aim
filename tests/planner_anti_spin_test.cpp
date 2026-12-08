#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include "tasks/auto_aim/armor.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tools/math_tools.hpp"

namespace
{
constexpr double EPSILON = 1e-6;

bool near(double lhs, double rhs) { return std::abs(lhs - rhs) < EPSILON; }

std::filesystem::path write_test_config(
  const std::string & wait_armor, bool speed_enable = true,
  double anti_spin_fire_thresh = 0.01)
{
  static unsigned int config_id = 0;
  auto config = YAML::LoadFile("configs/standard.yaml");
  config["yaw_offset"] = 0.0;
  config["pitch_offset"] = 0.0;
  config["fire_thresh"] = 0.01;
  config["decision_speed_enable"] = speed_enable;
  config["decision_speed"] = 1.0;
  config["speed_hysteresis"] = 0.0;
  config["high_speed_delay_time"] = 0.0;
  config["low_speed_delay_time"] = 0.0;
  config["anti_spin_enable"] = true;
  config["anti_spin_wait_armor"] = wait_armor;
  config["anti_spin_fire_thresh"] = anti_spin_fire_thresh;
  config["max_iter"] = 100;

  const auto path = std::filesystem::temp_directory_path() /
    ("simple_auto_aim_anti_spin_" + std::to_string(++config_id) + ".yaml");
  std::ofstream output(path);
  assert(output);
  output << config;
  return path;
}

auto_aim::Armor armor_observation(const Eigen::Vector4d & pose)
{
  auto armor = auto_aim::Armor(
    0, 1.0F, cv::Rect{}, std::vector<cv::Point2f>{{0.0F, 0.0F}, {1.0F, 0.0F}, {1.0F, 1.0F},
                                                  {0.0F, 1.0F}});
  armor.xyz_in_world = pose.head<3>();
  armor.ypr_in_world = Eigen::Vector3d{pose[3], 0.0, 0.0};
  armor.ypd_in_world = tools::xyz2ypd(armor.xyz_in_world);
  return armor;
}
}  // namespace

int main()
{
  constexpr double bullet_speed = 22.0;
  auto_aim::Target target(10.0, 2.0, 1.0, 0.5);

  const auto low_config = write_test_config("low");
  auto_aim::Planner low_planner(low_config.string());
  std::filesystem::remove(low_config);
  const auto low_plan = low_planner.plan(target, bullet_speed);
  assert(low_plan.control);
  assert(low_plan.anti_spin_active);
  assert(near(low_plan.debug_xyza.x(), 9.0));
  assert(near(low_plan.debug_xyza.y(), 0.0));
  assert(near(low_plan.debug_xyza.z(), 0.0));
  assert(near(low_plan.distance, 10.0));

  auto phase_shifted_target = target;
  phase_shifted_target.predict(0.25);
  const auto phase_shifted_config = write_test_config("low");
  auto_aim::Planner phase_shifted_planner(phase_shifted_config.string());
  std::filesystem::remove(phase_shifted_config);
  const auto phase_shifted_plan = phase_shifted_planner.plan(phase_shifted_target, bullet_speed);
  assert(phase_shifted_plan.control);
  assert(near(phase_shifted_plan.fly_time, low_plan.fly_time));
  assert(near(phase_shifted_plan.target_yaw, low_plan.target_yaw));
  assert(near(phase_shifted_plan.target_pitch, low_plan.target_pitch));
  assert(near(phase_shifted_plan.debug_xyza[3], low_plan.debug_xyza[3]));

  const auto high_config = write_test_config("high");
  auto_aim::Planner high_planner(high_config.string());
  std::filesystem::remove(high_config);
  const auto high_plan = high_planner.plan(target, bullet_speed);
  assert(high_plan.control);
  assert(high_plan.anti_spin_active);
  assert(near(high_plan.debug_xyza.x(), 9.0));
  assert(near(high_plan.debug_xyza.y(), 0.0));
  // Before height identity is known, both choices use the neutral waiting point.
  assert(near(high_plan.debug_xyza.z(), 0.0));
  assert(near(high_plan.target_yaw, low_plan.target_yaw));
  assert(near(high_plan.target_pitch, low_plan.target_pitch));

  const auto disabled_config = write_test_config("low", false);
  auto_aim::Planner disabled_planner(disabled_config.string());
  std::filesystem::remove(disabled_config);
  const auto disabled_plan = disabled_planner.plan(target, bullet_speed);
  assert(disabled_plan.control);
  assert(!disabled_plan.anti_spin_active);
  assert(!near(disabled_plan.debug_xyza.x(), 10.0) || !near(disabled_plan.debug_xyza.y(), 0.0));

  const auto enabled_mode_plan =
    low_planner.plan(std::optional<auto_aim::Target>{target}, bullet_speed);
  assert(enabled_mode_plan.high_speed_mode == true);
  const auto disabled_mode_plan =
    disabled_planner.plan(std::optional<auto_aim::Target>{target}, bullet_speed);
  assert(!disabled_mode_plan.high_speed_mode.has_value());
  const auto idle_mode_plan =
    low_planner.plan(std::optional<auto_aim::Target>{}, bullet_speed);
  assert(!idle_mode_plan.high_speed_mode.has_value());

  auto_aim::Target slow_target(10.0, 0.5, 1.0, 0.5);
  const auto slow_config = write_test_config("low");
  auto_aim::Planner slow_planner(slow_config.string());
  std::filesystem::remove(slow_config);
  const auto slow_plan = slow_planner.plan(slow_target, bullet_speed);
  assert(slow_plan.control);
  assert(!slow_plan.anti_spin_active);
  const auto slow_mode_plan =
    slow_planner.plan(std::optional<auto_aim::Target>{slow_target}, bullet_speed);
  assert(slow_mode_plan.high_speed_mode == false);
  assert(!near(slow_plan.debug_xyza.x(), 10.0) || !near(slow_plan.debug_xyza.y(), 0.0));

  auto_aim::Target passing_low_armor(10.0, 2.0, 0.2, 0.5);
  passing_low_armor.predict(-0.45);
  assert(!passing_low_armor.convergened());
  const auto unconverged_config = write_test_config("low");
  auto_aim::Planner unconverged_planner(unconverged_config.string());
  std::filesystem::remove(unconverged_config);
  const auto unconverged_plan = unconverged_planner.plan(passing_low_armor, bullet_speed);
  assert(!unconverged_plan.fire);

  auto converged_passing_target = auto_aim::Target(10.0, 2.0, 0.2, 0.5);
  converged_passing_target.predict(-0.45);
  for (int i = 0; i < 4; ++i) {
    converged_passing_target.update(armor_observation(converged_passing_target.armor_xyza_list()[0]));
  }
  converged_passing_target.update(armor_observation(converged_passing_target.armor_xyza_list()[1]));
  assert(converged_passing_target.convergened());
  const auto passing_config = write_test_config("low");
  auto_aim::Planner passing_planner(passing_config.string());
  std::filesystem::remove(passing_config);
  const auto initial_passing_plan = passing_planner.plan(converged_passing_target, bullet_speed);
  converged_passing_target.predict(
    -converged_passing_target.state().yaw() / 2.0 - initial_passing_plan.fly_time - 0.02);
  const auto passing_plan = passing_planner.plan(converged_passing_target, bullet_speed);
  assert(passing_plan.fire);

  const auto tight_gate_config = write_test_config("low", true, 0.0);
  auto_aim::Planner tight_gate_planner(tight_gate_config.string());
  std::filesystem::remove(tight_gate_config);
  const auto tight_gate_plan = tight_gate_planner.plan(converged_passing_target, bullet_speed);
  assert(tight_gate_plan.control);
  assert(tight_gate_plan.anti_spin_active);
  assert(!tight_gate_plan.fire);

  // Both heights are known and the target is converged: only the selected phase may fire.
  for (double height : {0.1, -0.1}) {
    for (double rate : {2.0, -2.0}) {
      auto_aim::Target known(10.0, rate, 0.2, height);
      for (int i = 0; i < 4; ++i) {
        known.update(armor_observation(known.armor_xyza_list()[0]));
        known.update(armor_observation(known.armor_xyza_list()[1]));
      }
      assert(known.convergened());
      for (const std::string label : {"low", "high"}) {
        const auto cfg = write_test_config(label, true, 0.04);
        auto_aim::Planner planner(cfg.string());
        std::filesystem::remove(cfg);
        const auto base = planner.plan(known, bullet_speed);
        const auto expected_height =
          label == "high" ? std::max(0.0, height) : std::min(0.0, height);
        assert(near(base.debug_xyza.z(), expected_height));
        const bool odd = (label == "high") == (height > 0.0);
        const double phase = odd ? -M_PI_2 : 0.0;
        auto passing = known;
        passing.predict(phase / rate - base.fly_time - 0.02);
        assert(planner.plan(passing, bullet_speed).fire);
        passing.predict(M_PI_2 / rate);
        assert(!planner.plan(passing, bullet_speed).fire);
        passing.predict(-0.05 / rate);
        assert(!planner.plan(passing, bullet_speed).fire);
      }
    }
  }

  // Neither unknown separation nor a single observed group may authorize fire.
  for (double height : {0.0, 0.1, -0.1}) {
    for (const std::string label : {"low", "high"}) {
      auto_aim::Target unknown(10.0, 2.0, 0.2, height);
      for (int i = 0; i < 4; ++i) {
        unknown.update(armor_observation(unknown.armor_xyza_list()[0]));
        if (height == 0.0) unknown.update(armor_observation(unknown.armor_xyza_list()[1]));
      }
      assert(unknown.convergened());
      const auto cfg = write_test_config(label, true, 0.04);
      auto_aim::Planner planner(cfg.string());
      std::filesystem::remove(cfg);
      const auto initial = planner.plan(unknown, bullet_speed);
      assert(initial.control);
      assert(near(initial.debug_xyza.z(), unknown.state().center_z()));
      unknown.predict(-initial.fly_time - 0.02);
      assert(!planner.plan(unknown, bullet_speed).fire);
    }
  }

  // Height identity belongs to Target and survives filter height sign changes and copies.
  auto_aim::Target geometry(10.0, 0.0, 0.2, 0.1);
  auto labeled = auto_aim::Target(
    armor_observation(geometry.armor_xyza_list()[0]), std::chrono::steady_clock::now(),
    0.2, 4, Eigen::VectorXd::Constant(auto_aim::TargetState::dimension, 0.1));
  for (int i = 0; i < 10; ++i) {
    labeled.update(armor_observation(geometry.armor_xyza_list()[0]));
    labeled.update(armor_observation(geometry.armor_xyza_list()[1]));
  }
  assert(labeled.armor_is_high(0) == false);
  assert(labeled.armor_is_high(1) == true);
  assert(labeled.armor_is_high(2) == false);
  assert(labeled.armor_is_high(3) == true);
  for (int i = 0; i < 200; ++i) {
    labeled.predict(0.01);
    labeled.update(armor_observation(geometry.armor_xyza_list()[0]));
    auto reversed = geometry.armor_xyza_list()[1];
    reversed.z() = -0.4;
    labeled.update(armor_observation(reversed));
  }
  assert(labeled.state().height_diff() < 0.0);
  assert(labeled.armor_is_high(1) == true);
  auto copied = labeled;
  assert(copied.armor_is_high(1) == true);
  copied = labeled;
  assert(copied.armor_is_high(1) == true);
  copied = auto_aim::Target(10.0, 2.0, 0.2, -0.1);
  assert(!copied.armor_is_high(1).has_value());
  for (int i = 0; i < 4; ++i) {
    copied.update(armor_observation(copied.armor_xyza_list()[0]));
    copied.update(armor_observation(copied.armor_xyza_list()[1]));
  }
  assert(copied.armor_is_high(1) == false);

  // Continuous spinning: arbitrary initial phase, both directions/heights, and jittered
  // planning periods. Sparse sampling may miss a narrow window (a separate known issue),
  // but every sampled decision must match the physical phase at impact.
  for (double rate : {7.5, -7.5}) {
    auto_aim::Target spinning(10.0, rate, 0.2, 0.1);
    for (int i = 0; i < 4; ++i) {
      spinning.update(armor_observation(spinning.armor_xyza_list()[0]));
      spinning.update(armor_observation(spinning.armor_xyza_list()[1]));
    }
    assert(spinning.convergened());
    for (const std::string label : {"low", "high"}) {
      for (double period : {0.001, 1.0 / 120.0, 1.0 / 60.0}) {
        constexpr double threshold = 0.016;
        constexpr double initial_phase = 0.31;
        const auto cfg = write_test_config(label, true, threshold);
        auto_aim::Planner planner(cfg.string());
        std::filesystem::remove(cfg);
        const auto first = planner.plan(spinning, bullet_speed);
        auto start = spinning;
        const double group_phase = label == "high" ? M_PI_2 : 0.0;
        start.predict((initial_phase - spinning.state().yaw() - group_phase) / rate -
                      first.fly_time - 0.02);
        const double passage_period = M_PI / std::abs(rate);
        const double duration = 6 * passage_period;
        const double jitter[] = {0.7, 1.3, 0.9, 1.1};
        bool was_firing = false;
        std::vector<double> openings;
        int samples = 0;
        for (double elapsed = 0; elapsed < duration;
             elapsed += period * jitter[samples++ % 4]) {
          auto sample = start;
          sample.predict(elapsed);
          assert(sample.armor_is_high(0) == false);
          assert(sample.armor_is_high(1) == true);
          const auto plan = planner.plan(sample, bullet_speed);
          assert(plan.control && plan.anti_spin_active);
          assert(near(plan.debug_xyza.z(), label == "high" ? 0.1 : 0.0));
          // The two selected plates are pi apart. No phase alignment to a sample is used.
          const double phase = initial_phase + rate * elapsed;
          const bool inside_window = std::abs(std::cos(phase)) > std::cos(threshold);
          assert(plan.fire == inside_window);
          if (plan.fire && !was_firing) openings.push_back(elapsed);
          was_firing = plan.fire;
        }
        if (period == 0.001) {
          // Dense sampling must catch each of the six consecutive passages, uniformly.
          assert(openings.size() == 6);
          for (std::size_t i = 1; i < openings.size(); ++i) {
            assert(std::abs(openings[i] - openings[i - 1] - passage_period) < 2.6 * period);
          }
        }
      }
    }
  }

  bool rejected_multiple_heights = false;
  const auto invalid_config = write_test_config("low_and_high");
  try {
    auto_aim::Planner invalid_planner(invalid_config.string());
  } catch (const std::runtime_error &) {
    rejected_multiple_heights = true;
  }
  std::filesystem::remove(invalid_config);
  assert(rejected_multiple_heights);

  const auto idle_plan = passing_planner.plan(std::nullopt, bullet_speed);
  assert(near(idle_plan.distance, -1.0));

  return 0;
}

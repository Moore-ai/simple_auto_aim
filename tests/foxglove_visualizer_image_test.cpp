#include <cassert>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <list>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <foxglove/mcap.hpp>
#include <nlohmann/json.hpp>
#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

#include "tools/foxglove_visualizer.hpp"

namespace
{
// Read unchunked MCAP messages so this regression checks the SDK output, not a mock sink.
std::vector<std::pair<uint64_t, nlohmann::json>> serial_messages(
  const std::filesystem::path & path)
{
  std::ifstream input(path, std::ios::binary);
  input.seekg(8);  // MCAP magic
  std::map<uint16_t, std::string> topics;
  std::vector<std::pair<uint64_t, nlohmann::json>> result;
  while (input) {
    uint8_t opcode;
    uint64_t size = 0;
    input.read(reinterpret_cast<char *>(&opcode), 1);
    input.read(reinterpret_cast<char *>(&size), 8);
    if (!input) break;
    std::string record(size, '\0');
    input.read(record.data(), record.size());
    assert(input);
    if (opcode == 0x04) {  // Channel
      uint16_t id;
      uint32_t length;
      std::memcpy(&id, record.data(), 2);
      std::memcpy(&length, record.data() + 4, 4);
      topics[id] = record.substr(8, length);
    } else if (opcode == 0x05) {  // Message
      uint16_t id;
      uint64_t timestamp;
      std::memcpy(&id, record.data(), 2);
      std::memcpy(&timestamp, record.data() + 6, 8);
      if (topics.at(id) == "/serial/send") {
        result.emplace_back(timestamp, nlohmann::json::parse(record.substr(22)));
      }
    } else if (opcode == 0x02) {  // Footer (before trailing magic)
      break;
    }
  }
  return result;
}

void test_serial_send_events()
{
  auto config = YAML::LoadFile("configs/standard.yaml");
  config["virtual_serial"]["enable"] = true;
  config["foxglove"]["enable"] = true;
  const auto config_path = std::filesystem::temp_directory_path() / "serial_event_test.yaml";
  const auto recording = std::filesystem::temp_directory_path() / "serial_event_test.mcap";
  std::ofstream(config_path) << config;
  foxglove::McapWriterOptions options;
  const auto recording_name = recording.string();
  options.path = recording_name;
  options.use_chunks = false;
  options.truncate = true;
  auto writer = foxglove::McapWriter::create(options);
  assert(writer);
  {
    auto_aim::Solver solver(config_path.string());
    tools::FoxgloveVisualizer visualizer(solver, config_path.string(), 0);
    io::Gimbal gimbal(config_path.string());
    // All three sends occur between image frames, with no frame publication at all.
    const auto origin = std::chrono::steady_clock::now();
    for (int i = 0; i < 3; ++i) {
      const auto fire = i == 1 ? io::InfantryFireCommand::fire : io::InfantryFireCommand::none;
      const auto sent = gimbal.send(true, fire, 0, 0, 0, 0, 0, 0, 5);
      assert(sent);
      visualizer.publish_serial_send(*sent, origin + std::chrono::milliseconds(i));
    }
  }
  assert(writer.value().close() == foxglove::FoxgloveError::Ok);
  const auto messages = serial_messages(recording);
  assert(messages.size() == 3);
  for (int i = 0; i < 3; ++i) {
    assert(messages[i].second.at("fire") == (i == 1 ? 1 : 0));
    if (i > 0) assert(messages[i].first - messages[i - 1].first == 1000000);
  }
  std::filesystem::remove(recording);
  std::filesystem::remove(config_path);
}
}  // namespace

int main()
{
  test_serial_send_events();
  const auto default_config = tools::detail::load_foxglove_config(YAML::Load("{}"));
  assert(default_config.enable);
  assert(default_config.image_fps == 30.0);

  const auto custom_config = tools::detail::load_foxglove_config(
    YAML::Load("foxglove:\n  enable: false\n  image_fps: 20\n"));
  assert(!custom_config.enable);
  assert(custom_config.image_fps == 20.0);
  bool rejected_invalid_image_fps = false;
  try {
    tools::detail::load_foxglove_config(YAML::Load("foxglove:\n  image_fps: 0\n"));
  } catch (const std::invalid_argument &) {
    rejected_invalid_image_fps = true;
  }
  assert(rejected_invalid_image_fps);

  tools::detail::ImagePublishLimiter image_limiter(20.0);
  const tools::FrameSnapshot::Timestamp time_origin{};
  assert(image_limiter.should_publish(time_origin));
  assert(!image_limiter.should_publish(time_origin + std::chrono::milliseconds(49)));
  assert(image_limiter.should_publish(time_origin + std::chrono::milliseconds(50)));

  tools::detail::LatestFrameQueue frame_queue;
  tools::FrameSnapshot first_frame;
  first_frame.target_generation = 1;
  tools::FrameSnapshot second_frame;
  second_frame.target_generation = 2;
  frame_queue.push(first_frame);
  frame_queue.push(second_frame);
  tools::FrameSnapshot latest_frame;
  assert(frame_queue.wait_and_pop(latest_frame));
  assert(latest_frame.target_generation == 2);
  frame_queue.stop();
  assert(!frame_queue.wait_and_pop(latest_frame));

  cv::Mat input(1, 3, CV_8UC3);
  input.at<cv::Vec3b>(0, 0) = {1, 2, 3};
  input.at<cv::Vec3b>(0, 1) = {4, 5, 6};
  input.at<cv::Vec3b>(0, 2) = {7, 8, 9};

  const auto output = tools::detail::prepare_image_for_publish(input);
  assert(cv::norm(input, output, cv::NORM_INF) == 0.0);

  const std::vector<cv::Point2f> red_points = {{10, 10}, {30, 10}, {30, 30}, {10, 30}};
  const std::vector<cv::Point2f> blue_points = {{60, 10}, {80, 10}, {80, 30}, {60, 30}};
  auto red_armor = auto_aim::Armor(1, 0.9F, {10, 10, 20, 20}, red_points);
  auto blue_armor = auto_aim::Armor(0, 0.8F, {60, 10, 20, 20}, blue_points);
  std::list<auto_aim::Armor> armors = {red_armor, blue_armor};

  cv::Mat detection_image = cv::Mat::zeros(40, 90, CV_8UC3);
  tools::detail::draw_aim_overlay(
    detection_image, armors, auto_aim::Color::red, nullptr, nullptr);
  const auto detected_corner = detection_image.at<cv::Vec3b>(10, 10);
  assert(detected_corner[0] == 0);
  assert(detected_corner[1] == 0 && detected_corner[2] > 0);
  const auto detected_center = detection_image.at<cv::Vec3b>(20, 20);
  assert(detected_center[0] == 0);
  assert(detected_center[1] == 0);
  assert(detected_center[2] > 0);
  const auto other_color_center = detection_image.at<cv::Vec3b>(20, 70);
  assert(other_color_center == cv::Vec3b(0, 0, 0));
  assert(detection_image.at<cv::Vec3b>(30, 20) == cv::Vec3b(0, 0, 0));

  const std::vector<cv::Point2f> second_red_points = {{60, 10}, {80, 10}, {80, 30}, {60, 30}};
  auto second_red_armor = auto_aim::Armor(1, 0.8F, {60, 10, 20, 20}, second_red_points);
  std::list<auto_aim::Armor> red_armors = {red_armor, second_red_armor};
  cv::Mat tracking_image = cv::Mat::zeros(80, 100, CV_8UC3);
  tools::detail::draw_aim_overlay(
    tracking_image, red_armors, auto_aim::Color::red, &red_armors.front(), nullptr);
  const auto locked_corner = tracking_image.at<cv::Vec3b>(10, 10);
  assert(locked_corner[0] == 0 && locked_corner[1] > 0 && locked_corner[2] > 0);
  const auto locked_edge = tracking_image.at<cv::Vec3b>(20, 10);
  assert(locked_edge[0] == 0 && locked_edge[1] > 0 && locked_edge[2] > 0);
  const auto locked_center = tracking_image.at<cv::Vec3b>(20, 20);
  const auto detected_only_center = tracking_image.at<cv::Vec3b>(20, 70);
  assert(locked_center[0] == 0 && locked_center[1] == 0 && locked_center[2] > 0);
  assert(detected_only_center[0] == 0 && detected_only_center[1] == 0);
  assert(detected_only_center[2] > 0);

  const std::vector<cv::Point2f> predicted_hit = {{35, 45}, {65, 45}, {65, 65}, {35, 65}};
  cv::Mat anti_spin_image = cv::Mat::zeros(80, 100, CV_8UC3);
  tools::detail::draw_aim_overlay(
    anti_spin_image, red_armors, auto_aim::Color::red, &red_armors.front(), &predicted_hit);
  const auto anti_spin_locked_edge = anti_spin_image.at<cv::Vec3b>(20, 10);
  const auto anti_spin_locked_center = anti_spin_image.at<cv::Vec3b>(20, 20);
  const auto predicted_hit_edge = anti_spin_image.at<cv::Vec3b>(45, 50);
  const auto predicted_hit_center = anti_spin_image.at<cv::Vec3b>(55, 50);
  assert(
    anti_spin_locked_edge[0] == 0 && anti_spin_locked_edge[1] > 0 &&
    anti_spin_locked_edge[2] > 0);
  assert(anti_spin_locked_center[0] == 0 && anti_spin_locked_center[1] == 0);
  assert(anti_spin_locked_center[2] > 0);
  assert(predicted_hit_edge[2] > 0 && predicted_hit_edge[1] == 0);
  assert(predicted_hit_center == cv::Vec3b(0, 0, 0));

  // Every network candidate is drawn, including candidates absent from final detections.
  cv::Mat candidate_image = cv::Mat::zeros(240, 320, CV_8UC3);
  tools::BuffDebugData candidate_debug;
  candidate_debug.candidates = {
    {{20, 40, 80, 100}, 0.9f, {{{60, 60}, {40, 90}, {60, 120}, {80, 90},
                              {60, 90}, {60, 160}}}},
    {{180, 40, 80, 100}, 0.7f, {{{220, 60}, {200, 90}, {220, 120}, {240, 90},
                               {220, 90}, {220, 160}}}}};
  tools::detail::draw_buff_overlay(candidate_image, candidate_debug);
  for (int x : {20, 180}) {
    const auto pixel = candidate_image.at<cv::Vec3b>(100, x);
    assert(pixel[0] > 200 && pixel[1] == 0 && pixel[2] == 0);
  }
  for (int x : {60, 220}) {
    for (int y : {60, 90, 160}) {
      cv::Mat channels[3];
      cv::split(candidate_image(cv::Rect(x - 5, y - 5, 11, 11)), channels);
      assert(cv::countNonZero(channels[0]) > 0);
      assert(cv::countNonZero(channels[1]) == 0);
      assert(cv::countNonZero(channels[2]) == 0);
    }
  }

  const std::vector<std::vector<cv::Point>> contours = {
    {{10, 10}, {30, 10}, {30, 30}, {10, 30}},
    {{70, 50}, {90, 50}, {90, 70}, {70, 70}}};
  const auto contour_image = tools::detail::climber_contours_image({120, 100}, contours);
  assert(contour_image.size() == cv::Size(120, 100));
  assert(contour_image.type() == CV_8UC3);
  assert(contour_image.at<cv::Vec3b>(10, 20) == cv::Vec3b(0, 0, 0));
  assert(contour_image.at<cv::Vec3b>(50, 80) == cv::Vec3b(0, 0, 0));
  assert(contour_image.at<cv::Vec3b>(20, 20) == cv::Vec3b(255, 255, 255));
  assert(contour_image.at<cv::Vec3b>(0, 0) == cv::Vec3b(255, 255, 255));
  const auto no_contours = tools::detail::climber_contours_image({120, 100}, {});
  assert(cv::countNonZero(no_contours.reshape(1) != 255) == 0);

  cv::Mat buff_image = cv::Mat::zeros(100, 120, CV_8UC3);
  const std::vector<cv::Point2f> rune_features = {
    {60, 20}, {90, 35}, {82, 75}, {40, 85}, {15, 55}, {30, 20}};
  const std::array<cv::Point2f, 5> rune_blades = {
    rune_features[1], rune_features[2], rune_features[3], rune_features[4], rune_features[5]};
  tools::BuffDebugData buff_debug;
  buff_debug.detections.push_back({{20, 20}, {}, "R: 0.890"});
  buff_debug.reprojected_features = rune_features;
  buff_debug.blade_polygon = rune_blades;
  buff_debug.icon = rune_features.front();
  buff_debug.info_anchor = {60, 55};
  buff_debug.info = "spd_8(t)=+1.00+0.80*sin(+0.20+2.00t), e=0.001";
  buff_debug.aimpoint = {105, 20};
  tools::detail::draw_buff_overlay(buff_image, buff_debug);
  const auto detected_feature = buff_image.at<cv::Vec3b>(15, 20);
  assert(detected_feature[0] == 0 && detected_feature[1] > 0 && detected_feature[2] == 0);
  const auto reprojected_feature = buff_image.at<cv::Vec3b>(16, 60);
  assert(reprojected_feature[0] == 0 && reprojected_feature[1] > 0 && reprojected_feature[2] > 0);
  const auto polygon_edge = buff_image.at<cv::Vec3b>(45, 88);
  assert(polygon_edge[0] == 0 && polygon_edge[1] > 0 && polygon_edge[2] > 0);
  const auto waiting_aimpoint = buff_image.at<cv::Vec3b>(20, 105);
  assert(waiting_aimpoint[0] == 0 && waiting_aimpoint[1] > 0 && waiting_aimpoint[2] == 0);
  buff_debug.aimpoint_fire = true;
  tools::detail::draw_buff_overlay(buff_image, buff_debug);
  const auto firing_aimpoint = buff_image.at<cv::Vec3b>(20, 105);
  assert(firing_aimpoint[0] == 0 && firing_aimpoint[1] == 0 && firing_aimpoint[2] > 0);
  assert(cv::countNonZero(buff_image.reshape(1)) > 100);

  // An incomplete detection must still leave a visible diagnostic on /image.
  tools::BuffDebugData incomplete_buff;
  incomplete_buff.is_buff_mode = true;
  cv::Mat incomplete_image = cv::Mat::zeros(100, 120, CV_8UC3);
  tools::detail::draw_buff_overlay(incomplete_image, incomplete_buff);
  assert(cv::countNonZero(incomplete_image.reshape(1)) > 0);
  // Leave the first line free for camera FPS in buff mode.
  assert(cv::countNonZero(incomplete_image(cv::Rect(0, 0, 120, 28)).reshape(1)) == 0);
  assert(cv::countNonZero(incomplete_image(cv::Rect(0, 28, 120, 30)).reshape(1)) > 0);

  auto_aim::Solver projection_solver("configs/standard.yaml");
  auto_aim::Plan inactive_plan;
  inactive_plan.debug_valid = true;
  inactive_plan.debug_xyza = {2.0, 0.0, 0.0, 0.2};
  assert(!tools::detail::anti_spin_hit_armor(
            inactive_plan, 1, 1, auto_aim::ArmorType::small, projection_solver)
            .has_value());

  auto active_plan = inactive_plan;
  active_plan.anti_spin_active = true;
  assert(!tools::detail::anti_spin_hit_armor(
            active_plan, 1, 2, auto_aim::ArmorType::small, projection_solver)
            .has_value());
  const auto small_hit = tools::detail::anti_spin_hit_armor(
    active_plan, 2, 2, auto_aim::ArmorType::small, projection_solver);
  const auto big_hit = tools::detail::anti_spin_hit_armor(
    active_plan, 2, 2, auto_aim::ArmorType::big, projection_solver);
  assert(small_hit && small_hit->size() == 4);
  assert(big_hit && big_hit->size() == 4);
  assert(cv::norm((*big_hit)[0] - (*big_hit)[1]) > cv::norm((*small_hit)[0] - (*small_hit)[1]));

  // A real outpost wait plan must draw the near-side virtual plate, including its mount pitch.
  auto wait_config = YAML::LoadFile("configs/standard.yaml");
  wait_config["outpost_wait_enable"] = true;
  wait_config["outpost_wait_armor"] = "low";
  wait_config["anti_spin_enable"] = false;
  wait_config["decision_speed_enable"] = false;
  wait_config["max_iter"] = 100;
  constexpr char wait_config_path[] = "/tmp/outpost_wait_visualizer_test.yaml";
  std::ofstream(wait_config_path) << wait_config;
  auto_aim::Planner wait_planner(wait_config_path);
  std::filesystem::remove(wait_config_path);
  auto outpost_armor = red_armor;
  outpost_armor.name = auto_aim::ArmorName::outpost;
  outpost_armor.type = auto_aim::ArmorType::small;
  outpost_armor.xyz_in_world = {2.0, 0.0, 0.3};
  outpost_armor.ypr_in_world = {0.0, 0.0, 0.0};
  const auto outpost_target = auto_aim::Target::make_outpost_v2(
    {outpost_armor}, std::chrono::steady_clock::now(), Eigen::VectorXd::Ones(10));
  const auto wait_plan = wait_planner.plan(outpost_target, 22.0);
  assert(wait_plan.control && wait_plan.debug_valid);
  assert(!wait_plan.anti_spin_active);
  const auto wait_hit = tools::detail::anti_spin_hit_armor(
    wait_plan, 3, 3, auto_aim::ArmorType::small, projection_solver);
  assert(wait_hit && wait_hit->size() == 4);
  const auto expected_wait_hit = projection_solver.reproject_armor(
    {2.0, 0.0, 0.3}, 0.0, auto_aim::OUTPOST_MOUNT_PITCH, auto_aim::ArmorType::small);
  for (std::size_t i = 0; i < 4; ++i) {
    assert(cv::norm((*wait_hit)[i] - expected_wait_hit[i]) < 1e-3);
  }
  assert(!tools::detail::anti_spin_hit_armor(
    wait_plan, 3, 4, auto_aim::ArmorType::small, projection_solver));
  auto invalid_wait_plan = wait_plan;
  invalid_wait_plan.debug_valid = false;
  assert(!tools::detail::anti_spin_hit_armor(
    invalid_wait_plan, 3, 3, auto_aim::ArmorType::small, projection_solver));
  const auto normal_wait_plan = wait_planner.plan(auto_aim::Target(5.0, 2.0, 0.2, 0.1), 22.0);
  assert(!tools::detail::anti_spin_hit_armor(
    normal_wait_plan, 3, 3, auto_aim::ArmorType::small, projection_solver));

  auto buff_plan = inactive_plan;
  buff_plan.control = true;
  assert(!tools::detail::buff_aimpoint(buff_plan, 2, 3, projection_solver));
  assert(tools::detail::buff_aimpoint(buff_plan, 2, 2, projection_solver));

  // Njust supplies a valid aimpoint without MPC trajectory debug data.
  buff_plan.debug_valid = false;
  assert(tools::detail::buff_aimpoint(buff_plan, 2, 2, projection_solver));
  buff_plan.control = false;
  assert(!tools::detail::buff_aimpoint(buff_plan, 2, 2, projection_solver));

  // A level barrel hits below the target; rendering the target itself hides this error.
  constexpr char impact_config[] = "/tmp/buff_impact_projection_test.yaml";
  std::ofstream(impact_config) <<
    "camera_matrix: [1000, 0, 640, 0, 900, 360, 0, 0, 1]\n"
    "distort_coeffs: [0, 0, 0, 0, 0]\n"
    "camera2gimbal_mode: xyz_ypr\n"
    "camera2gimbal_xyz: [0.1, -0.2, 0.3]\n"
    "camera2gimbal_ypr: [0, 0, 0]\n";
  auto_aim::Solver impact_solver(impact_config);
  const auto vacuum = tools::make_ballistic_solver("vacuum");
  tools::FrameSnapshot impact_frame;
  impact_frame.buff_debug.is_buff_mode = true;
  impact_frame.buff_debug.rune_center = Eigen::Vector3d(0, 5, 0);
  impact_frame.buff_debug.rune_face_yaw = CV_PI / 2;
  impact_frame.q_gimbal2world = Eigen::AngleAxisd(CV_PI / 2, Eigen::Vector3d::UnitZ());
  // The exposure-time quaternion is authoritative, even if latest serial feedback differs.
  impact_frame.gimbal_state.yaw = 0.7;
  impact_frame.gimbal_state.pitch = 0.2;
  const auto impact_pixel = tools::detail::buff_impactpoint(
    impact_frame, 20, *vacuum, impact_solver);
  assert(impact_pixel);
  assert(std::abs(impact_pixel->x - 599.183673469388) < 1e-3);
  assert(std::abs(impact_pixel->y - 471.256186224490) < 1e-3);
  // Intersect the actual tilted rune plane, rather than a sphere around its center.
  impact_frame.q_gimbal2world = Eigen::Quaterniond::Identity();
  impact_frame.buff_debug.rune_center = Eigen::Vector3d(3, 2, 0);
  impact_frame.buff_debug.rune_face_yaw = CV_PI / 4;
  const auto tilted_pixel = tools::detail::buff_impactpoint(
    impact_frame, 20, *vacuum, impact_solver);
  assert(tilted_pixel && cv::norm(*tilted_pixel - *impact_pixel) < 1e-3);
  // Negative Y rotation raises the barrel in the project's gimbal convention.
  impact_frame.q_gimbal2world =
    Eigen::AngleAxisd(-std::atan(0.2), Eigen::Vector3d::UnitY());
  const auto raised_pixel = tools::detail::buff_impactpoint(
    impact_frame, 20, *vacuum, impact_solver);
  assert(raised_pixel);
  assert(std::abs(raised_pixel->x - 599.486802855734) < 1e-3);
  assert(std::abs(raised_pixel->y - 471.533735494665) < 1e-3);
  impact_frame.buff_debug.rune_face_yaw = CV_PI / 2;
  assert(!tools::detail::buff_impactpoint(impact_frame, 20, *vacuum, impact_solver));
  impact_frame.buff_debug.rune_center.reset();
  assert(!tools::detail::buff_impactpoint(impact_frame, 20, *vacuum, impact_solver));

  tools::BuffDebugData impact_debug;
  impact_debug.impactpoint = {60, 50};
  cv::Mat impact_image = cv::Mat::zeros(100, 120, CV_8UC3);
  tools::detail::draw_buff_overlay(impact_image, impact_debug);
  const auto impact_color = impact_image.at<cv::Vec3b>(50, 60);
  assert(impact_color[0] > 0 && impact_color[1] == 0 && impact_color[2] > 0);

  const double yaw = 0.3;
  const double pitch = CV_PI / 12.0;
  const auto cube = tools::detail::armor_cube({-0.3, 0.0, 0.0}, yaw, pitch, auto_aim::big);
  assert(cube.pose.has_value());
  assert(cube.pose->orientation.has_value());
  const auto & orientation = *cube.pose->orientation;
  const Eigen::Quaterniond visualization_rotation{
    orientation.w, orientation.x, orientation.y, orientation.z};
  const Eigen::Quaterniond expected_rotation{
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())};
  assert(visualization_rotation.angularDistance(expected_rotation) < 1e-12);

  assert(cube.size.has_value());
  assert(std::abs(cube.size->x - 0.020) < 1e-12);
  assert(std::abs(cube.size->y - 0.230) < 1e-12);
  assert(std::abs(cube.size->z - 0.130) < 1e-12);

  auto_aim::TrackerDebugData normal_target;
  normal_target.target_state = auto_aim::TargetState(Eigen::VectorXd::Zero(11));
  normal_target.ekf_converged = true;
  assert(
    tools::detail::target_topic(normal_target) == tools::detail::FoxgloveTargetTopic::normal);
  assert(
    std::strcmp(
      tools::detail::target_topic_name(tools::detail::FoxgloveTargetTopic::normal),
      "/target/scene") == 0);
  const auto normal_scene = tools::detail::target_scene_update(normal_target);
  assert(normal_scene.entities.size() == 1);
  assert(normal_scene.entities.front().metadata.front().key == "model");
  assert(normal_scene.entities.front().metadata.front().value == "normal");
  auto_aim::TrackerDebugData four_armors = normal_target;
  four_armors.predicted_world_armors.assign(4, {Eigen::Vector3d::Zero(), 0.0, 0.0});
  four_armors.predicted_armor_is_high = {true, false, true, false};
  const auto height_scene = tools::detail::target_scene_update(four_armors);
  assert(height_scene.entities.size() == 5);
  for (size_t id = 0; id < 4; ++id) {
    const auto & entity = height_scene.entities[id];
    assert(entity.id == "predicted_armor_" + std::to_string(id));
    assert(entity.metadata[0].value == std::to_string(id));
    const auto height = id % 2 == 0 ? "HIGH" : "LOW";
    assert(entity.metadata[1].value == height);
    assert(entity.texts.size() == 1);
    assert(entity.texts.front().text == "ID " + std::to_string(id) + ": " + height);
  }
  assert(height_scene.entities[0].cubes.front().color->r == 1.0);
  assert(height_scene.entities[1].cubes.front().color->b == 1.0);
  four_armors.predicted_armor_is_high = {false, true, std::nullopt, std::nullopt};
  const auto reversed_height_scene = tools::detail::target_scene_update(four_armors);
  assert(reversed_height_scene.entities[0].texts.front().text == "ID 0: LOW");
  assert(reversed_height_scene.entities[1].texts.front().text == "ID 1: HIGH");
  assert(reversed_height_scene.entities[2].texts.front().text == "ID 2: UNKNOWN");
  assert(reversed_height_scene.entities[3].texts.front().text == "ID 3: UNKNOWN");
  assert(reversed_height_scene.entities[2].cubes.front().color->r == 0.7);
  const auto normal_values = tools::detail::target_values(normal_target);
  assert(normal_values.is_object());
  assert(normal_values.size() == 12);
  assert(normal_values.at("center_x").is_number());
  assert(normal_values.at("velocity_x").is_number());
  assert(normal_values.at("center_y").is_number());
  assert(normal_values.at("velocity_y").is_number());
  assert(normal_values.at("center_z").is_number());
  assert(normal_values.at("velocity_z").is_number());
  assert(normal_values.at("vehicle_yaw").is_number());
  assert(normal_values.at("vehicle_pitch").is_number());
  assert(normal_values.at("yaw_rate").is_number());
  assert(normal_values.at("radius").is_number());
  assert(normal_values.at("radius_diff").is_number());
  assert(normal_values.at("height_diff").is_number());

  auto_aim::TrackerDebugData current_outpost;
  current_outpost.outpost_snapshot = auto_aim::OutpostSnapshot{
    auto_aim::TargetState(Eigen::VectorXd::Zero(11)),
    auto_aim::OutpostState(Eigen::VectorXd::Zero(8)), Eigen::VectorXd::Zero(8), {}, {}, 0.0,
    false, true};
  assert(
    tools::detail::target_topic(current_outpost) ==
    tools::detail::FoxgloveTargetTopic::outpost_current);
  assert(
    std::strcmp(
      tools::detail::target_topic_name(tools::detail::FoxgloveTargetTopic::outpost_current),
      "/outpost/current/scene") == 0);

  auto_aim::TrackerDebugData v2_outpost;
  v2_outpost.target_state = auto_aim::TargetState(Eigen::VectorXd::Ones(11));
  v2_outpost.outpost_snapshot = auto_aim::OutpostSnapshot{
    auto_aim::TargetState(Eigen::VectorXd::Zero(11)),
    auto_aim::OutpostStateV2(Eigen::VectorXd::Zero(10)), Eigen::VectorXd::Zero(10), {}, {}, 0.0,
    false, true};
  v2_outpost.ekf_converged = true;
  const auto v2_scene = tools::detail::target_scene_update(v2_outpost);
  assert(
    tools::detail::target_topic(v2_outpost) == tools::detail::FoxgloveTargetTopic::outpost_v2);
  assert(
    std::strcmp(
      tools::detail::target_topic_name(tools::detail::FoxgloveTargetTopic::outpost_v2),
      "/outpost/v2/scene") == 0);
  assert(v2_scene.entities.size() == 1);
  const auto has_convergence_metadata = [](const auto & metadata) {
    for (const auto & [key, value] : metadata) {
      if (key == "ekf_converged") return value == "true";
    }
    return false;
  };
  assert(has_convergence_metadata(v2_scene.entities.front().metadata));
  const auto has_height_offset = [](const auto & metadata) {
    for (const auto & item : metadata) {
      if (item.key == "height_offset_2") return true;
    }
    return false;
  };
  assert(has_height_offset(v2_scene.entities.front().metadata));

  const auto v2_values = tools::detail::target_values(v2_outpost);
  assert(v2_values.at("center_x") == 0.0);
  assert(v2_values.at("height_offset_1").is_number());
  assert(v2_values.at("height_offset_2").is_number());

  auto normal_channel_result =
    tools::detail::create_target_values_channel(tools::detail::FoxgloveTargetTopic::normal);
  assert(normal_channel_result.has_value());
  auto normal_channel = std::move(normal_channel_result.value());
  assert(normal_channel.topic() == "/target");
  assert(normal_channel.message_encoding() == "json");
  const auto normal_schema = normal_channel.schema();
  assert(normal_schema.has_value());
  assert(normal_schema->encoding == "jsonschema");
  const auto normal_schema_json = nlohmann::json::parse(
    reinterpret_cast<const char *>(normal_schema->data),
    reinterpret_cast<const char *>(normal_schema->data) + normal_schema->data_len);
  assert(normal_schema_json.at("properties").contains("center_x"));
  assert(normal_schema_json.at("properties").contains("radius"));

  io::GimbalCommand command;
  command.yaw_acc = 12.5F;
  command.pitch_acc = -34.0F;
  const auto acceleration_values = tools::detail::angular_acceleration_values(command);
  assert(acceleration_values.at("yaw_acc") == 12.5F);
  assert(acceleration_values.at("pitch_acc") == -34.0F);
  auto acceleration_channel_result = tools::detail::create_angular_acceleration_channel();
  assert(acceleration_channel_result.has_value());
  auto acceleration_channel = std::move(acceleration_channel_result.value());
  assert(acceleration_channel.topic() == "/planner/angular_acceleration");
  const auto acceleration_schema = acceleration_channel.schema();
  assert(acceleration_schema.has_value());
  assert(acceleration_schema->encoding == "jsonschema");
  const auto acceleration_schema_json = nlohmann::json::parse(
    reinterpret_cast<const char *>(acceleration_schema->data),
    reinterpret_cast<const char *>(acceleration_schema->data) + acceleration_schema->data_len);
  assert(acceleration_schema_json.at("properties").contains("yaw_acc"));
  assert(acceleration_schema_json.at("properties").contains("pitch_acc"));

  auto plan = auto_aim::Plan{};
  plan.target_yaw = 0.4F;
  plan.yaw = 0.1F;
  plan.target_pitch = -0.2F;
  plan.pitch = -0.3F;
  io::GimbalState gimbal_state;
  gimbal_state.yaw = 0.05F;
  gimbal_state.pitch = -0.25F;
  const auto error_values = tools::detail::angular_error_values(plan, gimbal_state);
  assert(std::abs(error_values.at("yaw_planner_error").get<double>() - 0.3) < 1e-6);
  assert(std::abs(error_values.at("pitch_planner_error").get<double>() - 0.1) < 1e-6);
  assert(std::abs(error_values.at("yaw_tracking_error").get<double>() - 0.05) < 1e-6);
  assert(std::abs(error_values.at("pitch_tracking_error").get<double>() + 0.05) < 1e-6);
  auto error_channel_result = tools::detail::create_angular_error_channel();
  assert(error_channel_result.has_value());
  auto error_channel = std::move(error_channel_result.value());
  assert(error_channel.topic() == "/planner/angular_error");
  const auto error_schema = error_channel.schema();
  assert(error_schema.has_value());
  assert(error_schema->encoding == "jsonschema");
  const auto error_schema_json = nlohmann::json::parse(
    reinterpret_cast<const char *>(error_schema->data),
    reinterpret_cast<const char *>(error_schema->data) + error_schema->data_len);
  assert(error_schema_json.at("properties").contains("yaw_planner_error"));
  assert(error_schema_json.at("properties").contains("pitch_tracking_error"));

  const auto njust_values = tools::detail::njust_aim_values({0.1, -0.2, true});
  assert(njust_values.at("yaw_error") == 0.1);
  assert(njust_values.at("pitch_error") == -0.2);
  assert(njust_values.at("shoot_phase") == 1);
  assert(tools::detail::njust_aim_values({0, 0, false}).at("shoot_phase") == 0);
  auto njust_channel_result = tools::detail::create_njust_aim_channel();
  assert(njust_channel_result.has_value());
  auto njust_channel = std::move(njust_channel_result.value());
  assert(njust_channel.topic() == "/buff_v2/njust/aim");
  const auto njust_schema = njust_channel.schema();
  assert(njust_schema && njust_schema->encoding == "jsonschema");
  const auto njust_schema_json = nlohmann::json::parse(
    reinterpret_cast<const char *>(njust_schema->data),
    reinterpret_cast<const char *>(njust_schema->data) + njust_schema->data_len);
  assert(njust_schema_json.at("properties").at("yaw_error").at("type") == "number");
  assert(njust_schema_json.at("properties").at("pitch_error").at("type") == "number");
  assert(njust_schema_json.at("properties").at("shoot_phase").at("type") == "integer");

  assert(tools::detail::load_foxglove_config(
           YAML::Load("decision_speed_enable: true")).decision_speed_enable);
  assert(!tools::detail::load_foxglove_config(
            YAML::Load("decision_speed_enable: false")).decision_speed_enable);
  const auto low_speed_values = tools::detail::speed_mode_values(false);
  const auto high_speed_values = tools::detail::speed_mode_values(true);
  assert(low_speed_values.size() == 2);
  assert(low_speed_values.at("high_speed").is_boolean());
  assert(low_speed_values.at("high_speed") == false);
  assert(low_speed_values.at("value").is_number_integer());
  assert(low_speed_values.at("value") == 0);
  assert(high_speed_values.size() == 2);
  assert(high_speed_values.at("high_speed").is_boolean());
  assert(high_speed_values.at("high_speed") == true);
  assert(high_speed_values.at("value").is_number_integer());
  assert(high_speed_values.at("value") == 1);
  auto speed_channel_result = tools::detail::create_speed_mode_channel();
  assert(speed_channel_result.has_value());
  auto speed_channel = std::move(speed_channel_result.value());
  assert(speed_channel.topic() == "/planner/speed_mode");
  const auto speed_schema = speed_channel.schema();
  assert(speed_schema.has_value());
  const auto speed_schema_json = nlohmann::json::parse(
    reinterpret_cast<const char *>(speed_schema->data),
    reinterpret_cast<const char *>(speed_schema->data) + speed_schema->data_len);
  assert(speed_schema_json.at("properties").at("high_speed").at("type") == "boolean");
  assert(speed_schema_json.at("properties").at("value").at("type") == "integer");
  assert(speed_schema_json.at("required") ==
         nlohmann::json::array({"high_speed", "value"}));

  const auto command_packet = io::make_infantry_command_packet(
    true, io::InfantryFireCommand::fire, -0.5F, 0.2F, 3.0F,
    -0.1F, 0.4F, -0.2F, 0.8F);
  const auto command_packet_values = tools::detail::command_packet_values(command_packet);
  assert(command_packet_values.at("fire") == 1);
  assert(std::abs(command_packet_values.at("pitch").get<float>() - 0.5F) < 1e-6F);
  assert(std::abs(command_packet_values.at("yaw").get<float>() - 0.2F) < 1e-6F);
  assert(std::abs(command_packet_values.at("yaw_acc").get<float>() - 0.8F) < 1e-6F);
  assert(!command_packet_values.contains("crc8"));
  const auto feedback_packet = io::make_infantry_feedback_packet(1, 0.1F, 0.2F, -0.3F);
  const auto feedback_packet_values = tools::detail::feedback_packet_values(feedback_packet);
  assert(feedback_packet_values.at("mode") == 1);
  assert(std::abs(feedback_packet_values.at("pitch").get<float>() - 0.2F) < 1e-6F);
  assert(!feedback_packet_values.contains("crc8"));

  auto v2_channel_result =
    tools::detail::create_target_values_channel(tools::detail::FoxgloveTargetTopic::outpost_v2);
  assert(v2_channel_result.has_value());
  auto v2_channel = std::move(v2_channel_result.value());
  assert(v2_channel.topic() == "/outpost/v2");
  const auto v2_schema = v2_channel.schema();
  assert(v2_schema.has_value());
  assert(v2_schema->encoding == "jsonschema");
  const auto v2_schema_json = nlohmann::json::parse(
    reinterpret_cast<const char *>(v2_schema->data),
    reinterpret_cast<const char *>(v2_schema->data) + v2_schema->data_len);
  assert(v2_schema_json.at("properties").contains("height_offset_1"));
  assert(v2_schema_json.at("properties").contains("height_offset_2"));
  return 0;
}

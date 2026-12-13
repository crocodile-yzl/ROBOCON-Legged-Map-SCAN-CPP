// Hand-written staged return task used between one delivery and the next pick.
#include "mission_runtime.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace mission_return_to_pickup_native {
namespace py = pybind11;
using O = py::object;

struct ReturnToPickupTask {};
struct Point { double x, y; };
struct Box { double x0, y0, x1, y1; };
struct Circle { double x, y, radius; };

O text(const std::string& value) { return py::str(value); }
O attr(const O& value, const char* name) { return mission_native::attr(value, name); }
O item(const O& value, py::ssize_t index) { return mission_native::item(value, py::int_(index)); }
void set_attr(const O& object, const char* name, const O& value) { mission_native::setattr(object, name, value); }
O np() { return py::module_::import("numpy"); }
O zero_command() { return np().attr("zeros")(3, py::arg("dtype") = np().attr("float32")); }
O command(double x, double y, double yaw) {
  return np().attr("array")(py::make_tuple(x, y, yaw), py::arg("dtype") = np().attr("float32"));
}
O asarray(const O& value, const O& dtype = py::none()) {
  if (dtype.is_none()) return np().attr("asarray")(value);
  return np().attr("asarray")(value, py::arg("dtype") = dtype);
}
Point point(const O& value) { return {item(value, 0).cast<double>(), item(value, 1).cast<double>()}; }
double wrap(double angle) {
  double wrapped = std::fmod(angle + M_PI, 2. * M_PI);
  if (wrapped < 0.) wrapped += 2. * M_PI;
  return wrapped - M_PI;
}
double distance(Point a, Point b) { return std::hypot(a.x - b.x, a.y - b.y); }
bool finite_point(Point p) { return std::isfinite(p.x) && std::isfinite(p.y); }
std::vector<Circle> obstacles_from(O value) {
  std::vector<Circle> obstacles;
  for (py::handle raw : value) {
    O row = py::reinterpret_borrow<O>(raw);
    obstacles.push_back({item(row, 0).cast<double>(), item(row, 1).cast<double>(), item(row, 2).cast<double>()});
  }
  return obstacles;
}
O obstacles_to_python(const std::vector<Circle>& obstacles) {
  py::list output;
  for (const Circle& obstacle : obstacles)
    output.append(py::make_tuple(obstacle.x, obstacle.y, obstacle.radius));
  return output;
}

O context_snapshot(const O& perception) {
  O alignment = attr(perception, "alignment");
  return py::make_tuple(attr(perception, "pose_source"), attr(perception, "raw_generation"),
                        attr(perception, "epoch"), attr(alignment, "revision"));
}

void fail(O self, const std::string& reason) {
  O state = attr(self, "t");
  set_attr(state, "state", text("failed"));
  set_attr(state, "note", text(reason));
}

bool ready(O self) {
  O mission = attr(self, "m"), target = attr(self, "target");
  O perception = attr(mission, "perception");
  O arm_side = py::module_::import("sim.config").attr("MISSION_ARM_SIDE");
  O arm = item(attr(attr(mission, "arms"), "arms"), py::int_(arm_side.cast<int>()));
  O current = mission_native::call(attr(mission, "_current_target"), {});
  const double age = attr(mission, "sensor_time").cast<double>() - attr(perception, "raw_stamp").cast<double>();
  const double max_age = py::module_::import("sim.config").attr("VISION_MAX_AGE").cast<double>();
  return py::len(attr(attr(mission, "cargo"), "carried")) == 0 &&
         attr(arm, "mode").equal(py::str("stow")) && current.ptr() == target.ptr() &&
         attr(target, "side").cast<int>() == 0 && attr(target, "deposited_zone").is_none() &&
         mission_native::truth(attr(perception, "estimator_valid")) &&
         mission_native::truth(mission_native::call(
             py::module_::import("sim.perception").attr("valid_estimate"), {attr(mission, "pose")})) &&
         age >= 0. && age <= max_age && context_snapshot(perception).equal(attr(self, "context"));
}

std::vector<Box> barrier_boxes(O self, double start_x, double goal_x) {
  std::vector<Box> boxes;
  O barriers = attr(attr(attr(attr(self, "m"), "planner"), "map"), "bar_aabbs");
  for (py::handle raw : barriers) {
    O bounds = py::reinterpret_borrow<O>(raw);
    O low = asarray(item(bounds, 0), np().attr("float64"));
    O high = asarray(item(bounds, 1), np().attr("float64"));
    if (py::len(low) != 2 || py::len(high) != 2) return {};
    Box box{item(low, 0).cast<double>(), item(low, 1).cast<double>(),
            item(high, 0).cast<double>(), item(high, 1).cast<double>()};
    if (!std::isfinite(box.x0) || !std::isfinite(box.y0) || !std::isfinite(box.x1) ||
        !std::isfinite(box.y1) || box.x0 > box.x1 || box.y0 > box.y1) return {};
    if (box.x1 >= goal_x && box.x0 <= start_x) boxes.push_back(box);
  }
  std::sort(boxes.begin(), boxes.end(), [](const Box& a, const Box& b) { return a.x0 < b.x0; });
  return boxes;
}

std::vector<Point> route_stages(O self) {
  O mission = attr(self, "m"), planner = attr(mission, "planner");
  Point start = point(attr(mission, "pose"));
  Point goal = point(attr(attr(self, "t"), "approach"));
  if (start.x <= goal.x) return {};

  const auto boxes = barrier_boxes(self, start.x, goal.x);
  if (boxes.empty()) return {};
  std::vector<std::vector<Box>> groups;
  for (const Box& box : boxes) {
    if (groups.empty()) {
      groups.emplace_back();
    } else {
      double right = -std::numeric_limits<double>::infinity();
      for (const Box& member : groups.back()) right = std::max(right, member.x1);
      if (box.x0 > right) groups.emplace_back();
    }
    groups.back().push_back(box);
  }
  if (groups.size() != 1) return {};

  std::vector<std::pair<double, double>> intervals;
  std::vector<std::pair<double, double>> raw;
  for (const Box& box : groups.front()) raw.emplace_back(box.y0, box.y1);
  std::sort(raw.begin(), raw.end());
  for (const auto& range : raw) {
    if (!intervals.empty() && range.first <= intervals.back().second)
      intervals.back().second = std::max(intervals.back().second, range.second);
    else intervals.push_back(range);
  }
  std::vector<std::pair<double, double>> gaps;
  for (size_t i = 1; i < intervals.size(); ++i)
    if (intervals[i - 1].second < 0. && intervals[i].first > 0.)
      gaps.emplace_back(intervals[i - 1].second, intervals[i].first);
  if (gaps.size() != 1) return {};

  O body = attr(planner, "body");
  const double crossing_heading = M_PI;
  const double half_width = attr(body, "radius").cast<double>() +
      attr(body, "offset").cast<double>() * std::abs(std::sin(crossing_heading));
  const auto [low, high] = gaps.front();
  if (high - low <= 2. * half_width) return {};
  double right = -std::numeric_limits<double>::infinity();
  double left = std::numeric_limits<double>::infinity();
  for (const Box& box : groups.front()) { right = std::max(right, box.x1); left = std::min(left, box.x0); }
  const double reserve = attr(body, "offset").cast<double>() + attr(body, "radius").cast<double>() + .10;
  const double middle = (low + high) * .5;
  std::vector<Point> stages{{right + reserve, start.y}, {right + reserve, middle},
                            {left - reserve, middle}, {goal.x, middle}, goal};
  O map = attr(planner, "map");
  const double x0 = attr(map, "x0").cast<double>(), x1 = attr(map, "x1").cast<double>();
  const double y0 = attr(map, "y0").cast<double>(), y1 = attr(map, "y1").cast<double>();
  for (Point p : stages)
    if (!finite_point(p) || p.x < x0 || p.x > x1 || p.y < y0 || p.y > y1) return {};
  return stages;
}

std::vector<Point> direct_stage(O self, Point start, Point goal) {
  O mission = attr(self, "m"), planner = attr(mission, "planner");
  const double heading = attr(self, "heading_reference").cast<double>();
  if (!finite_point(start) || !finite_point(goal) || !std::isfinite(heading)) return {};
  const size_t count = std::max<size_t>(1, static_cast<size_t>(std::ceil(distance(start, goal) / .02)));
  const auto& obstacles = obstacles_from(attr(self, "cargo_obstacles"));
  std::vector<Point> points;
  for (size_t i = 0; i <= count; ++i) {
    const double ratio = static_cast<double>(i) / count;
    Point p{start.x + (goal.x - start.x) * ratio, start.y + (goal.y - start.y) * ratio};
    O free = mission_native::call(attr(planner, "free_pose"),
                                  {py::float_(p.x), py::float_(p.y), py::float_(heading)});
    if (!mission_native::truth(free)) return {};
    for (const Circle& circle : obstacles)
      if (std::hypot(p.x - circle.x, p.y - circle.y) <= circle.radius) return {};
    points.push_back(p);
  }
  return points;
}

bool parse_endpoint(const O& value, Point& output) {
  try {
    O array = np().attr("asarray")(value, py::arg("dtype") = np().attr("float64"));
    if (array.attr("ndim").cast<int>() != 1) return false;
    const py::ssize_t size = py::len(array);
    if (size != 2 && size != 3) return false;
    if (!mission_native::truth(np().attr("isfinite")(array).attr("all")())) return false;
    output = {item(array, 0).cast<double>(), item(array, 1).cast<double>()};
    return true;
  } catch (py::error_already_set& error) {
    PyErr_Clear();
    return false;
  }
}

bool parse_heading(const O& value, double& output) {
  try {
    O array = np().attr("asarray")(value, py::arg("dtype") = np().attr("float64"));
    if (array.attr("ndim").cast<int>() != 0) return false;
    output = array.cast<double>();
    return std::isfinite(output);
  } catch (py::error_already_set& error) {
    PyErr_Clear();
    return false;
  }
}

bool command_safe(O self, const std::vector<double>& pose, const std::vector<double>& twist) {
  for (double value : pose) if (!std::isfinite(value)) return false;
  for (double value : twist) if (!std::isfinite(value)) return false;
  for (int i = 0; i <= 15; ++i) {
    const double stamp = .3 * i / 15.;
    const double x = pose[0], y = pose[1], yaw = pose[2];
    const double vx = twist[0], vy = twist[1], wz = twist[2];
    const double angle = yaw + wz * stamp;
    double px, py;
    if (std::abs(wz) < 1e-9) {
      px = x + (std::cos(yaw) * vx - std::sin(yaw) * vy) * stamp;
      py = y + (std::sin(yaw) * vx + std::cos(yaw) * vy) * stamp;
    } else {
      px = x + (vx * (std::sin(angle) - std::sin(yaw)) + vy * (std::cos(angle) - std::cos(yaw))) / wz;
      py = y + (vx * (std::cos(yaw) - std::cos(angle)) + vy * (std::sin(angle) - std::sin(yaw))) / wz;
    }
    O free = mission_native::call(attr(attr(attr(self, "m"), "planner"), "free_pose"),
                                  {py::float_(px), py::float_(py), py::float_(angle)});
    if (!mission_native::truth(free)) return false;
    const auto& obstacles = obstacles_from(attr(self, "cargo_obstacles"));
    for (const Circle& circle : obstacles)
      if (std::hypot(px - circle.x, py - circle.y) <= circle.radius) return false;
  }
  return true;
}

O initialize(O self, O mission, O target) {
  set_attr(self, "m", mission);
  set_attr(self, "target", target);
  O state_type = py::module_::import("sim.mission").attr("TaskState");
  O state = mission_native::call(state_type, {text("return_to_pickup")},
      {{"target", attr(target, "index")}, {"timeout", py::float_(35.)},
       {"state", text("orient_inward")},
       {"note", text("放置完成 · 返回箱 #" + std::to_string(attr(target, "index").cast<int>()) + " 观察位")} });
  set_attr(self, "t", state);

  O perception = attr(mission, "perception");
  set_attr(self, "context", context_snapshot(perception));
  O follower_type = py::module_::import("sim.scan_planner").attr("ScanPathFollower");
  set_attr(self, "follower", mission_native::call(follower_type, {attr(mission, "planner")}));

  O prior_map = attr(perception, "landmarks");
  O prior = attr(prior_map, "get")(attr(target, "index"), attr(target, "initial"));
  prior = asarray(prior, np().attr("float64"));
  if (py::len(prior) != 3 || !mission_native::truth(np().attr("isfinite")(prior).attr("all")())) {
    fail(self, "下一箱观察先验无效");
    return py::none();
  }
  Point goal{item(prior, 0).cast<double>() - 1.5, item(prior, 1).cast<double>() + .2};
  set_attr(state, "approach", py::make_tuple(goal.x, goal.y));
  if (!mission_native::truth(mission_native::call(attr(self, "_ready"), {}))) {
    fail(self, "返回取货前载荷、收臂或定位上下文无效");
    return py::none();
  }

  std::vector<Circle> obstacles;
  O positions = attr(perception, "positions"), landmarks = attr(perception, "landmarks");
  for (py::handle raw : attr(attr(mission, "cargo"), "cargo")) {
    O cargo = py::reinterpret_borrow<O>(raw);
    if (attr(cargo, "side").cast<int>() != 0) continue;
    O source = attr(cargo, "deposited_zone").is_none() ? landmarks : positions;
    O xyz = asarray(attr(source, "get")(attr(cargo, "index"), attr(cargo, "initial")), np().attr("float64"));
    if (py::len(xyz) != 3 || !mission_native::truth(np().attr("isfinite")(xyz).attr("all")())) {
      fail(self, "返回路径箱体地图先验无效");
      return py::none();
    }
    const double extra = cargo.ptr() == target.ptr() ? .04 : 0.;
    obstacles.push_back({item(xyz, 0).cast<double>(), item(xyz, 1).cast<double>(),
        .10 + py::module_::import("sim.config").attr("ROBOT_RADIUS").cast<double>() + extra});
  }
  O obstacle_values = obstacles_to_python(obstacles);
  set_attr(self, "cargo_obstacles", obstacle_values);
  set_attr(self, "crossing_heading", py::float_(M_PI));

  auto stages = route_stages(self);
  if (stages.empty()) { fail(self, "返回中央通道地图分组或间隙无效"); return py::none(); }
  const double lane_delta = stages[1].y - point(attr(mission, "pose")).y;
  const double crossing_heading = M_PI;
  const double inward = std::abs(lane_delta) > .06 ? std::copysign(M_PI / 2., lane_delta) : crossing_heading;
  set_attr(self, "inward_heading", py::float_(inward));
  set_attr(self, "west_aligned", py::bool_(false));
  set_attr(self, "turn_blocked_elapsed", py::float_(0.));

  std::vector<Point> path{point(attr(mission, "pose"))};
  size_t central_turn_index = 0;
  for (size_t i = 0; i < stages.size(); ++i) {
    const double heading = i < 2 ? inward : crossing_heading;
    set_attr(self, "heading_reference", py::float_(heading));
    O direct_value = mission_native::call(attr(self, "_direct_stage"),
        {py::make_tuple(path.back().x, path.back().y), py::make_tuple(stages[i].x, stages[i].y)});
    std::vector<Point> direct;
    if (!direct_value.is_none()) {
      for (py::handle raw : direct_value) direct.push_back(point(py::reinterpret_borrow<O>(raw)));
    }
    if (!direct.empty()) {
      path.insert(path.end(), direct.begin() + 1, direct.end());
    } else {
      O start = py::make_tuple(path.back().x, path.back().y, heading);
      O goal_value = py::make_tuple(stages[i].x, stages[i].y);
      O plan = mission_native::call(attr(attr(mission, "planner"), "plan"), {start, goal_value},
          {{"obstacles", obstacle_values}, {"clear_start", py::bool_(true)}, {"clear_goal", py::bool_(false)}});
      if (!mission_native::truth(attr(plan, "ok"))) {
        O failure = py::hasattr(attr(mission, "planner"), "last_failure") ? attr(attr(mission, "planner"), "last_failure") : py::str("");
        std::string suffix = failure.cast<std::string>();
        fail(self, "返回下一箱分段路径不可行" + (suffix.empty() ? "" : "：" + suffix));
        return py::none();
      }
      for (py::handle raw : attr(plan, "points")) {
        O value = py::reinterpret_borrow<O>(raw);
        Point p = point(value);
        if (path.size() == 1 && p.x == path.back().x && p.y == path.back().y) continue;
        path.push_back(p);
      }
    }
    if (i == 1) central_turn_index = path.size() - 1;
  }
  if (path.size() < 2) { fail(self, "返回下一箱分段路径无效"); return py::none(); }
  O points = py::list();
  double length = 0.;
  for (size_t i = 0; i < path.size(); ++i) {
    py::reinterpret_borrow<py::list>(points).append(py::make_tuple(path[i].x, path[i].y));
    if (i) length += distance(path[i - 1], path[i]);
  }
  set_attr(state, "points", points);
  O path_plan_type = py::module_::import("sim.scan_planner").attr("PathPlan");
  O path_plan = mission_native::call(path_plan_type, {points, py::float_(length), py::bool_(true)});
  mission_native::call(attr(attr(self, "follower"), "set"), {path_plan});
  set_attr(self, "central_turn_index", py::int_(central_turn_index));
  set_attr(self, "heading_reference", py::float_(inward));
  return py::none();
}

O route_stages_method(O self) {
  auto stages = route_stages(self);
  if (stages.empty()) return py::none();
  py::list output;
  for (Point p : stages) output.append(py::make_tuple(p.x, p.y));
  return output;
}

O direct_stage_method(O self, O start, O goal) {
  Point start_point{}, goal_point{};
  double heading = 0.;
  if (!parse_endpoint(start, start_point) || !parse_endpoint(goal, goal_point) ||
      !parse_heading(attr(self, "heading_reference"), heading)) return py::none();
  auto result = direct_stage(self, start_point, goal_point);
  if (result.empty()) return py::none();
  py::list output;
  for (Point p : result) output.append(py::make_tuple(p.x, p.y));
  return output;
}

O command_safe_method(O self, O pose_object, O command_object) {
  std::vector<double> pose, twist;
  for (int i = 0; i < 3; ++i) { pose.push_back(item(pose_object, i).cast<double>()); twist.push_back(item(command_object, i).cast<double>()); }
  return py::bool_(command_safe(self, pose, twist));
}

O tick(O self, O dt) {
  O state = attr(self, "t"), mission = attr(self, "m"), follower = attr(self, "follower");
  set_attr(state, "elapsed", mission_native::add(attr(state, "elapsed"), dt));
  if (attr(state, "state").equal(py::str("failed"))) return zero_command();
  if (!mission_native::truth(mission_native::call(attr(self, "_ready"), {})) ||
      attr(state, "elapsed").cast<double>() > attr(state, "timeout").cast<double>()) {
    fail(self, "返回下一箱超时或载荷、收臂、定位上下文失效");
    return zero_command();
  }

  O pose_object = asarray(attr(mission, "pose"), np().attr("float64"));
  std::vector<double> pose;
  for (int i = 0; i < 3; ++i) pose.push_back(item(pose_object, i).cast<double>());
  const std::string state_name = attr(state, "state").cast<std::string>();
  if (state_name == "orient_inward" || state_name == "orient_west") {
    const double error = wrap(attr(self, "heading_reference").cast<double>() - pose[2]);
    if (std::abs(error) <= py::module_::import("sim.config").attr("PLACE_HEADING_TOLERANCE").cast<double>()) {
      if (state_name == "orient_west") set_attr(self, "west_aligned", py::bool_(true));
      set_attr(state, "state", py::str("approach"));
      set_attr(self, "turn_blocked_elapsed", py::float_(0.));
      mission_native::call(attr(follower, "reset_progress"), {});
      return zero_command();
    }
    const double limit = py::module_::import("sim.config").attr("PLACE_HEADING_RATE_LIMIT").cast<double>();
    O cmd = command(0., 0., std::clamp(2. * error, -limit, limit));
    const bool safe = mission_native::truth(mission_native::call(
        attr(self, "_command_safe"), {pose_object, cmd}));
    set_attr(follower, "blocked", py::bool_(!safe));
    if (!safe) {
      set_attr(self, "turn_blocked_elapsed", mission_native::add(attr(self, "turn_blocked_elapsed"), dt));
      O stats = attr(follower, "local_stats");
      mission_native::setitem(stats, py::str("brakes"), mission_native::add(mission_native::item(stats, py::str("brakes")), py::int_(1)));
      O planner_stats = attr(attr(mission, "planner"), "stats");
      mission_native::setitem(planner_stats, py::str("local_blocked"), mission_native::add(mission_native::item(planner_stats, py::str("local_blocked")), py::int_(1)));
    } else {
      set_attr(self, "turn_blocked_elapsed", py::float_(0.));
      O stats = attr(follower, "local_stats");
      mission_native::setitem(stats, py::str("sweeps"), mission_native::add(mission_native::item(stats, py::str("sweeps")), py::int_(1)));
    }
    if (attr(self, "turn_blocked_elapsed").cast<double>() >= 2.) {
      fail(self, "返回取货转向轨迹受阻");
      return zero_command();
    }
    return safe ? cmd : zero_command();
  }

  O points = attr(attr(follower, "plan"), "points");
  size_t index = attr(follower, "index").cast<size_t>();
  const size_t central = attr(self, "central_turn_index").cast<size_t>();
  while (index < static_cast<size_t>(py::len(points)) - 1 &&
         distance(point(item(points, index)), {pose[0], pose[1]}) < .06) {
    if (!mission_native::truth(attr(self, "west_aligned")) && index == central) {
      set_attr(self, "heading_reference", attr(self, "crossing_heading"));
      set_attr(state, "state", py::str("orient_west"));
      set_attr(self, "turn_blocked_elapsed", py::float_(0.));
      mission_native::call(attr(follower, "reset_progress"), {});
      return zero_command();
    }
    ++index;
    set_attr(follower, "index", py::int_(index));
  }

  Point target = point(item(points, static_cast<py::ssize_t>(index)));
  Point delta{target.x - pose[0], target.y - pose[1]};
  const double d = std::hypot(delta.x, delta.y);
  double remain = d;
  for (size_t i = index; i + 1 < static_cast<size_t>(py::len(points)); ++i)
    remain += distance(point(item(points, i)), point(item(points, i + 1)));
  if (index == static_cast<size_t>(py::len(points)) - 1 && d < .18) {
    set_attr(state, "state", py::str("done"));
    set_attr(state, "note", py::str("已到下一箱观察位 · 交给原取箱校准"));
    return zero_command();
  }

  double vx = 0., vy = 0.;
  if (d > 1e-9) {
    const double speed = std::min(.45, std::max(.25, 2. * d));
    vx = delta.x / d * speed; vy = delta.y / d * speed;
  }
  const double c = std::cos(pose[2]), s = std::sin(pose[2]);
  const double yaw_rate = std::clamp(2. * wrap(attr(self, "heading_reference").cast<double>() - pose[2]),
      -py::module_::import("sim.config").attr("PLACE_HEADING_RATE_LIMIT").cast<double>(),
      py::module_::import("sim.config").attr("PLACE_HEADING_RATE_LIMIT").cast<double>());
  O cmd = command(c * vx + s * vy, -s * vx + c * vy, yaw_rate);
  O limits = asarray(py::module_::import("sim.config").attr("CMD_LIMITS"), np().attr("float64"));
  cmd = np().attr("clip")(cmd, -limits, limits).attr("astype")(np().attr("float32"));
  const bool safe = mission_native::truth(mission_native::call(
      attr(self, "_command_safe"), {pose_object, cmd}));
  set_attr(follower, "blocked", py::bool_(!safe));
  O stats = attr(follower, "local_stats");
  if (safe) {
    mission_native::setitem(stats, py::str("sweeps"), mission_native::add(mission_native::item(stats, py::str("sweeps")), py::int_(1)));
  } else {
    mission_native::setitem(stats, py::str("brakes"), mission_native::add(mission_native::item(stats, py::str("brakes")), py::int_(1)));
    O planner_stats = attr(attr(mission, "planner"), "stats");
    mission_native::setitem(planner_stats, py::str("local_blocked"), mission_native::add(mission_native::item(planner_stats, py::str("local_blocked")), py::int_(1)));
  }
  mission_native::call(attr(follower, "_advance_stall"), {pose_object, dt, py::float_(remain)});
  if (mission_native::truth(attr(follower, "stuck"))) {
    fail(self, "返回下一箱命令轨迹受阻或无进展");
    return zero_command();
  }
  return safe ? cmd : zero_command();
}

O on_stuck(O self, O /*mission*/) { fail(self, "返回下一箱底盘停滞"); return py::none(); }
O done(O self) {
  O states = py::make_tuple(py::str("done"), py::str("failed"));
  return py::bool_(mission_native::contains(states, attr(attr(self, "t"), "state")));
}

void bind_mission_return_to_pickup(py::module_& module) {
  module.attr("RETURN_TO_PICKUP_BACKEND") = "native-cpp";
  auto cls = py::class_<ReturnToPickupTask>(module, "ReturnToPickupTask", py::dynamic_attr());
  cls.def(py::init<>());
  cls.def("_initialize", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"mission", "target"}, {O(), O()}, 2);
    return initialize(self, values[0], values[1]);
  });
  cls.def("_route_stages", [](O self) { return route_stages_method(self); });
  cls.def("_direct_stage", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"start", "goal"}, {O(), O()}, 2);
    return direct_stage_method(self, values[0], values[1]);
  });
  cls.def("_command_safe", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"pose", "command"}, {O(), O()}, 2);
    return command_safe_method(self, values[0], values[1]);
  });
  cls.def("_ready", [](O self) { return py::bool_(ready(self)); });
  cls.def("_fail", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"note"}, {O()}, 1);
    fail(self, values[0].cast<std::string>()); return py::none();
  });
  cls.def("tick", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"dt"}, {O()}, 1);
    return tick(self, values[0]);
  });
  cls.def("on_stuck", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"mission"}, {O()}, 1);
    return on_stuck(self, values[0]);
  });
  cls.def_property_readonly("done", [](O self) { return done(self); });
}

}  // namespace mission_return_to_pickup_native

void bind_mission_return_to_pickup(pybind11::module_& module) {
  mission_return_to_pickup_native::bind_mission_return_to_pickup(module);
}

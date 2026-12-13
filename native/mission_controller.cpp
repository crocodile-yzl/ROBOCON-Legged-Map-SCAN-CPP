// Hand-written native mission scheduler.
// Task executors are still generated from the frozen migration reference;
// this file owns mission-level decisions and task hand-offs.
#include "mission_runtime.hpp"

#include <cmath>
#include <algorithm>
#include <limits>
#include <optional>
#include <string>
#include <sstream>
#include <iomanip>
#include <vector>

namespace mission_controller_native {
namespace py = pybind11;
using namespace pybind11::literals;
using O = py::object;

O borrow(py::handle value) { return py::reinterpret_borrow<O>(value); }
O item(const O& value, py::ssize_t index) { return mission_native::item(value, py::int_(index)); }
O item(const O& value, const O& key) { return mission_native::item(value, key); }
void put(const O& value, const O& key, const O& replacement) { mission_native::setitem(value, key, replacement); }
bool equals(const O& lhs, const O& rhs) { return lhs.equal(rhs); }
bool equals(const O& lhs, const char* rhs) { return lhs.equal(py::str(rhs)); }

O list_of(std::initializer_list<O> values) {
  py::list out;
  for (const O& value : values) out.append(value);
  return out;
}

std::vector<O> objects(const O& iterable) {
  std::vector<O> out;
  for (py::handle value : iterable) out.push_back(borrow(value));
  return out;
}

struct MissionController {};

O module_attr(const char* module, const char* name) {
  return py::module_::import(module).attr(name);
}

O none() { return py::none(); }
O str(const std::string& value) { return py::str(value); }
O zeros3() {
  auto np = py::module_::import("numpy");
  return np.attr("zeros")(3, py::arg("dtype") = np.attr("float32"));
}
O f32_array(std::initializer_list<float> values) {
  auto np = py::module_::import("numpy");
  return np.attr("array")(py::cast(values), py::arg("dtype") = np.attr("float32"));
}
bool is_none(const O& value) { return value.is_none(); }
bool truth(const O& value) { return value.cast<bool>(); }
double number(const O& value) { return value.cast<double>(); }
std::string string_value(const O& value) { return value.cast<std::string>(); }
O attr_or(const O& value, const char* name, O fallback = py::none()) {
  return py::hasattr(value, name) ? value.attr(name) : fallback;
}
void set(O& object, const char* name, O value) { object.attr(name) = std::move(value); }
O task_type(const char* name) { return module_attr("sim.mission", name); }
O config(const char* name) { return module_attr("sim.config", name); }

O initialize(O self, O cargo, O planner, O scoring, O start) {
  set(self, "cargo", cargo);
  set(self, "planner", planner);
  set(self, "scoring", scoring);
  set(self, "start_xy", py::tuple(start));
  set(self, "task", none());
  set(self, "pose", py::module_::import("numpy").attr("zeros")(3, py::arg("dtype") = py::module_::import("numpy").attr("float64")));
  set(self, "mission_time", py::float_(0.));
  set(self, "started", py::bool_(false));
  set(self, "finished", py::bool_(false));
  set(self, "decision_path", py::make_tuple("root"));
  set(self, "reason", str("等待启动"));
  set(self, "action", str("idle"));
  set(self, "node_states", py::dict());
  set(self, "logs", py::list());
  set(self, "unreachable", py::set());
  set(self, "delivery_failures", py::int_(0));
  set(self, "stuck_events", py::int_(0));
  set(self, "_stuck_pose", none());
  set(self, "_stuck_elapsed", py::float_(0.));
  set(self, "_backoff_remaining", py::float_(0.));
  set(self, "last_decision_time", py::float_(-1.));
  set(self, "bar_crossed", py::bool_(false));
  set(self, "bar_latch", py::bool_(false));
  set(self, "carried_prev", py::int_(0));
  set(self, "delivered_total", py::int_(0));
  set(self, "_last_log", str(""));
  set(self, "_status_text", str("待机"));
  set(self, "m_robot", none());
  set(self, "arms", none());
  set(self, "debug_arm_truth", py::bool_(false));
  set(self, "perception", none());
  set(self, "refresh_callback", none());
  set(self, "sensor_time", py::float_(0.));
  set(self, "search_attempts", py::dict());
  self.attr("_reset_sequence")();
  return none();
}

O log(O self, O message, O kind) {
  const auto message_text = string_value(message);
  if (message_text == string_value(self.attr("_last_log"))) return none();

  set(self, "_last_log", message);
  const auto timestamp = std::round(number(self.attr("mission_time")) * 10.) / 10.;
  O entry = py::dict("t"_a=timestamp, "kind"_a=kind, "text"_a=message);
  O logs = self.attr("logs");
  logs.attr("append")(entry);
  if (py::len(logs) > 40) set(self, "logs", item(logs, mission_native::slice(py::int_(-40), py::none(), py::none())));
  std::ostringstream line;
  line << "[mission " << std::fixed << std::setprecision(2) << number(self.attr("mission_time"))
       << "s] " << string_value(kind) << ": " << message_text;
  py::module_::import("builtins").attr("print")(line.str(), py::arg("flush") = true);
  return none();
}

O reset_sequence(O self) {
  O cargo = self.attr("cargo").attr("cargo");
  std::vector<std::pair<int, O>> ordered;
  for (O box : objects(cargo)) ordered.emplace_back(box.attr("index").cast<int>(), box);
  std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
    const auto ax = (item(a.second.attr("initial"), 0)).template cast<double>();
    const auto bx = (item(b.second.attr("initial"), 0)).template cast<double>();
    const auto ay = (item(a.second.attr("initial"), 1)).template cast<double>();
    const auto by = (item(b.second.attr("initial"), 1)).template cast<double>();
    if (ax != bx) return ax > bx;
    if (ay != by) return ay < by;
    return a.first < b.first;
  });
  py::tuple sequence(ordered.size());
  for (size_t i = 0; i < ordered.size(); ++i) sequence[i] = py::int_(ordered[i].first);
  set(self, "sequence", sequence);
  set(self, "sequence_cursor", py::int_(0));
  set(self, "blocked_reason", none());
  set(self, "delivery_target", none());
  set(self, "delivery_category", none());
  return none();
}

O reset(O self, O start) {
  set(self, "start_xy", py::tuple(start));
  set(self, "task", none());
  self.attr("pose").attr("__setitem__")(py::slice(), py::module_::import("numpy").attr("zeros")(3));
  set(self, "mission_time", py::float_(0.));
  set(self, "started", py::bool_(false));
  set(self, "finished", py::bool_(false));
  set(self, "decision_path", py::make_tuple("root"));
  set(self, "reason", str("等待启动"));
  set(self, "action", str("idle"));
  set(self, "logs", py::list());
  set(self, "unreachable", py::set());
  set(self, "search_attempts", py::dict());
  set(self, "delivery_failures", py::int_(0));
  set(self, "stuck_events", py::int_(0));
  set(self, "_stuck_pose", none());
  set(self, "_stuck_elapsed", py::float_(0.));
  set(self, "_backoff_remaining", py::float_(0.));
  set(self, "bar_crossed", py::bool_(false));
  set(self, "bar_latch", py::bool_(false));
  set(self, "carried_prev", py::int_(0));
  set(self, "delivered_total", py::int_(0));
  set(self, "_status_text", str("待机"));
  set(self, "_last_log", str(""));
  set(self, "node_states", py::dict());
  set(self, "last_decision_time", py::float_(-1.));
  self.attr("_reset_sequence")();
  return none();
}

O current_target(O self) {
  const auto cursor = self.attr("sequence_cursor").cast<size_t>();
  O sequence = self.attr("sequence");
  if (cursor >= py::len(sequence)) return none();
  const int target_id = item(sequence, static_cast<py::ssize_t>(cursor)).cast<int>();
  for (O box : objects(self.attr("cargo").attr("cargo")))
    if (box.attr("index").cast<int>() == target_id) return box;
  return none();
}

O block_sequence(O self, O note) {
  const auto reason = std::string("顺序任务停止：") + string_value(note) + "；请重置后重试";
  set(self, "blocked_reason", note);
  set(self, "reason", str(reason));
  set(self, "_status_text", str(reason));
  set(self, "action", str("blocked"));
  set(self, "decision_path", list_of({str("root"), str("guard"), str("blocked")}));
  set(self, "node_states", py::dict("guard"_a="active", "blocked"_a="active"));
  set(self, "_backoff_remaining", py::float_(0.));
  self.attr("log")(str(reason), str("warn"));
  return none();
}

O start(O self) {
  if (!self.attr("blocked_reason").is_none()) {
    self.attr("log")("当前顺序箱失败已锁存 · 请重置，不能跳箱继续", "warn");
    return none();
  }
  if (truth(self.attr("started"))) return none();
  set(self, "started", py::bool_(true));
  set(self, "finished", py::bool_(false));
  set(self, "task", none());
  std::string order;
  for (O id : objects(self.attr("sequence"))) {
    if (!order.empty()) order += " → ";
    order += std::to_string(id.cast<int>());
  }
  self.attr("log")(str("右臂逐列任务启动 · 顺序 " + order + " · 抓一个送一个"), "start");
  return none();
}

O position(O self, O cargo) {
  O arms = self.attr("arms"), robot = self.attr("m_robot");
  if (cargo.attr("side").cast<int>() != 0 && !arms.is_none() && !robot.is_none()) {
    O pose = robot.attr("pose")();
    O carried = arms.attr("carried_box_pose")(cargo.attr("side"), item(pose, 1));
    return py::module_::import("numpy").attr("asarray")(item(carried, 0), py::arg("dtype") = py::module_::import("numpy").attr("float64"));
  }
  O perception = self.attr("perception");
  if (!perception.is_none()) return perception.attr("position")(cargo);
  return py::module_::import("numpy").attr("asarray")(cargo.attr("initial"), py::arg("dtype") = py::module_::import("numpy").attr("float64"));
}

O category(O self, O cargo) {
  O perception = self.attr("perception");
  return perception.is_none() ? none() : perception.attr("category")(cargo);
}
O observation(O self, O cargo) {
  O perception = self.attr("perception");
  return perception.is_none() ? none() : perception.attr("observation")(cargo, self.attr("sensor_time"));
}
O refresh_perception(O self) {
  O callback = self.attr("refresh_callback");
  if (!callback.is_none()) callback();
  return none();
}
O zone_observation(O self, O category_value) {
  O perception = self.attr("perception");
  if (perception.is_none()) return none();
  O result = perception.attr("zone")(category_value, self.attr("sensor_time"));
  return result.attr("level").is_none() ? none() : result;
}
O zone_capacity(O self, O category_value) {
  O zone = self.attr("zone_observation")(category_value);
  if (zone.is_none()) return none();
  int carried_count = 0;
  for (O cargo : objects(self.attr("cargo").attr("carried")))
    if (equals(self.attr("category")(cargo), category_value)) ++carried_count;
  return py::int_(zone.attr("level").cast<int>() + carried_count);
}

double distance_to(O self, O cargo) {
  O p = self.attr("_pos")(cargo);
  O pose = self.attr("pose");
  return std::hypot(item(p, 0).cast<double>() - item(pose, 0).cast<double>(),
                    item(p, 1).cast<double>() - item(pose, 1).cast<double>());
}

O pair_candidates(O self, O category_value) {
  std::vector<O> carried_positions;
  for (O cargo : objects(self.attr("cargo").attr("carried"))) carried_positions.push_back(self.attr("_pos")(cargo));
  py::list result;
  for (O cargo : objects(self.attr("cargo").attr("cargo"))) {
    if (cargo.attr("side").cast<int>() != 0 || !equals(self.attr("category")(cargo), category_value) ||
        !cargo.attr("deposited_zone").is_none() || self.attr("unreachable").contains(cargo.attr("index"))) continue;
    O p = self.attr("_pos")(cargo);
    bool blocked = false;
    for (const O& q : carried_positions)
      if (std::hypot(item(p, 0).cast<double>() - item(q, 0).cast<double>(),
                     item(p, 1).cast<double>() - item(q, 1).cast<double>()) < .55) blocked = true;
    if (!blocked) result.append(cargo);
  }
  return result;
}

O choose_category(O self) {
  O best = none();
  double best_score = -std::numeric_limits<double>::infinity();
  for (O category_value : objects(config("CATEGORIES"))) {
    std::vector<O> remaining;
    for (O cargo : objects(self.attr("cargo").attr("cargo"))) {
      if (cargo.attr("side").cast<int>() == 0 && equals(self.attr("category")(cargo), category_value) &&
          cargo.attr("deposited_zone").is_none() && !self.attr("unreachable").contains(cargo.attr("index"))) remaining.push_back(cargo);
    }
    O capacity = self.attr("_zone_capacity")(category_value);
    if (remaining.empty() || (!capacity.is_none() && capacity.cast<int>() >= 2)) continue;
    O nearest = *std::min_element(remaining.begin(), remaining.end(), [&](O a, O b) { return distance_to(self, a) < distance_to(self, b); });
    const auto count = static_cast<double>(std::min<size_t>(2, remaining.size()));
    double score = 2.2 * count - .55 * distance_to(self, nearest);
    if (!capacity.is_none() && capacity.cast<int>() >= 1) score -= .6;
    if (score > best_score) { best_score = score; best = py::make_tuple(score, category_value, nearest); }
  }
  return best;
}

O decide(O self, O /*dt*/) {
  set(self, "node_states", py::dict());
  O carried = self.attr("cargo").attr("carried");
  const auto carry_limit = config("CARRY_LIMIT").cast<int>();
  const auto arm_side = config("MISSION_ARM_SIDE").cast<int>();
  if (!self.attr("blocked_reason").is_none()) { set(self, "action", str("blocked")); return str("blocked"); }
  if (py::len(carried) > carry_limit) { self.attr("_block_sequence")("载荷不符合仅右臂单箱策略"); return str("blocked"); }
  for (O cargo : objects(carried)) if (cargo.attr("side").cast<int>() != arm_side) {
    self.attr("_block_sequence")("载荷不符合仅右臂单箱策略"); return str("blocked");
  }
  O robot = self.attr("m_robot");
  if (!robot.is_none() && truth(robot.attr("fallen")())) {
    set(self, "decision_path", list_of({str("root"), str("guard"), str("recover")}));
    set(self, "node_states", py::dict("guard"_a="active", "recover"_a="active"));
    set(self, "reason", str("姿态异常 · 安全恢复")); set(self, "action", str("recover")); return str("recover");
  }
  if (py::len(carried)) {
    O cargo = item(carried, 0), category_value = self.attr("category")(cargo);
    const bool valid = !category_value.is_none();
    O action = str(valid ? "deliver" : "wait");
    set(self, "action", action);
    std::string reason = valid ? "右臂持箱 #" + std::to_string(cargo.attr("index").cast<int>()) + " · 立即投放 " +
      string_value(item(config("CATEGORY_ZH"), category_value)) : "持箱类别未知 · 原地等待视觉确认";
    set(self, "reason", str(reason));
    set(self, "decision_path", list_of({str("root"), str("full"), action}));
    py::dict states;
    states["full"] = "active";
    put(states, action, py::str("active"));
    set(self, "node_states", std::move(states));
    return action;
  }
  const double time_left = config("MISSION_SECONDS").cast<double>() - self.attr("mission_time").cast<double>();
  if (time_left < 16.) {
    set(self, "decision_path", list_of({str("root"), str("guard"), str("return")}));
    set(self, "node_states", py::dict("guard"_a="active", "return"_a="active"));
    set(self, "reason", str("剩余时间不足 · 返回启动区")); set(self, "action", str("return")); return str("return");
  }
  O target = self.attr("_current_target")();
  std::string action;
  std::string reason;
  if (target.is_none()) { action = "done"; reason = "逐列搬运序列完成 · 返回启动区"; }
  else if (target.attr("side").cast<int>() != 0 || !target.attr("deposited_zone").is_none()) {
    self.attr("_block_sequence")(str("当前箱 #" + std::to_string(target.attr("index").cast<int>()) + " 状态异常，不能自动越过"));
    return str("blocked");
  } else if (!self.attr("category")(target).is_none() && !self.attr("observation")(target).is_none()) {
    action = "pick_new";
    reason = "右臂抓取顺序箱 #" + std::to_string(target.attr("index").cast<int>()) + " (" +
      std::to_string(self.attr("sequence_cursor").cast<int>() + 1) + "/" + std::to_string(py::len(self.attr("sequence"))) + ")";
  } else {
    action = "observe";
    reason = "只观察顺序箱 #" + std::to_string(target.attr("index").cast<int>()) + " · 等待新鲜类别/深度/定位";
  }
  O action_obj = str(action);
  set(self, "action", action_obj); set(self, "reason", str(reason));
  set(self, "decision_path", list_of({str("root"), str("empty"), action_obj}));
  py::dict states;
  states["empty"] = "active";
  put(states, action_obj, py::str("active"));
  set(self, "node_states", std::move(states));
  return action_obj;
}

O finish_task(O self) {
  O task = self.attr("task"), state = task.attr("t").attr("state");
  if (equals(state, "failed")) {
    O target = self.attr("_current_target")();
    O sequence = self.attr("sequence");
    std::string index = target.is_none() ? "?" : std::to_string(item(sequence, self.attr("sequence_cursor").cast<py::ssize_t>()).cast<int>());
    self.attr("_block_sequence")(str("箱 #" + index + "：" + string_value(task.attr("t").attr("note"))));
    return py::bool_(false);
  }
  if (py::isinstance(task, task_type("DeliverTask"))) {
    O target = self.attr("_current_target")();
    O released = none();
    const int target_id = self.attr("delivery_target").cast<int>();
    for (O box : objects(self.attr("cargo").attr("cargo"))) if (box.attr("index").cast<int>() == target_id) released = box;
    O perception = self.attr("perception");
    const bool debug_known = truth(attr_or(perception, "debug_known_boxes", py::bool_(false)));
    const bool invalid = target.is_none() || released.is_none() || !released.is(target) || !equals(state, "done") ||
      task.attr("placed").cast<int>() < 1 || released.attr("side").cast<int>() != 0 ||
      !equals(released.attr("deposited_zone"), self.attr("delivery_category")) ||
      (debug_known && !truth(task.attr("placement_verified")));
    if (invalid) { self.attr("_block_sequence")("投放结束但当前顺序箱未确认释放，拒绝推进"); return py::bool_(false); }
    O adopted = perception.attr("adopt_place_anchor")(task.attr("place_anchor"), self.attr("pose"), self.attr("sensor_time"));
    if (adopted.is_none()) { self.attr("_block_sequence")("放置XY定位无法移交导航，保持停止"); return py::bool_(false); }
    set(self, "pose", adopted.attr("copy")());
    self.attr("log")(str("顺序箱 #" + std::to_string(target.attr("index").cast<int>()) + " 已释放且投放任务完成"), "delivery");
    self.attr("sequence_cursor") = self.attr("sequence_cursor").cast<int>() + 1;
    self.attr("delivered_total") = self.attr("delivered_total").cast<int>() + 1;
    set(self, "delivery_target", none()); set(self, "delivery_category", none());
    O next_target = self.attr("_current_target")();
    if (!next_target.is_none()) {
      set(self, "task", task_type("ReturnToPickupTask")(self, next_target));
      self.attr("log")(str("返回下一顺序箱 #" + std::to_string(next_target.attr("index").cast<int>()) + " 观察位"), "decision");
      return py::bool_(true);
    }
  } else if (py::isinstance(task, task_type("ReturnToPickupTask"))) {
    if (!equals(state, "done") || !borrow(task.attr("target")).is(self.attr("_current_target")()) || !truth(task.attr("_ready")())) {
      self.attr("_block_sequence")("返回取货目标或定位上下文变化"); return py::bool_(false);
    }
    O target = task.attr("target");
    set(self, "task", task_type("PickTask")(self, target.attr("index"), py::arg("observation_staged")=true));
    self.attr("log")(str("返回完成 · 原流程校准顺序箱 #" + std::to_string(target.attr("index").cast<int>())), "decision");
    return py::bool_(true);
  } else if (py::isinstance(task, task_type("PickTask"))) {
    O target = self.attr("_current_target")();
    if (target.is_none() || target.attr("side").cast<int>() != config("MISSION_ARM_SIDE").cast<int>()) {
      self.attr("_block_sequence")("取箱结束但当前顺序箱未由右臂持有"); return py::bool_(false);
    }
  }
  set(self, "task", none());
  return py::bool_(true);
}

O step(O self, O pose, O robot, O dt) {
  set(self, "pose", py::module_::import("numpy").attr("asarray")(pose, py::arg("dtype") = py::module_::import("numpy").attr("float64")).attr("copy")());
  set(self, "m_robot", robot);
  if (!truth(self.attr("started")) || truth(self.attr("finished"))) return zeros3();
  self.attr("mission_time") = self.attr("mission_time").cast<double>() + dt.cast<double>();
  if (self.attr("mission_time").cast<double>() >= config("MISSION_SECONDS").cast<double>()) {
    set(self, "finished", py::bool_(true)); self.attr("log")("180 s 比赛时间到", "end"); return zeros3();
  }
  if (!self.attr("blocked_reason").is_none()) return zeros3();
  O carried = self.attr("cargo").attr("carried");
  const int side = config("MISSION_ARM_SIDE").cast<int>();
  if (py::len(carried) > config("CARRY_LIMIT").cast<int>()) { self.attr("_block_sequence")("载荷不符合仅右臂单箱策略"); return zeros3(); }
  for (O box : objects(carried)) if (box.attr("side").cast<int>() != side) { self.attr("_block_sequence")("载荷不符合仅右臂单箱策略"); return zeros3(); }
  O task = self.attr("task");
  if (!task.is_none() && equals(task.attr("t").attr("state"), "failed")) { self.attr("_finish_task")(); return zeros3(); }
  if (py::len(carried)) {
    O target = self.attr("_current_target")();
    if (target.is_none() || item(carried, 0).attr("index").cast<int>() != target.attr("index").cast<int>()) {
      self.attr("_block_sequence")("所持箱不是当前顺序箱，拒绝越序操作"); return zeros3();
    }
  }
  if (py::len(carried) && !py::isinstance(task, task_type("PickTask")) && !py::isinstance(task, task_type("DeliverTask"))) {
    set(self, "task", none()); task = none();
  }
  if (py::len(carried) && self.attr("category")(item(carried, 0)).is_none()) {
    self.attr("_decide")(dt); set(self, "_status_text", self.attr("reason")); return zeros3();
  }

  const double x = item(pose, 0).cast<double>(), y = item(pose, 1).cast<double>();
  if (!truth(self.attr("bar_latch")) && 11.5 < x && x < 11.75 && .5 < std::abs(y) && std::abs(y) < 1.35) {
    O base_pose = robot.attr("pose")();
    if (item(item(base_pose, 0), 2).cast<double>() > .55) {
      set(self, "bar_crossed", py::bool_(true));
      set(self, "bar_latch", py::bool_(true));
      self.attr("log")("首次跨越挡车杆 +100", "score");
    }
  }

  task = self.attr("task");
  if (task.is_none() || truth(task.attr("done"))) {
    if (!task.is_none() && !truth(self.attr("_finish_task")())) return zeros3();
    if (!self.attr("task").is_none()) return zeros3();
    O action = self.attr("_decide")(dt);
    set(self, "_status_text", self.attr("reason"));
    const std::string selected = string_value(action);
    if (selected == "deliver") {
      O held = item(self.attr("cargo").attr("carried"), 0), target = self.attr("_current_target")();
      if (target.is_none() || held.attr("index").cast<int>() != target.attr("index").cast<int>()) {
        self.attr("_block_sequence")("所持箱不是当前顺序箱，拒绝越序投放"); return zeros3();
      }
      O category_value = self.attr("category")(held);
      set(self, "delivery_target", held.attr("index")); set(self, "delivery_category", category_value);
      O next = task_type("DeliverTask")(self, category_value); next.attr("t").attr("target") = held.attr("index"); set(self, "task", next);
      self.attr("log")(str("决策 → 立即投放 #" + std::to_string(held.attr("index").cast<int>()) + " " + string_value(item(config("CATEGORY_ZH"), category_value))), "decision");
    } else if (selected == "pick_new") {
      O target = self.attr("_current_target")(); set(self, "task", task_type("PickTask")(self, target.attr("index")));
      self.attr("log")(str("决策 → 右臂取顺序箱 #" + std::to_string(target.attr("index").cast<int>())), "decision");
    } else if (selected == "observe") {
      O target = self.attr("_current_target")(); O attempts = self.attr("search_attempts").attr("get")(target.attr("index"), 0);
      if (attempts.cast<int>() >= 2) { self.attr("_block_sequence")(str("箱 #" + std::to_string(target.attr("index").cast<int>()) + " 视觉搜索次数已耗尽")); return zeros3(); }
      put(self.attr("search_attempts"), target.attr("index"), py::int_(attempts.cast<int>() + 1));
      set(self, "task", task_type("ObserveTask")(self, target)); self.attr("log")(str("只观察顺序箱 #" + std::to_string(target.attr("index").cast<int>())), "decision");
    } else if (selected == "return" || selected == "done") {
      set(self, "task", task_type("ReturnTask")(self)); self.attr("log")("决策 → 返回启动区", "decision");
    } else return zeros3();
  }

  task = self.attr("task");
  if (equals(task.attr("t").attr("state"), "failed")) { self.attr("_finish_task")(); return zeros3(); }
  O command = task.attr("tick")(dt);
  if (equals(task.attr("t").attr("state"), "failed")) { self.attr("_finish_task")(); return zeros3(); }
  command = self.attr("_stuck_guard")(command, dt);
  if (equals(task.attr("t").attr("state"), "failed")) { self.attr("_finish_task")(); return zeros3(); }
  const int carried_count = self.attr("cargo").attr("carried_count").cast<int>();
  const int previous = self.attr("carried_prev").cast<int>();
  if (carried_count != previous) {
    if (carried_count > previous) self.attr("log")(str("右臂单箱载运 (" + std::to_string(carried_count) + "/" + std::to_string(config("CARRY_LIMIT").cast<int>()) + ")"), "pickup");
    set(self, "carried_prev", py::int_(carried_count));
  }
  return command;
}

O stuck_guard(O self, O command, O dt) {
  O cmd = py::module_::import("numpy").attr("asarray")(command, py::arg("dtype") = py::module_::import("numpy").attr("float32"));
  if (self.attr("_backoff_remaining").cast<double>() > 0.) {
    self.attr("_backoff_remaining") = std::max(0., self.attr("_backoff_remaining").cast<double>() - dt.cast<double>());
    return f32_array({-.3f, 0.f, 0.f});
  }
  O task = self.attr("task");
  if (task.is_none() || truth(task.attr("done"))) { set(self, "_stuck_pose", none()); set(self, "_stuck_elapsed", py::float_(0.)); return cmd; }
  const double effort = std::abs(item(cmd, 0).cast<double>()) + std::abs(item(cmd, 1).cast<double>()) + .25 * std::abs(item(cmd, 2).cast<double>());
  if (effort < .06) { set(self, "_stuck_pose", none()); set(self, "_stuck_elapsed", py::float_(0.)); return cmd; }
  if (self.attr("_stuck_pose").is_none()) { set(self, "_stuck_pose", self.attr("pose").attr("copy")()); set(self, "_stuck_elapsed", py::float_(0.)); return cmd; }
  self.attr("_stuck_elapsed") = self.attr("_stuck_elapsed").cast<double>() + dt.cast<double>();
  if (self.attr("_stuck_elapsed").cast<double>() < 1.4) return cmd;
  O current = self.attr("pose"), previous = self.attr("_stuck_pose");
  const double moved = std::hypot(item(current, 0).cast<double>() - item(previous, 0).cast<double>(), item(current, 1).cast<double>() - item(previous, 1).cast<double>());
  const double turned = std::abs(std::remainder(item(current, 2).cast<double>() - item(previous, 2).cast<double>(), 2. * M_PI));
  set(self, "_stuck_pose", current.attr("copy")()); set(self, "_stuck_elapsed", py::float_(0.));
  if (moved > .025 || turned > .06) return cmd;
  self.attr("stuck_events") = self.attr("stuck_events").cast<int>() + 1;
  self.attr("_backoff_remaining") = .7;
  set(self, "_stuck_pose", none());
  self.attr("log")(str("底盘卡死检测 · 后退重试 (" + std::to_string(self.attr("stuck_events").cast<int>()) + ")"), "warn");
  if (py::hasattr(task, "on_stuck")) task.attr("on_stuck")(self);
  else { task.attr("t").attr("state") = "failed"; task.attr("t").attr("note") = "底盘卡死"; }
  return f32_array({-.3f, 0.f, 0.f});
}

O telemetry(O self) {
  O task_info = none();
  O task = self.attr("task");
  if (!task.is_none()) {
    O state = task.attr("t");
    task_info = py::dict("kind"_a=state.attr("name"), "state"_a=state.attr("state"),
      "note"_a=state.attr("note"), "target"_a=state.attr("target"),
      "elapsed"_a=std::round(state.attr("elapsed").cast<double>() * 10.) / 10.,
      "timeout"_a=state.attr("timeout"));
  }
  O sequence = py::list(self.attr("sequence"));
  O target = self.attr("_current_target")();
  O logs = self.attr("logs");
  O status = self.attr("_status_text");
  return py::dict("started"_a=self.attr("started"), "finished"_a=self.attr("finished"),
    "time"_a=std::round(self.attr("mission_time").cast<double>() * 100.) / 100.,
    "time_left"_a=std::round(std::max(0., config("MISSION_SECONDS").cast<double>() - self.attr("mission_time").cast<double>()) * 10.) / 10.,
    "decision_path"_a=self.attr("decision_path"), "node_states"_a=self.attr("node_states"),
    "reason"_a=self.attr("reason"), "action"_a=self.attr("action"), "status"_a=status,
    "task"_a=task_info, "logs"_a=item(logs, mission_native::slice(py::int_(-14), py::none(), py::none())),
    "bar_crossed"_a=self.attr("bar_crossed"), "carried"_a=self.attr("cargo").attr("carried_count"),
    "carry_limit"_a=config("CARRY_LIMIT"), "arm_side"_a=config("MISSION_ARM_SIDE"),
    "sequence"_a=sequence, "sequence_cursor"_a=self.attr("sequence_cursor"),
    "current_target"_a=target.is_none() ? none() : target.attr("index"),
    "sequence_blocked"_a=self.attr("blocked_reason"), "delivered_total"_a=self.attr("delivered_total"),
    "unreachable"_a=py::module_::import("builtins").attr("sorted")(self.attr("unreachable")),
    "stuck_events"_a=self.attr("stuck_events"));
}

void bind_mission_controller(py::module_& module) {
  module.attr("MISSION_CONTROLLER_BACKEND") = "native-cpp";
  auto cls = py::class_<MissionController>(module, "MissionController", py::dynamic_attr());
  cls.def(py::init<>());
  cls.def("_initialize", [](O self, py::args args, py::kwargs kwargs) {
    auto a = mission_native::arguments(args, kwargs, {"cargo", "planner", "scoring", "start"},
      {O(), O(), O(), py::make_tuple(7.6, 0.)}, 4);
    return initialize(self, a[0], a[1], a[2], a[3]);
  });
  cls.def("log", [](O s, py::args a, py::kwargs k) { auto v=mission_native::arguments(a,k,{"text","kind"},{O(),str("info")},2); return log(s,v[0],v[1]); });
  cls.def("reset", [](O s, py::args a, py::kwargs k) { auto v=mission_native::arguments(a,k,{"start"},{py::make_tuple(7.6,0.)},1); return reset(s,v[0]); });
  cls.def("_reset_sequence", [](O s) { return reset_sequence(s); });
  cls.def("_current_target", [](O s) { return current_target(s); });
  cls.def("_block_sequence", [](O s, O note) { return block_sequence(s,note); });
  cls.def("start", [](O s) { return start(s); });
  cls.def("_pos", [](O s,O cargo) { return position(s,cargo); });
  cls.def("category", [](O s,O cargo) { return category(s,cargo); });
  cls.def("observation", [](O s,O cargo) { return observation(s,cargo); });
  cls.def("refresh_perception", [](O s) { return refresh_perception(s); });
  cls.def("zone_observation", [](O s,O c) { return zone_observation(s,c); });
  cls.def("_zone_capacity", [](O s,O c) { return zone_capacity(s,c); });
  cls.def("_choose_category", [](O s) { return choose_category(s); });
  cls.def("_dist_to", [](O s,O c) { return distance_to(s,c); });
  cls.def("_pair_candidates", [](O s,O c) { return pair_candidates(s,c); });
  cls.def("_decide", [](O s,O dt) { return decide(s,dt); });
  cls.def("_finish_task", [](O s) { return finish_task(s); });
  cls.def("step", [](O s,O pose,O robot,O dt) { return step(s,pose,robot,dt); });
  cls.def("_stuck_guard", [](O s,O command,O dt) { return stuck_guard(s,command,dt); });
  cls.def("telemetry", [](O s) { return telemetry(s); });
}
}  // namespace mission_controller_native
void bind_mission_controller(pybind11::module_& module) {
  mission_controller_native::bind_mission_controller(module);
}


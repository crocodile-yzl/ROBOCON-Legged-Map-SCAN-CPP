// Hand-written obstacle-course state machine.
#include "mission_runtime.hpp"

#include <algorithm>
#include <cmath>
#include <string>

namespace mission_obstacle_tour_native {
namespace py = pybind11;
using O = py::object;

struct ObstacleTour {};

O attr(const O& value, const char* name) { return mission_native::attr(value, name); }
void set(const O& value, const char* name, const O& replacement) {
  mission_native::setattr(value, name, replacement);
}
O item(const O& value, py::ssize_t index) { return mission_native::item(value, py::int_(index)); }
O numpy() { return py::module_::import("numpy"); }
O zeros() { return numpy().attr("zeros")(3, py::arg("dtype") = numpy().attr("float32")); }
O config(const char* name) { return py::module_::import("sim.config").attr(name); }

void log(O self, const std::string& message, const std::string& kind) {
  O logs = attr(self, "logs");
  py::dict entry;
  entry["t"] = std::round(attr(self, "elapsed").cast<double>() * 10.) / 10.;
  entry["kind"] = kind;
  entry["text"] = message;
  logs.attr("append")(entry);
  if (py::len(logs) > 30)
    set(self, "logs", logs.attr("__getitem__")(
        py::slice(py::int_(-30), py::none(), py::none())));
}

void plan_next(O self, O pose, O extra_clearance) {
  const size_t index = attr(self, "index").cast<size_t>();
  O points = attr(self, "points");
  if (index >= static_cast<size_t>(py::len(points))) {
    set(self, "finished", py::bool_(true));
    mission_native::call(attr(attr(self, "follower"), "clear"), {});
    return;
  }
  O goal = item(points, static_cast<py::ssize_t>(index));
  O plan = mission_native::call(attr(attr(self, "planner"), "plan"), {pose, goal},
      {{"extra_clearance", extra_clearance}});
  set(self, "plan_failed", py::bool_(!mission_native::truth(attr(plan, "ok"))));
  mission_native::call(attr(attr(self, "follower"), "set"), {plan});
}

O initialize(O self, O planner, O start) {
  set(self, "planner", planner);
  set(self, "index", py::int_(1));

  O route = config("OBSTACLE_ROUTE");
  py::list points, labels, scores;
  for (py::handle raw : route) {
    O checkpoint = py::reinterpret_borrow<O>(raw);
    points.append(py::make_tuple(item(checkpoint, 0), item(checkpoint, 1)));
    labels.append(item(checkpoint, 2));
    scores.append(item(checkpoint, 3));
  }
  set(self, "points", points);
  set(self, "labels", labels);
  set(self, "scores", scores);
  py::list reached;
  for (py::ssize_t i = 0; i < py::len(points); ++i) reached.append(py::bool_(i == 0));
  set(self, "reached", reached);
  O follower = mission_native::call(py::module_::import("sim.scan_planner").attr("ScanPathFollower"), {planner});
  set(self, "follower", follower);
  set(self, "score", py::int_(0));
  set(self, "logs", py::list());
  set(self, "replans", py::int_(0));
  set(self, "plan_failed", py::bool_(false));
  set(self, "started", py::bool_(false));
  set(self, "finished", py::bool_(false));
  set(self, "elapsed", py::float_(0.));
  set(self, "start", py::tuple(start));
  O start_xy = py::make_tuple(item(start, 0), item(start, 1));
  plan_next(self, start_xy, py::int_(0));
  return py::none();
}

O start_tour(O self) {
  set(self, "started", py::bool_(true));
  set(self, "elapsed", py::float_(0.));
  log(self, "越障航线启动", "start");
  return py::none();
}

O step(O self, O pose, O dt) {
  if (!mission_native::truth(attr(self, "started")) || mission_native::truth(attr(self, "finished")))
    return zeros();

  set(self, "elapsed", mission_native::add(attr(self, "elapsed"), dt));
  if (attr(self, "elapsed").cast<double>() >= config("MISSION_SECONDS").cast<double>()) {
    set(self, "finished", py::bool_(true));
    mission_native::call(attr(attr(self, "follower"), "clear"), {});
    log(self, "越障航线结束 · 180 s", "end");
    return zeros();
  }
  if (mission_native::truth(attr(self, "plan_failed"))) {
    set(self, "finished", py::bool_(true));
    const size_t index = attr(self, "index").cast<size_t>();
    log(self, "無可行路徑 · " + py::str(item(attr(self, "labels"), index)).cast<std::string>() + "，停止航線", "warn");
    return zeros();
  }

  auto result = mission_native::unpack(mission_native::call(
      attr(attr(self, "follower"), "command"), {pose},
      {{"lookahead", py::float_(.58)}, {"speed", py::float_(.43)},
       {"fine_distance", py::float_(.4)}, {"dt", dt}}), 3);
  O command = result[0], remain = result[2];
  if (mission_native::truth(attr(attr(self, "follower"), "stuck"))) {
    const int replans = attr(self, "replans").cast<int>();
    if (replans >= 2) {
      set(self, "finished", py::bool_(true));
      const size_t index = attr(self, "index").cast<size_t>();
      log(self, "路徑停滯且重規劃失敗 · " + py::str(item(attr(self, "labels"), index)).cast<std::string>(), "warn");
      return zeros();
    }
    set(self, "replans", py::int_(replans + 1));
    plan_next(self, numpy().attr("asarray")(pose).attr("__getitem__")(
                  py::slice(py::int_(0), py::int_(2), py::none())),
              py::int_(replans + 1));
    log(self, "路徑停滯 · 擴大障礙間距並重規劃 " + std::to_string(replans + 1) + "/2", "warn");
    return zeros();
  }

  const size_t index = attr(self, "index").cast<size_t>();
  if (remain.cast<double>() < config("OBSTACLE_CHECKPOINT_RADIUS").cast<double>()) {
    mission_native::setitem(attr(self, "reached"), py::int_(index), py::bool_(true));
    O points = attr(self, "scores");
    O score = item(points, static_cast<py::ssize_t>(index));
    if (score.cast<double>() != 0.)
      set(self, "score", mission_native::add(attr(self, "score"), score));
    O label = py::str(item(attr(self, "labels"), static_cast<py::ssize_t>(index)));
    log(self, "通过检查点 · " + label.cast<std::string>() + " +" + py::str(score).cast<std::string>(), "score");
    set(self, "index", py::int_(index + 1));
    set(self, "replans", py::int_(0));
    if (index + 1 >= static_cast<size_t>(py::len(attr(self, "points")))) {
      set(self, "finished", py::bool_(true));
      mission_native::call(attr(attr(self, "follower"), "clear"), {});
      return zeros();
    }
    O xy = py::make_tuple(item(pose, 0), item(pose, 1));
    plan_next(self, xy, py::int_(0));
  }
  return command;
}

O telemetry(O self) {
  const size_t index = attr(self, "index").cast<size_t>();
  O labels = attr(self, "labels"), points = attr(self, "points");
  const bool has_target = index < static_cast<size_t>(py::len(labels));
  O note = has_target ? item(labels, static_cast<py::ssize_t>(index)) : py::str("完成");
  py::dict task;
  task["kind"] = "tour";
  task["state"] = mission_native::truth(attr(self, "finished")) ? "done" : "run";
  task["note"] = note;
  task["target"] = index;
  task["elapsed"] = 0.;
  task["timeout"] = 0.;
  py::dict result;
  const double elapsed = attr(self, "elapsed").cast<double>();
  const double duration = config("MISSION_SECONDS").cast<double>();
  result["started"] = attr(self, "started");
  result["finished"] = attr(self, "finished");
  result["time"] = std::round(elapsed * 100.) / 100.;
  result["time_left"] = std::round(std::max(0., duration - elapsed) * 10.) / 10.;
  result["decision_path"] = py::make_tuple("root", "empty", "pick_new");
  result["decision_path"] = py::list(result["decision_path"]);
  result["node_states"] = py::dict();
  result["reason"] = "航线检查点 " + std::to_string(index) + "/" + std::to_string(py::len(points));
  result["action"] = "tour";
  result["status"] = note;
  result["task"] = task;
  result["logs"] = attr(self, "logs");
  result["bar_crossed"] = false;
  result["carried"] = 0;
  result["carry_limit"] = config("CARRY_LIMIT");
  result["score"] = attr(self, "score");
  return result;
}

void bind(py::module_& module) {
  module.attr("OBSTACLE_TOUR_BACKEND") = "native-cpp";
  auto cls = py::class_<ObstacleTour>(module, "ObstacleTour", py::dynamic_attr());
  cls.def(py::init<>());
  cls.def("_initialize", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"planner", "start"}, {O(), O()}, 2);
    return initialize(self, values[0], values[1]);
  });
  cls.def("_plan_next", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"pose", "extra_clearance"}, {O(), py::int_(0)}, 2);
    plan_next(self, values[0], values[1]); return py::none();
  });
  cls.def("start_tour", [](O self) { return start_tour(self); });
  cls.def("log", [](O self, const std::string& message, const std::string& kind) {
    log(self, message, kind); return py::none();
  }, py::arg("text"), py::arg("kind") = "info");
  cls.def("step", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"pose", "dt"}, {O(), O()}, 2);
    return step(self, values[0], values[1]);
  });
  cls.def("telemetry", [](O self) { return telemetry(self); });
}

}  // namespace mission_obstacle_tour_native

void bind_mission_obstacle_tour(pybind11::module_& module) {
  mission_obstacle_tour_native::bind(module);
}

// Hand-written observation task state machine.
// It preserves the Python task contract while keeping the bounded visual-search
// transition readable and independent from the generated mission tasks.
#include "mission_runtime.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace mission_observe_native {
namespace py = pybind11;
using O = py::object;
using namespace pybind11::literals;

struct ObserveTask {};

O text(const char* value) { return py::str(value); }
O none() { return py::none(); }
O attr(const O& value, const char* name) { return mission_native::attr(value, name); }
O item(const O& value, py::ssize_t index) { return mission_native::item(value, py::int_(index)); }
O zero_command() {
  O numpy = py::module_::import("numpy");
  return numpy.attr("zeros")(3, py::arg("dtype") = numpy.attr("float32"));
}
O command_array(float yaw_rate) {
  O numpy = py::module_::import("numpy");
  return numpy.attr("array")(py::make_tuple(0.f, 0.f, yaw_rate), py::arg("dtype") = numpy.attr("float32"));
}
O make_tuple(O first, O second) { return py::make_tuple(std::move(first), std::move(second)); }

void set_attr(const O& object, const char* name, const O& value) {
  mission_native::setattr(object, name, value);
}

O initialize(O self, O mission, O target) {
  set_attr(self, "m", mission);
  set_attr(self, "target", target);

  O task_state_type = py::module_::import("sim.mission").attr("TaskState");
  O task_state = mission_native::call(
      task_state_type,
      {text("observe")},
      {{"target", attr(target, "index")},
       {"timeout", py::float_(14.)},
       {"state", text("approach")},
       {"note", text("前往先验附近观察标签")} });
  set_attr(self, "t", task_state);

  O follower_type = py::module_::import("sim.scan_planner").attr("ScanPathFollower");
  O follower = mission_native::call(follower_type, {attr(mission, "planner")});
  set_attr(self, "follower", follower);

  O position = mission_native::call(attr(mission, "_pos"), {target});
  O config = py::module_::import("sim.config");
  O offset = config.attr("BOX_OBSERVE_STAND_OFFSET");
  O goal = make_tuple(
      py::float_(item(position, 0).cast<double>() - offset.cast<double>()),
      py::float_(item(position, 1).cast<double>()));
  O plan = mission_native::call(
      attr(attr(mission, "planner"), "plan"),
      {attr(mission, "pose"), goal},
      {{"clear_start", py::bool_(true)}, {"clear_goal", py::bool_(true)}});
  mission_native::call(attr(follower, "set"), {plan});
  set_attr(attr(self, "t"), "points", attr(plan, "points"));
  set_attr(attr(self, "t"), "approach", goal);
  if (!mission_native::truth(attr(plan, "ok"))) {
    set_attr(attr(self, "t"), "state", text("failed"));
    set_attr(attr(self, "t"), "note", text("观察点无路径"));
  }
  set_attr(self, "scan_time", py::float_(0.));
  return none();
}

O tick(O self, O dt) {
  O state = attr(self, "t");
  set_attr(state, "elapsed", mission_native::add(attr(state, "elapsed"), dt));

  O observation = mission_native::call(
      attr(attr(self, "m"), "observation"), {attr(self, "target")});
  if (!observation.is_none()) {
    set_attr(state, "state", text("done"));
    return zero_command();
  }

  if (attr(state, "elapsed").cast<double>() > attr(state, "timeout").cast<double>()) {
    set_attr(state, "state", text("failed"));
    set_attr(state, "note", text("未获得新鲜视觉类别/深度/定位，观察失败"));
    return zero_command();
  }

  if (attr(state, "state").equal(text("approach"))) {
    O result = mission_native::call(
        attr(attr(self, "follower"), "command"),
        {attr(attr(self, "m"), "pose")},
        {{"lookahead", py::float_(.5)}, {"speed", py::float_(.35)}, {"dt", dt}});
    auto values = mission_native::unpack(result, 3);
    O command = values[0];
    O remain = values[2];
    if (remain.cast<double>() < .18) set_attr(state, "state", text("observe"));
    return command;
  }

  if (attr(state, "state").equal(text("observe"))) {
    set_attr(self, "scan_time", mission_native::add(attr(self, "scan_time"), dt));
    mission_native::call(attr(attr(self, "m"), "refresh_perception"), {});
    if (attr(self, "scan_time").cast<double>() > 5.) {
      set_attr(state, "state", text("failed"));
      set_attr(state, "note", text("视觉观察不足，未确认目标"));
      return zero_command();
    }
    return command_array(static_cast<float>(.18 * std::sin(attr(self, "scan_time").cast<double>() * 2.)));
  }
  return zero_command();
}

O done(O self) {
  O states = py::make_tuple(text("done"), text("failed"));
  return py::bool_(mission_native::contains(states, attr(attr(self, "t"), "state")));
}

void bind_mission_observe(py::module_& module) {
  module.attr("OBSERVE_TASK_BACKEND") = "native-cpp";
  auto cls = py::class_<ObserveTask>(module, "ObserveTask", py::dynamic_attr());
  cls.def(py::init<>());
  cls.def("_initialize", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"mission", "target"}, {O(), O()}, 2);
    return initialize(self, values[0], values[1]);
  });
  cls.def("tick", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"dt"}, {O()}, 1);
    return tick(self, values[0]);
  });
  cls.def_property_readonly("done", [](O self) { return done(self); });
}

}  // namespace mission_observe_native

void bind_mission_observe(pybind11::module_& module) {
  mission_observe_native::bind_mission_observe(module);
}

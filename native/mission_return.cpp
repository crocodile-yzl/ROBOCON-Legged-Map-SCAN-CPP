// Hand-written return-to-start task state machine.
#include "mission_runtime.hpp"

namespace mission_return_native {
namespace py = pybind11;
using O = py::object;

struct ReturnTask {};

O text(const char* value) { return py::str(value); }
O none() { return py::none(); }
O attr(const O& value, const char* name) { return mission_native::attr(value, name); }
void set_attr(const O& object, const char* name, const O& value) {
  mission_native::setattr(object, name, value);
}
O zero_command() {
  O numpy = py::module_::import("numpy");
  return numpy.attr("zeros")(3, py::arg("dtype") = numpy.attr("float32"));
}

O initialize(O self, O mission) {
  set_attr(self, "m", mission);
  O task_state_type = py::module_::import("sim.mission").attr("TaskState");
  O state = mission_native::call(task_state_type, {text("return")}, {{"timeout", py::float_(25.)}});
  set_attr(self, "t", state);
  O follower_type = py::module_::import("sim.scan_planner").attr("ScanPathFollower");
  set_attr(self, "follower", mission_native::call(follower_type, {attr(mission, "planner")}));
  set_attr(self, "stuck_recoveries", py::int_(0));
  O plan = mission_native::call(
      attr(attr(mission, "planner"), "plan"),
      {attr(mission, "pose"), attr(mission, "start_xy")},
      {{"clear_start", py::bool_(true)}});
  mission_native::call(attr(attr(self, "follower"), "set"), {plan});
  set_attr(state, "state", text("approach"));
  set_attr(state, "note", text("返回启动区"));
  return none();
}

O tick(O self, O dt) {
  O state = attr(self, "t");
  set_attr(state, "elapsed", mission_native::add(attr(state, "elapsed"), dt));
  O result = mission_native::call(
      attr(attr(self, "follower"), "command"),
      {attr(attr(self, "m"), "pose")},
      {{"lookahead", py::float_(.65)}, {"speed", py::float_(.55)}, {"fine_distance", py::float_(.35)}});
  auto values = mission_native::unpack(result, 3);
  O remain = values[2];
  if (remain.cast<double>() < .25 || attr(state, "elapsed").cast<double>() > attr(state, "timeout").cast<double>()) {
    set_attr(state, "state", text("done"));
    set_attr(attr(self, "m"), "finished", py::bool_(true));
    return zero_command();
  }
  return values[0];
}

O on_stuck(O self, O mission) {
  set_attr(self, "stuck_recoveries", mission_native::add(attr(self, "stuck_recoveries"), py::int_(1)));
  if (attr(self, "stuck_recoveries").cast<int>() < 2) {
    O plan = mission_native::call(
        attr(attr(mission, "planner"), "plan"),
        {attr(mission, "pose"), attr(mission, "start_xy")},
        {{"clear_start", py::bool_(true)}});
    if (mission_native::truth(attr(plan, "ok"))) {
      mission_native::call(attr(attr(self, "follower"), "set"), {plan});
      set_attr(attr(self, "t"), "state", text("approach"));
      return none();
    }
  }
  set_attr(attr(self, "t"), "state", text("done"));
  set_attr(mission, "finished", py::bool_(true));
  return none();
}

O done(O self) { return py::bool_(attr(attr(self, "t"), "state").equal(text("done"))); }

void bind_mission_return(py::module_& module) {
  module.attr("RETURN_TASK_BACKEND") = "native-cpp";
  auto cls = py::class_<ReturnTask>(module, "ReturnTask", py::dynamic_attr());
  cls.def(py::init<>());
  cls.def("_initialize", [](O self, py::args args, py::kwargs kwargs) {
    auto values = mission_native::arguments(args, kwargs, {"mission"}, {O()}, 1);
    return initialize(self, values[0]);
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

}  // namespace mission_return_native

void bind_mission_return(pybind11::module_& module) {
  mission_return_native::bind_mission_return(module);
}

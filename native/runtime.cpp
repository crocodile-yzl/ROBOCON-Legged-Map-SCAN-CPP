#include "common.hpp"

namespace {
bool active_state(const std::string& state, std::initializer_list<const char*> states) {
    for (const auto* candidate : states) {
        if (state == candidate) return true;
    }
    return false;
}

py::object control_step(py::object simulator, bool navigation_valid,
                        py::object navigation_pose, double dt) {
    auto mission_api = py::module_::import("sim.mission");
    auto np = py::module_::import("numpy");
    auto config = py::module_::import("sim.config");
    py::object mission = simulator.attr("mission");
    py::object robot = simulator.attr("robot");
    py::object task = mission.attr("task");
    const auto mode = py::cast<std::string>(simulator.attr("mode"));
    const bool started = py::cast<bool>(simulator.attr("started"));
    std::string state;
    if (!task.is_none()) state = py::cast<std::string>(task.attr("t").attr("state"));
    auto zero = [&]() { return np.attr("zeros")(3, py::arg("dtype") = np.attr("float32")); };

    py::object command;
    if (mode == "manual") {
        command = simulator.attr("_manual_command")();
    } else if (mode == "logistics" && started &&
               py::cast<bool>(mission.attr("debug_arm_truth")) &&
               py::isinstance(task, mission_api.attr("PickTask")) &&
               py::cast<bool>(py::getattr(task, "truth_grasp_started", py::bool_(false))) &&
               active_state(state, {"reach", "lift"})) {
        // A parked truth-arm action retains the last estimated navigation pose.
        command = mission.attr("step")(mission.attr("pose"), robot, dt);
    } else if (!navigation_valid) {
        command = zero();
        if (mode == "logistics" && started && !task.is_none()) {
            if (py::isinstance(task, mission_api.attr("PickTask")) &&
                active_state(state, {"reach", "lift"})) {
                task.attr("_fail")("导航位姿失效，停止取箱并收回吸盘");
            } else if (py::isinstance(task, mission_api.attr("DeliverTask")) &&
                       active_state(state, {"prepare_place_heading", "observe_zone", "final", "align", "lower"})) {
                task.attr("_abort")("导航位姿失效，停止下放并保持载荷");
            } else if (py::isinstance(task, mission_api.attr("ReturnToPickupTask"))) {
                task.attr("_fail")("导航位姿失效，停止返回下一箱");
            }
        }
    } else if (mode == "obstacle" && !simulator.attr("tour").is_none()) {
        command = started ? simulator.attr("tour").attr("step")(navigation_pose, dt) : zero();
    } else {
        command = started ? mission.attr("step")(navigation_pose, robot, dt) : zero();
    }

    command = np.attr("asarray")(command, py::arg("dtype") = np.attr("float32"));
    simulator.attr("_last_command") = command.attr("copy")();
    py::array_t<float> values(command);
    if (values.ndim() != 1 || values.shape(0) != 3) {
        throw py::value_error("controller command must be a 3-vector");
    }
    auto view = values.mutable_unchecked<1>();
    auto limits = py::cast<std::array<double, 3>>(config.attr("CMD_LIMITS"));
    for (py::ssize_t i = 0; i < 3; ++i) {
        view(i) = std::clamp(view(i), static_cast<float>(-limits[i]), static_cast<float>(limits[i]));
    }
    py::tuple pose = robot.attr("pose")();
    simulator.attr("arms").attr("step")(dt, pose[0], pose[1]);
    robot.attr("infer_step")(command, py::arg("post_step") = simulator.attr("_capture_slam_sensors"));
    return command;
}
}

void bind_runtime(py::module_& module) {
    module.def("control_step", &control_step, py::arg("simulator"),
               py::arg("navigation_valid"), py::arg("navigation_pose"), py::arg("dt"));
}

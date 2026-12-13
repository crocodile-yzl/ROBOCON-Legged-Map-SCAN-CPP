#include "common.hpp"
void bind_robot(py::module_&);
#ifdef CONTROL_ARMS
void bind_arms(py::module_&);
#endif
#ifdef CONTROL_PLANNING
void bind_planning(py::module_&);
#endif
#ifdef CONTROL_MISSION
void bind_mission(py::module_&);
void bind_mission_controller(py::module_&);
void bind_mission_observe(py::module_&);
void bind_mission_return(py::module_&);
void bind_mission_return_to_pickup(py::module_&);
void bind_mission_obstacle_tour(py::module_&);
#endif
#ifdef CONTROL_RUNTIME
void bind_runtime(py::module_&);
#endif
PYBIND11_MODULE(_control_native,m) {
 m.doc()="Native C++ robot, arm, planning and mission control";
 m.attr("CONTROL_BACKEND")="cpp";
 bind_robot(m);
#ifdef CONTROL_ARMS
 bind_arms(m);
#endif
#ifdef CONTROL_PLANNING
 bind_planning(m);
#endif
#ifdef CONTROL_MISSION
 bind_mission(m);
 bind_mission_controller(m);
 bind_mission_observe(m);
 bind_mission_return(m);
 bind_mission_return_to_pickup(m);
 bind_mission_obstacle_tour(m);
#endif
#ifdef CONTROL_RUNTIME
 bind_runtime(m);
#endif
}

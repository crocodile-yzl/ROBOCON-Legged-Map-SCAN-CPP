// Generated native C++ migration; provenance: native/migration_reference/arms.py
#include "domain_runtime.hpp"
namespace arms_native {
using namespace armnav;
static V global(const std::string&);
inline V import_module(const char*n){if(std::string(n)=="math")return native_math();if(std::string(n)=="heapq")return native_heap();return py::module_::import(n);}
inline void raise_python(V x){PyErr_SetObject(reinterpret_cast<PyObject*>(Py_TYPE(x.p.ptr())),x.p.ptr());throw py::error_already_set();}
static V global(const std::string& n){
  static auto* cache=new std::unordered_map<std::string,V>;auto found=cache->find(n);if(found!=cache->end())return found->second;V v;
  if(n=="math"){v=import_module("math");cache->emplace(n,v);return v;}
  if(n=="dataclass"){v=import_module("dataclasses").attr("dataclass");cache->emplace(n,v);return v;}
  if(n=="field"){v=import_module("dataclasses").attr("field");cache->emplace(n,v);return v;}
  if(n=="np"){v=import_module("numpy");cache->emplace(n,v);return v;}
  if(n=="ARM_CARRY_BOX"){v=import_module("sim.config").attr("ARM_CARRY_BOX");cache->emplace(n,v);return v;}
  if(n=="ARM_CUP_OFFSET"){v=import_module("sim.config").attr("ARM_CUP_OFFSET");cache->emplace(n,v);return v;}
  if(n=="ARM_CUP_RADIUS"){v=import_module("sim.config").attr("ARM_CUP_RADIUS");cache->emplace(n,v);return v;}
  if(n=="ARM_GRASP_MARGIN"){v=import_module("sim.config").attr("ARM_GRASP_MARGIN");cache->emplace(n,v);return v;}
  if(n=="ARM_HOVER_HEIGHT"){v=import_module("sim.config").attr("ARM_HOVER_HEIGHT");cache->emplace(n,v);return v;}
  if(n=="ARM_JOINT_RATE"){v=import_module("sim.config").attr("ARM_JOINT_RATE");cache->emplace(n,v);return v;}
  if(n=="ARM_LINK_FORE"){v=import_module("sim.config").attr("ARM_LINK_FORE");cache->emplace(n,v);return v;}
  if(n=="ARM_LINK_UPPER"){v=import_module("sim.config").attr("ARM_LINK_UPPER");cache->emplace(n,v);return v;}
  if(n=="CARGO_HALF_SIZE"){v=import_module("sim.config").attr("CARGO_HALF_SIZE");cache->emplace(n,v);return v;}
  if(n=="ARM_READY_JOINTS"){v=import_module("sim.config").attr("ARM_READY_JOINTS");cache->emplace(n,v);return v;}
  if(n=="ARM_READY_YAW"){v=import_module("sim.config").attr("ARM_READY_YAW");cache->emplace(n,v);return v;}
  if(n=="ARM_RETRACT_LIFT"){v=import_module("sim.config").attr("ARM_RETRACT_LIFT");cache->emplace(n,v);return v;}
  if(n=="ARM_REACH_TOLERANCE"){v=import_module("sim.config").attr("ARM_REACH_TOLERANCE");cache->emplace(n,v);return v;}
  if(n=="ARM_SHOULDER"){v=import_module("sim.config").attr("ARM_SHOULDER");cache->emplace(n,v);return v;}
  if(n=="WORLD_UP"){v=call(global("np").attr("array"),{lst({V(0.0),V(0.0),V(1.0)})},{});cache->emplace(n,v);return v;}
  if(n=="_EPS"){v=V(1e-09);cache->emplace(n,v);return v;}
  if(n=="ArmState")return import_module("sim.arms").attr("ArmState");
  if(n=="ArmController")return import_module("sim.arms").attr("ArmController");
  if(n=="nearest_angle")return import_module("sim.arms").attr("nearest_angle");
  if(n=="quat_from_yaw")return import_module("sim.arms").attr("quat_from_yaw");
  if(n=="quat_rotate")return import_module("sim.arms").attr("quat_rotate");
  if(n=="quat_rotate_inv")return import_module("sim.arms").attr("quat_rotate_inv");
  if(n=="solve_arm_ik")return import_module("sim.arms").attr("solve_arm_ik");
  if(n=="solve_arm_body_ik")return import_module("sim.arms").attr("solve_arm_body_ik");
  if(n=="arm_body_fk")return import_module("sim.arms").attr("arm_body_fk");
  return builtin(n.c_str());
}
static V nearest_angle(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,2,{"angle","reference"});
  V v_angle,v_reference;
  v_angle=argsvalue(args,kwargs,0,"angle",V(),true);
  v_reference=argsvalue(args,kwargs,1,"reference",V(),true);
  return bin(bin(v_reference,bin(bin(bin(v_angle,v_reference,1),global("math").attr("pi"),0),bin(V(2.0),global("math").attr("pi"),2),4),0),global("math").attr("pi"),1);
  return V();
}

static V quat_from_yaw(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,1,{"yaw"});
  V v_yaw;
  v_yaw=argsvalue(args,kwargs,0,"yaw",V(),true);
  return call(global("np").attr("array"),{lst({call(global("math").attr("cos"),{bin(v_yaw,V(0.5),2)},{}),V(0.0),V(0.0),call(global("math").attr("sin"),{bin(v_yaw,V(0.5),2)},{})})},{{"dtype",global("np").attr("float64")}});
  return V();
}

static V quat_rotate(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,2,{"q","v"});
  V v_q,v_qw,v_qx,v_qy,v_qz,v_v,v_xyz;
  v_q=argsvalue(args,kwargs,0,"q",V(),true);
  v_v=argsvalue(args,kwargs,1,"v",V(),true);
  V _v1=unpack(v_q,4);
  v_qw = _v1.get(V(0));
  v_qx = _v1.get(V(1));
  v_qy = _v1.get(V(2));
  v_qz = _v1.get(V(3));
  v_xyz = call(global("np").attr("array"),{lst({v_qx,v_qy,v_qz})},{});
  return bin(bin(v_v,bin(bin(V(2.0),v_qw,2),call(global("np").attr("cross"),{v_xyz,v_v},{}),2),0),bin(V(2.0),call(global("np").attr("cross"),{v_xyz,call(global("np").attr("cross"),{v_xyz,v_v},{})},{}),2),0);
  return V();
}

static V quat_rotate_inv(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,2,{"q","v"});
  V v_q,v_v;
  v_q=argsvalue(args,kwargs,0,"q",V(),true);
  v_v=argsvalue(args,kwargs,1,"v",V(),true);
  return call(global("quat_rotate"),{call(global("np").attr("array"),{lst({v_q.get(V(0)),neg(v_q.get(V(1))),neg(v_q.get(V(2))),neg(v_q.get(V(3)))})},{}),v_v},{});
  return V();
}

static V solve_arm_ik(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,5,{"base_pos","base_quat","cup_world","side","limits"});
  V v_base_pos,v_base_quat,v_cup_local,v_cup_world,v_limits,v_side;
  v_base_pos=argsvalue(args,kwargs,0,"base_pos",V(),true);
  v_base_quat=argsvalue(args,kwargs,1,"base_quat",V(),true);
  v_cup_world=argsvalue(args,kwargs,2,"cup_world",V(),true);
  v_side=argsvalue(args,kwargs,3,"side",V(),true);
  v_limits=argsvalue(args,kwargs,4,"limits",V(),false);
  v_cup_local = call(global("quat_rotate_inv"),{v_base_quat,bin(call(global("np").attr("asarray"),{v_cup_world},{{"dtype",global("np").attr("float64")}}),v_base_pos,1)},{});
  return call(global("solve_arm_body_ik"),{v_cup_local,v_side,v_limits},{});
  return V();
}

static V solve_arm_body_ik(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,3,{"cup_local","side","limits"});
  V v_cos_elbow,v_cup_local,v_dist,v_dx,v_dy,v_dz,v_joints,v_limits,v_min_reach,v_phi1,v_phi2,v_q1,v_q2,v_q3,v_radial,v_reach,v_shoulder,v_side,v_target_angle,v_theta2,v_wrist,v_yaw;
  v_cup_local=argsvalue(args,kwargs,0,"cup_local",V(),true);
  v_side=argsvalue(args,kwargs,1,"side",V(),true);
  v_limits=argsvalue(args,kwargs,2,"limits",V(),false);
  v_wrist = bin(call(global("np").attr("asarray"),{v_cup_local},{}),call(global("np").attr("array"),{lst({V(0.0),V(0.0),global("ARM_CUP_OFFSET")})},{}),0);
  v_shoulder = call(global("np").attr("array"),{lst({global("ARM_SHOULDER").get(V(0)),bin(v_side,global("ARM_SHOULDER").get(V(1)),2),global("ARM_SHOULDER").get(V(2))})},{});
  V _v2=unpack(bin(v_wrist,v_shoulder,1),3);
  v_dx = _v2.get(V(0));
  v_dy = _v2.get(V(1));
  v_dz = _v2.get(V(2));
  v_yaw = call(global("math").attr("atan2"),{v_dy,v_dx},{});
  v_radial = call(global("math").attr("hypot"),{v_dx,v_dy},{});
  v_target_angle = call(global("math").attr("atan2"),{v_dz,v_radial},{});
  v_reach = bin(bin(global("ARM_LINK_UPPER"),global("ARM_LINK_FORE"),0),V(0.006),1);
  v_min_reach = bin(call(global("abs"),{bin(global("ARM_LINK_UPPER"),global("ARM_LINK_FORE"),1)},{}),V(0.006),0);
  v_dist = call(global("float"),{call(global("np").attr("hypot"),{v_radial,v_dz},{})},{});
  v_dist = call(global("max"),{v_min_reach,call(global("min"),{v_reach,v_dist},{})},{});
  v_cos_elbow = bin(bin(bin(bin(v_dist,v_dist,2),bin(global("ARM_LINK_UPPER"),V(2),5),1),bin(global("ARM_LINK_FORE"),V(2),5),1),bin(bin(V(2.0),global("ARM_LINK_UPPER"),2),global("ARM_LINK_FORE"),2),3);
  v_theta2 = neg(call(global("math").attr("acos"),{call(global("max"),{neg(V(1.0)),call(global("min"),{V(1.0),v_cos_elbow},{})},{})},{}));
  v_phi1 = bin(v_target_angle,call(global("math").attr("atan2"),{bin(global("ARM_LINK_FORE"),call(global("math").attr("sin"),{v_theta2},{}),2),bin(global("ARM_LINK_UPPER"),bin(global("ARM_LINK_FORE"),call(global("math").attr("cos"),{v_theta2},{}),2),0)},{}),1);
  v_phi2 = bin(v_phi1,v_theta2,0);
  v_q1 = neg(v_phi1);
  v_q2 = neg(v_theta2);
  v_q3 = neg(bin(v_q1,v_q2,0));
  v_joints = call(global("np").attr("array"),{lst({v_yaw,v_q1,v_q2,v_q3})},{{"dtype",global("np").attr("float64")}});
  if(cmp(v_limits,V(),7).truth()){
    v_joints = call(global("np").attr("clip"),{v_joints,v_limits.get(tup({slice(V(),V(),V()),V(0)})),v_limits.get(tup({slice(V(),V(),V()),V(1)}))},{});
  }
  return v_joints;
  return V();
}

static V arm_body_fk(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,2,{"joints","side"});
  V v_elbow,v_height,v_joints,v_radial,v_shoulder,v_side,v_total,v_wrist,v_yaw;
  v_joints=argsvalue(args,kwargs,0,"joints",V(),true);
  v_side=argsvalue(args,kwargs,1,"side",V(),true);
  V _v3=unpack(call(global("np").attr("asarray"),{v_joints},{{"dtype",global("np").attr("float64")}}),4);
  v_yaw = _v3.get(V(0));
  v_shoulder = _v3.get(V(1));
  v_elbow = _v3.get(V(2));
  v_wrist = _v3.get(V(3));
  v_total = bin(bin(v_shoulder,v_elbow,0),v_wrist,0);
  v_radial = bin(bin(bin(global("ARM_LINK_UPPER"),call(global("math").attr("cos"),{v_shoulder},{}),2),bin(global("ARM_LINK_FORE"),call(global("math").attr("cos"),{bin(v_shoulder,v_elbow,0)},{}),2),0),bin(global("ARM_CUP_OFFSET"),call(global("math").attr("sin"),{v_total},{}),2),1);
  v_height = bin(bin(bin(neg(global("ARM_LINK_UPPER")),call(global("math").attr("sin"),{v_shoulder},{}),2),bin(global("ARM_LINK_FORE"),call(global("math").attr("sin"),{bin(v_shoulder,v_elbow,0)},{}),2),1),bin(global("ARM_CUP_OFFSET"),call(global("math").attr("cos"),{v_total},{}),2),1);
  return call(global("np").attr("array"),{lst({bin(global("ARM_SHOULDER").get(V(0)),bin(v_radial,call(global("math").attr("cos"),{v_yaw},{}),2),0),bin(bin(v_side,global("ARM_SHOULDER").get(V(1)),2),bin(v_radial,call(global("math").attr("sin"),{v_yaw},{}),2),0),bin(global("ARM_SHOULDER").get(V(2)),v_height,0)})},{});
  return V();
}

struct ArmState {};
static V ArmState___init__(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,16,{"side","tag","joint_ids","qpos_adrs","dof_adrs","actuator_ids","cup_site","limits","mode","target_frame","target_cup","path","path_index","retract_elapsed","cmd_joints","target_joints"});
  V v_actuator_ids,v_cmd_joints,v_cup_site,v_dof_adrs,v_joint_ids,v_limits,v_mode,v_path,v_path_index,v_qpos_adrs,v_retract_elapsed,v_side,v_tag,v_target_cup,v_target_frame,v_target_joints;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_tag=argsvalue(args,kwargs,1,"tag",V(),true);
  v_joint_ids=argsvalue(args,kwargs,2,"joint_ids",V(),true);
  v_qpos_adrs=argsvalue(args,kwargs,3,"qpos_adrs",V(),true);
  v_dof_adrs=argsvalue(args,kwargs,4,"dof_adrs",V(),true);
  v_actuator_ids=argsvalue(args,kwargs,5,"actuator_ids",V(),true);
  v_cup_site=argsvalue(args,kwargs,6,"cup_site",V(),true);
  v_limits=argsvalue(args,kwargs,7,"limits",V(),true);
  v_mode=argsvalue(args,kwargs,8,"mode",V("stow"),false);
  v_target_frame=argsvalue(args,kwargs,9,"target_frame",V("world"),false);
  v_target_cup=argsvalue(args,kwargs,10,"target_cup",V(),false);
  v_path=argsvalue(args,kwargs,11,"path",lst({}),false);
  v_path_index=argsvalue(args,kwargs,12,"path_index",V(0),false);
  v_retract_elapsed=argsvalue(args,kwargs,13,"retract_elapsed",V(0.0),false);
  v_cmd_joints=argsvalue(args,kwargs,14,"cmd_joints",call(global("np").attr("zeros"),{V(4)},{}),false);
  v_target_joints=argsvalue(args,kwargs,15,"target_joints",call(global("np").attr("zeros"),{V(4)},{}),false);
  v_self.attrset("side",v_side);
  v_self.attrset("tag",v_tag);
  v_self.attrset("joint_ids",v_joint_ids);
  v_self.attrset("qpos_adrs",v_qpos_adrs);
  v_self.attrset("dof_adrs",v_dof_adrs);
  v_self.attrset("actuator_ids",v_actuator_ids);
  v_self.attrset("cup_site",v_cup_site);
  v_self.attrset("limits",v_limits);
  v_self.attrset("mode",v_mode);
  v_self.attrset("target_frame",v_target_frame);
  v_self.attrset("target_cup",v_target_cup);
  v_self.attrset("path",v_path);
  v_self.attrset("path_index",v_path_index);
  v_self.attrset("retract_elapsed",v_retract_elapsed);
  v_self.attrset("cmd_joints",v_cmd_joints);
  v_self.attrset("target_joints",v_target_joints);
  return V();
}

struct ArmController {};
static V ArmController___init__(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"model","data"});
  V v_act,v_actuator_ids,v_aid,v_data,v_dof_adrs,v_jid,v_joint_ids,v_limits,v_limits_arr,v_model,v_mujoco,v_name,v_names,v_qpos_adrs,v_ready,v_ready_side,v_side,v_site,v_tag;
  v_model=argsvalue(args,kwargs,0,"model",V(),true);
  v_data=argsvalue(args,kwargs,1,"data",V(),true);
  v_mujoco = import_module("mujoco");
  v_self.attrset("mujoco",v_mujoco);
  v_self.attrset("model",v_model);
  v_self.attrset("data",v_data);
  v_self.attrset("arms",dict({}));
  v_ready = call(global("np").attr("array"),{([&]()->V{py::list _l;for(auto _x:global("ARM_READY_JOINTS").p)_l.append(_x);_l.append(neg(call(global("sum"),{global("ARM_READY_JOINTS")},{})).p);return _l;}())},{{"dtype",global("np").attr("float64")}});
  v_self.attrset("ready_joints",v_ready);
  for(auto _v4:tup({tup({V(1),V("L")}),tup({neg(V(1)),V("R")})}).p){
    V _v5=unpack(V(_v4),2);
    v_side = _v5.get(V(0));
    v_tag = _v5.get(V(1));
    v_names = tup({bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_yaw"),0),bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_shoulder"),0),bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_elbow"),0),bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_wrist_joint"),0)});
    v_joint_ids = lst({});
    v_qpos_adrs = lst({});
    v_dof_adrs = lst({});
    v_limits = lst({});
    for(auto _v6:v_names.p){
      v_name = V(_v6);
      v_jid = call(v_mujoco.attr("mj_name2id"),{v_model,v_mujoco.attr("mjtObj").attr("mjOBJ_JOINT"),v_name},{});
      if(cmp(v_jid,V(0),0).truth()){
        raise_python(call(global("ValueError"),{bin(bin(V(""),V("missing arm joint "),0),call(builtin("str"),{v_name}),0)},{}));
      }
      call(v_joint_ids.attr("append"),{v_jid},{});
      call(v_qpos_adrs.attr("append"),{call(global("int"),{v_model.attr("jnt_qposadr").get(v_jid)},{})},{});
      call(v_dof_adrs.attr("append"),{call(global("int"),{v_model.attr("jnt_dofadr").get(v_jid)},{})},{});
      call(v_limits.attr("append"),{call(v_model.attr("jnt_range").get(v_jid).attr("copy"),{},{})},{});
    }
    v_actuator_ids = lst({});
    for(auto _v7:tup({bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_yaw"),0),bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_shoulder"),0),bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_elbow"),0),bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_wrist"),0)}).p){
      v_act = V(_v7);
      v_aid = call(v_mujoco.attr("mj_name2id"),{v_model,v_mujoco.attr("mjtObj").attr("mjOBJ_ACTUATOR"),v_act},{});
      if(cmp(v_aid,V(0),0).truth()){
        raise_python(call(global("ValueError"),{bin(bin(V(""),V("missing arm actuator "),0),call(builtin("str"),{v_act}),0)},{}));
      }
      call(v_actuator_ids.attr("append"),{v_aid},{});
    }
    v_site = call(v_mujoco.attr("mj_name2id"),{v_model,v_mujoco.attr("mjtObj").attr("mjOBJ_SITE"),bin(bin(bin(V(""),V("arm_"),0),call(builtin("str"),{v_tag}),0),V("_cup_site"),0)},{});
    if(cmp(v_site,V(0),0).truth()){
      raise_python(call(global("ValueError"),{bin(bin(bin(V(""),V("missing cup site arm_"),0),call(builtin("str"),{v_tag}),0),V("_cup_site"),0)},{}));
    }
    v_limits_arr = call(global("np").attr("asarray"),{v_limits},{{"dtype",global("np").attr("float64")}});
    v_ready_side = call(v_ready.attr("copy"),{},{});
    v_ready_side.set(V(0),V(0.0));
    v_ready_side.set(V(3),call(global("float"),{call(global("np").attr("clip"),{v_ready_side.get(V(3)),v_limits_arr.get(tup({V(3),V(0)})),v_limits_arr.get(tup({V(3),V(1)}))},{})},{}));
    v_self.attr("arms").set(v_side,call(global("ArmState"),{},{{"side",v_side},{"tag",v_tag},{"joint_ids",call(global("tuple"),{v_joint_ids},{})},{"qpos_adrs",call(global("tuple"),{v_qpos_adrs},{})},{"dof_adrs",call(global("tuple"),{v_dof_adrs},{})},{"actuator_ids",call(global("tuple"),{v_actuator_ids},{})},{"cup_site",v_site},{"limits",v_limits_arr},{"cmd_joints",call(v_ready_side.attr("copy"),{},{})},{"target_joints",call(v_ready_side.attr("copy"),{},{})}}));
  }
  return V();
}

static V ArmController_stow(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"side"});
  V v_arm,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_arm = v_self.attr("arms").get(v_side);
  v_arm.attrset("mode",V("stow"));
  v_arm.attrset("target_cup",V());
  v_arm.attrset("target_frame",V("world"));
  v_arm.attrset("path",lst({}));
  v_arm.attrset("path_index",V(0));
  v_arm.attrset("target_joints",call(v_self.attr("_ready_joints"),{v_arm},{}));
  return V();
}

static V ArmController_pick(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"side","box_center"});
  V v_box_center,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_box_center=argsvalue(args,kwargs,1,"box_center",V(),true);
  if(cmp(v_box_center,V(),6).truth()){
    return V();
  }
  call(v_self.attr("_set_vertical_path"),{v_self.attr("arms").get(v_side),bin(call(global("np").attr("asarray"),{v_box_center},{{"dtype",global("np").attr("float64")}}),call(global("np").attr("array"),{lst({V(0.0),V(0.0),V(0.1)})},{}),0),V("pick")},{});
  return V();
}

static V ArmController_pick_body(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"side","box_center"});
  V v_box_center,v_center,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_box_center=argsvalue(args,kwargs,1,"box_center",V(),true);
  v_center = call(global("np").attr("asarray"),{v_box_center},{{"dtype",global("np").attr("float64")}});
  if(lor(cmp(v_center.attr("shape"),tup({V(3)}),3),[&](){return V(!call(call(global("np").attr("isfinite"),{v_center},{}).attr("all"),{},{}).truth());}).truth()){
    raise_python(call(global("ValueError"),{V("body box center must be a finite 3-vector")},{}));
  }
  call(v_self.attr("_set_vertical_path"),{v_self.attr("arms").get(v_side),bin(v_center,call(global("np").attr("array"),{lst({V(0.0),V(0.0),V(0.1)})},{}),0),V("pick")},{{"frame",V("body")}});
  return V();
}

static V ArmController_place(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"side","box_center","base_pose","base_height"});
  V v_ARM_PICK_BASE_HEIGHT,v_base_height,v_base_pose,v_box_center,v_center,v_frame,v_placement_body_center,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_box_center=argsvalue(args,kwargs,1,"box_center",V(),true);
  v_base_pose=argsvalue(args,kwargs,100000,"base_pose",V(),false);
  v_base_height=argsvalue(args,kwargs,100000,"base_height",V(),false);
  if(cmp(v_box_center,V(),6).truth()){
    return V();
  }
  v_center = call(global("np").attr("asarray"),{v_box_center},{{"dtype",global("np").attr("float64")}});
  v_frame = V("world");
  if(cmp(v_base_pose,V(),7).truth()){
    v_placement_body_center = import_module("sim.place_calibration").attr("placement_body_center");
    v_ARM_PICK_BASE_HEIGHT = import_module("sim.config").attr("ARM_PICK_BASE_HEIGHT");
    v_center = call(v_placement_body_center,{v_center,v_base_pose,(cmp(v_base_height,V(),6).truth()?v_ARM_PICK_BASE_HEIGHT:v_base_height)},{});
    v_frame = V("body");
  }
  call(v_self.attr("_set_vertical_path"),{v_self.attr("arms").get(v_side),bin(v_center,call(global("np").attr("array"),{lst({V(0.0),V(0.0),V(0.1)})},{}),0),V("place")},{{"frame",v_frame}});
  return V();
}

static V ArmController_place_body(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"side","box_center"});
  V v_box_center,v_center,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_box_center=argsvalue(args,kwargs,1,"box_center",V(),true);
  v_center = call(global("np").attr("asarray"),{v_box_center},{{"dtype",global("np").attr("float64")}});
  if(lor(cmp(v_center.attr("shape"),tup({V(3)}),3),[&](){return V(!call(call(global("np").attr("isfinite"),{v_center},{}).attr("all"),{},{}).truth());}).truth()){
    raise_python(call(global("ValueError"),{V("finite body placement center required")},{}));
  }
  call(v_self.attr("_set_vertical_path"),{v_self.attr("arms").get(v_side),bin(v_center,call(global("np").attr("array"),{lst({V(0.0),V(0.0),V(0.1)})},{}),0),V("place")},{{"frame",V("body")}});
  return V();
}

static V ArmController__set_vertical_path(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"arm","final_cup","mode","frame"});
  V v_arm,v_final_cup,v_frame,v_mode;
  v_arm=argsvalue(args,kwargs,0,"arm",V(),true);
  v_final_cup=argsvalue(args,kwargs,1,"final_cup",V(),true);
  v_mode=argsvalue(args,kwargs,2,"mode",V(),true);
  v_frame=argsvalue(args,kwargs,3,"frame",V("world"),false);
  if(land(cmp(v_arm.attr("mode"),v_mode,2),[&](){return land(cmp(v_arm.attr("target_frame"),v_frame,2),[&](){return land(cmp(v_arm.attr("target_cup"),V(),7),[&](){return lor(cmp(v_frame,V("body"),2),[&](){return cmp(call(global("np").attr("linalg").attr("norm"),{bin(v_arm.attr("target_cup"),v_final_cup,1)},{}),V(0.02),0);});});});}).truth()){
    v_arm.attrset("target_cup",call(v_final_cup.attr("copy"),{},{}));
    if(v_arm.attr("path").truth()){
      v_arm.attr("path").set(neg(V(1)),call(v_final_cup.attr("copy"),{},{}));
      if(cmp(call(global("len"),{v_arm.attr("path")},{}),V(1),4).truth()){
        v_arm.attr("path").set(V(0),bin(v_final_cup,call(global("np").attr("array"),{lst({V(0.0),V(0.0),global("ARM_HOVER_HEIGHT")})},{}),0));
      }
    }
    return V();
  }
  v_arm.attrset("mode",v_mode);
  v_arm.attrset("target_frame",v_frame);
  v_arm.attrset("target_cup",call(v_final_cup.attr("copy"),{},{}));
  v_arm.attrset("path",lst({bin(v_final_cup,call(global("np").attr("array"),{lst({V(0.0),V(0.0),global("ARM_HOVER_HEIGHT")})},{}),0),call(v_final_cup.attr("copy"),{},{})}));
  v_arm.attrset("path_index",V(0));
  return V();
}

static V ArmController_retract(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"side"});
  V v_arm,v_lift,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_arm = v_self.attr("arms").get(v_side);
  v_lift = bin(call(v_self.attr("cup_world"),{v_side},{}),call(global("np").attr("array"),{lst({V(0.0),V(0.0),global("ARM_RETRACT_LIFT")})},{}),0);
  v_arm.attrset("mode",V("retract"));
  v_arm.attrset("target_frame",V("world"));
  v_arm.attrset("target_cup",v_lift);
  v_arm.attrset("path",lst({v_lift}));
  v_arm.attrset("path_index",V(0));
  v_arm.attrset("retract_elapsed",V(0.0));
  return V();
}

static V ArmController_carry(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"side"});
  V v_arm,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_arm = v_self.attr("arms").get(v_side);
  v_arm.attrset("mode",V("carry"));
  v_arm.attrset("target_frame",V("world"));
  v_arm.attrset("target_cup",V());
  v_arm.attrset("path",lst({}));
  v_arm.attrset("path_index",V(0));
  return V();
}

static V ArmController_step(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,3,{"dt","base_pos","base_quat"});
  V v_adr,v_arm,v_base_pos,v_base_quat,v_cup,v_delta,v_desired,v_dt,v_hover,v_local,v_max_step,v_reached_lift,v_target_cup,v_value;
  v_dt=argsvalue(args,kwargs,0,"dt",V(),true);
  v_base_pos=argsvalue(args,kwargs,1,"base_pos",V(),true);
  v_base_quat=argsvalue(args,kwargs,2,"base_quat",V(),true);
  for(auto _v8:call(v_self.attr("arms").attr("values"),{},{}).p){
    v_arm = V(_v8);
    if(cmp(v_arm.attr("mode"),V("retract"),2).truth()){
      v_arm.attrset("retract_elapsed",ibin(v_arm.attr("retract_elapsed"),v_dt,0));
    }
    if(cmp(v_arm.attr("mode"),V("carry"),2).truth()){
      v_local = call(global("np").attr("array"),{lst({global("ARM_CARRY_BOX").get(V(0)),bin(v_arm.attr("side"),global("ARM_CARRY_BOX").get(V(1)),2),global("ARM_CARRY_BOX").get(V(2))})},{});
      v_target_cup = bin(bin(v_base_pos,call(global("quat_rotate"),{v_base_quat,v_local},{}),0),call(global("np").attr("array"),{lst({V(0.0),V(0.0),V(0.1)})},{}),0);
    }else{
      if(v_arm.attr("path").truth()){
        if(cmp(v_arm.attr("path_index"),bin(call(global("len"),{v_arm.attr("path")},{}),V(1),1),0).truth()){
          v_hover = v_arm.attr("path").get(v_arm.attr("path_index"));
          v_cup = (cmp(v_arm.attr("target_frame"),V("body"),2).truth()?call(v_self.attr("cup_body"),{v_arm.attr("side")},{}):call(v_self.attr("cup_world"),{v_arm.attr("side")},{}));
          if(cmp(call(global("float"),{call(global("np").attr("linalg").attr("norm"),{bin(v_cup,v_hover,1)},{})},{}),V(0.055),0).truth()){
            v_arm.attrset("path_index",ibin(v_arm.attr("path_index"),V(1),0));
          }
        }
        v_target_cup = v_arm.attr("path").get(v_arm.attr("path_index"));
      }else{
        v_target_cup = v_arm.attr("target_cup");
      }
    }
    if(cmp(v_target_cup,V(),6).truth()){
      v_desired = call(v_self.attr("_ready_joints"),{v_arm},{});
    }else{
      if(cmp(v_arm.attr("target_frame"),V("body"),2).truth()){
        v_desired = call(global("solve_arm_body_ik"),{v_target_cup,v_arm.attr("side"),v_arm.attr("limits")},{});
      }else{
        v_desired = call(global("solve_arm_ik"),{v_base_pos,v_base_quat,v_target_cup,v_arm.attr("side"),v_arm.attr("limits")},{});
      }
    }
    if(land(cmp(v_arm.attr("mode"),V("retract"),2),[&](){return cmp(v_arm.attr("target_cup"),V(),7);}).truth()){
      v_reached_lift = cmp(call(global("float"),{call(global("np").attr("linalg").attr("norm"),{bin(call(v_self.attr("cup_world"),{v_arm.attr("side")},{}),v_arm.attr("target_cup"),1)},{})},{}),V(0.04),0);
      if(lor(v_reached_lift,[&](){return cmp(v_arm.attr("retract_elapsed"),V(0.75),4);}).truth()){
        v_arm.attrset("mode",V("stow"));
        v_arm.attrset("path",lst({}));
        v_arm.attrset("target_cup",V());
        v_desired = call(v_self.attr("_ready_joints"),{v_arm},{});
      }
    }
    v_desired.set(V(0),call(global("nearest_angle"),{call(global("float"),{v_desired.get(V(0))},{}),call(global("float"),{v_arm.attr("cmd_joints").get(V(0))},{})},{}));
    v_desired.set(V(3),call(global("nearest_angle"),{call(global("float"),{v_desired.get(V(3))},{}),call(global("float"),{v_arm.attr("cmd_joints").get(V(3))},{})},{}));
    v_desired = call(global("np").attr("clip"),{v_desired,v_arm.attr("limits").get(tup({slice(V(),V(),V()),V(0)})),v_arm.attr("limits").get(tup({slice(V(),V(),V()),V(1)}))},{});
    v_max_step = bin(global("ARM_JOINT_RATE"),v_dt,2);
    v_delta = call(global("np").attr("clip"),{bin(v_desired,v_arm.attr("cmd_joints"),1),neg(v_max_step),v_max_step},{});
    v_arm.attrset("cmd_joints",ibin(v_arm.attr("cmd_joints"),v_delta,0));
    v_arm.attrset("target_joints",v_desired);
    for(auto _v9:call(global("zip"),{v_arm.attr("actuator_ids"),v_arm.attr("cmd_joints")},{}).p){
      V _v10=unpack(V(_v9),2);
      v_adr = _v10.get(V(0));
      v_value = _v10.get(V(1));
      v_self.attr("data").attr("ctrl").set(v_adr,v_value);
    }
  }
  return V();
}

static V ArmController__ready_joints(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"arm"});
  V v_arm,v_joints;
  v_arm=argsvalue(args,kwargs,0,"arm",V(),true);
  v_joints = call(v_self.attr("ready_joints").attr("copy"),{},{});
  v_joints.set(V(0),bin(global("ARM_READY_YAW"),v_arm.attr("side"),2));
  return call(global("np").attr("clip"),{v_joints,v_arm.attr("limits").get(tup({slice(V(),V(),V()),V(0)})),v_arm.attr("limits").get(tup({slice(V(),V(),V()),V(1)}))},{});
  return V();
}

static V ArmController_grasp_coverage(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"side","box_center","box_quat","half"});
  V v_box_center,v_box_quat,v_cup,v_half,v_limit,v_offset,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_box_center=argsvalue(args,kwargs,1,"box_center",V(),true);
  v_box_quat=argsvalue(args,kwargs,2,"box_quat",V(),false);
  v_half=argsvalue(args,kwargs,3,"half",global("CARGO_HALF_SIZE"),false);
  v_cup = call(v_self.attr("cup_world"),{v_side},{});
  v_offset = bin(call(global("np").attr("asarray"),{v_cup},{{"dtype",global("np").attr("float64")}}),call(global("np").attr("asarray"),{v_box_center},{{"dtype",global("np").attr("float64")}}),1);
  if(cmp(v_box_quat,V(),7).truth()){
    v_offset = call(global("quat_rotate_inv"),{call(global("np").attr("asarray"),{v_box_quat},{{"dtype",global("np").attr("float64")}}),v_offset},{});
  }
  v_limit = bin(bin(call(global("float"),{v_half},{}),global("ARM_CUP_RADIUS"),1),global("ARM_GRASP_MARGIN"),1);
  return land(cmp(call(global("abs"),{call(global("float"),{v_offset.get(V(0))},{})},{}),v_limit,1),[&](){return land(cmp(call(global("abs"),{call(global("float"),{v_offset.get(V(1))},{})},{}),v_limit,1),[&](){return cmp(call(global("abs"),{bin(call(global("float"),{v_offset.get(V(2))},{}),call(global("float"),{v_half},{}),1)},{}),V(0.012),1);});});
  return V();
}

static V ArmController_cup_world(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"side"});
  V v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  return call(v_self.attr("data").attr("site_xpos").get(v_self.attr("arms").get(v_side).attr("cup_site")).attr("copy"),{},{});
  return V();
}

static V ArmController_cup_body(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"side"});
  V v_arm,v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_arm = v_self.attr("arms").get(v_side);
  return call(global("arm_body_fk"),{v_self.attr("data").attr("qpos").get(call(global("list"),{v_arm.attr("qpos_adrs")},{})),v_side},{});
  return V();
}

static V ArmController_body_path_feasible(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"side","box_center"});
  V v_arm,v_box_center,v_center,v_final,v_joints,v_side,v_target;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_box_center=argsvalue(args,kwargs,1,"box_center",V(),true);
  v_center = call(global("np").attr("asarray"),{v_box_center},{{"dtype",global("np").attr("float64")}});
  if(lor(cmp(v_center.attr("shape"),tup({V(3)}),3),[&](){return V(!call(call(global("np").attr("isfinite"),{v_center},{}).attr("all"),{},{}).truth());}).truth()){
    return V(false);
  }
  v_arm = v_self.attr("arms").get(v_side);
  v_final = bin(v_center,call(global("np").attr("array"),{lst({V(0.0),V(0.0),global("CARGO_HALF_SIZE")})},{}),0);
  for(auto _v11:tup({v_final,bin(v_final,call(global("np").attr("array"),{lst({V(0.0),V(0.0),global("ARM_HOVER_HEIGHT")})},{}),0)}).p){
    v_target = V(_v11);
    v_joints = call(global("solve_arm_body_ik"),{v_target,v_side,v_arm.attr("limits")},{});
    if(cmp(call(global("np").attr("linalg").attr("norm"),{bin(call(global("arm_body_fk"),{v_joints,v_side},{}),v_target,1)},{}),global("ARM_REACH_TOLERANCE"),4).truth()){
      return V(false);
    }
  }
  return V(true);
  return V();
}

static V ArmController_world_path_feasible(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"side","box_center","base_pos","base_quat"});
  V v_arm,v_base_pos,v_base_quat,v_box_center,v_center,v_final,v_joints,v_local,v_side,v_target;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_box_center=argsvalue(args,kwargs,1,"box_center",V(),true);
  v_base_pos=argsvalue(args,kwargs,2,"base_pos",V(),true);
  v_base_quat=argsvalue(args,kwargs,3,"base_quat",V(),true);
  v_center = call(global("np").attr("asarray"),{v_box_center},{{"dtype",global("np").attr("float64")}});
  if(lor(cmp(v_center.attr("shape"),tup({V(3)}),3),[&](){return V(!call(call(global("np").attr("isfinite"),{v_center},{}).attr("all"),{},{}).truth());}).truth()){
    return V(false);
  }
  v_arm = v_self.attr("arms").get(v_side);
  v_final = bin(v_center,bin(global("WORLD_UP"),global("CARGO_HALF_SIZE"),2),0);
  for(auto _v12:tup({v_final,bin(v_final,bin(global("WORLD_UP"),global("ARM_HOVER_HEIGHT"),2),0)}).p){
    v_target = V(_v12);
    v_local = call(global("quat_rotate_inv"),{v_base_quat,bin(v_target,v_base_pos,1)},{});
    v_joints = call(global("solve_arm_body_ik"),{v_local,v_side,v_arm.attr("limits")},{});
    if(cmp(call(global("np").attr("linalg").attr("norm"),{bin(call(global("arm_body_fk"),{v_joints,v_side},{}),v_local,1)},{}),global("ARM_REACH_TOLERANCE"),4).truth()){
      return V(false);
    }
  }
  return V(true);
  return V();
}

static V ArmController_joints(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"side"});
  V v_side;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  return call(v_self.attr("arms").get(v_side).attr("cmd_joints").attr("copy"),{},{});
  return V();
}

static V ArmController_is_reached(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"side","tolerance"});
  V v_arm,v_cup,v_side,v_tolerance;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_tolerance=argsvalue(args,kwargs,1,"tolerance",V(0.06),false);
  v_arm = v_self.attr("arms").get(v_side);
  if(cmp(v_arm.attr("target_cup"),V(),6).truth()){
    return V(false);
  }
  if(land(v_arm.attr("path"),[&](){return cmp(v_arm.attr("path_index"),bin(call(global("len"),{v_arm.attr("path")},{}),V(1),1),0);}).truth()){
    return V(false);
  }
  v_cup = (cmp(v_arm.attr("target_frame"),V("body"),2).truth()?call(v_self.attr("cup_body"),{v_side},{}):call(v_self.attr("cup_world"),{v_side},{}));
  return cmp(call(global("float"),{call(global("np").attr("linalg").attr("norm"),{bin(v_cup,v_arm.attr("target_cup"),1)},{})},{}),v_tolerance,0);
  return V();
}

static V ArmController_carried_box_pose(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"side","base_quat"});
  V v_arm,v_axis,v_base_quat,v_forward,v_origin,v_pos,v_rotation,v_side,v_yaw;
  v_side=argsvalue(args,kwargs,0,"side",V(),true);
  v_base_quat=argsvalue(args,kwargs,1,"base_quat",V(),false);
  v_arm = v_self.attr("arms").get(v_side);
  v_rotation = call(v_self.attr("data").attr("site_xmat").get(v_arm.attr("cup_site")).attr("reshape"),{V(3),V(3)},{});
  v_origin = call(v_self.attr("data").attr("site_xpos").get(v_arm.attr("cup_site")).attr("copy"),{},{});
  v_axis = call(v_rotation.get(tup({slice(V(),V(),V()),V(2)})).attr("copy"),{},{});
  v_pos = bin(v_origin,bin(v_axis,global("CARGO_HALF_SIZE"),2),1);
  v_forward = v_rotation.get(tup({slice(V(),V(),V()),V(0)}));
  v_yaw = call(global("math").attr("atan2"),{v_forward.get(V(1)),v_forward.get(V(0))},{});
  return tup({v_pos,call(global("quat_from_yaw"),{v_yaw},{})});
  return V();
}

static V ArmController_reset(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"base_pos","base_quat"});
  V v_aid,v_arm,v_base_pos,v_base_quat,v_joints,v_qa,v_qd,v_side,v_value;
  v_base_pos=argsvalue(args,kwargs,0,"base_pos",V(),true);
  v_base_quat=argsvalue(args,kwargs,1,"base_quat",V(),true);
  for(auto _v13:call(v_self.attr("arms").attr("items"),{},{}).p){
    V _v14=unpack(V(_v13),2);
    v_side = _v14.get(V(0));
    v_arm = _v14.get(V(1));
    v_joints = call(v_self.attr("_ready_joints"),{v_arm},{});
    for(auto _v15:call(global("zip"),{v_arm.attr("qpos_adrs"),v_arm.attr("dof_adrs"),v_joints},{}).p){
      V _v16=unpack(V(_v15),3);
      v_qa = _v16.get(V(0));
      v_qd = _v16.get(V(1));
      v_value = _v16.get(V(2));
      v_self.attr("data").attr("qpos").set(v_qa,v_value);
      v_self.attr("data").attr("qvel").set(v_qd,V(0.0));
    }
    for(auto _v17:call(global("zip"),{v_arm.attr("actuator_ids"),v_joints},{}).p){
      V _v18=unpack(V(_v17),2);
      v_aid = _v18.get(V(0));
      v_value = _v18.get(V(1));
      v_self.attr("data").attr("ctrl").set(v_aid,v_value);
    }
    v_arm.attrset("cmd_joints",call(v_joints.attr("copy"),{},{}));
    v_arm.attrset("target_joints",call(v_joints.attr("copy"),{},{}));
    v_arm.attrset("mode",V("stow"));
    v_arm.attrset("target_frame",V("world"));
    v_arm.attrset("target_cup",V());
    v_arm.attrset("path",lst({}));
    v_arm.attrset("path_index",V(0));
    v_arm.attrset("retract_elapsed",V(0.0));
  }
  call(v_self.attr("mujoco").attr("mj_forward"),{v_self.attr("model"),v_self.attr("data")},{});
  return V();
}

} // namespace arms_native
void bind_arms(pybind11::module_& m){using namespace arms_native;
m.def("nearest_angle",[](py::args a,py::kwargs k){return nearest_angle(a,k).p;});
m.def("quat_from_yaw",[](py::args a,py::kwargs k){return quat_from_yaw(a,k).p;});
m.def("quat_rotate",[](py::args a,py::kwargs k){return quat_rotate(a,k).p;});
m.def("quat_rotate_inv",[](py::args a,py::kwargs k){return quat_rotate_inv(a,k).p;});
m.def("solve_arm_ik",[](py::args a,py::kwargs k){return solve_arm_ik(a,k).p;});
m.def("solve_arm_body_ik",[](py::args a,py::kwargs k){return solve_arm_body_ik(a,k).p;});
m.def("arm_body_fk",[](py::args a,py::kwargs k){return arm_body_fk(a,k).p;});
py::class_<ArmState> c_ArmState(m,"ArmState",py::dynamic_attr());c_ArmState.def(py::init<>());
c_ArmState.def("_initialize",[](py::object s,py::args a,py::kwargs k){return ArmState___init__(s,a,k).p;});
py::class_<ArmController> c_ArmController(m,"ArmController",py::dynamic_attr());c_ArmController.def(py::init<>());
c_ArmController.def("_initialize",[](py::object s,py::args a,py::kwargs k){return ArmController___init__(s,a,k).p;});
c_ArmController.def("stow",[](py::object s,py::args a,py::kwargs k){return ArmController_stow(s,a,k).p;});
c_ArmController.def("pick",[](py::object s,py::args a,py::kwargs k){return ArmController_pick(s,a,k).p;});
c_ArmController.def("pick_body",[](py::object s,py::args a,py::kwargs k){return ArmController_pick_body(s,a,k).p;});
c_ArmController.def("place",[](py::object s,py::args a,py::kwargs k){return ArmController_place(s,a,k).p;});
c_ArmController.def("place_body",[](py::object s,py::args a,py::kwargs k){return ArmController_place_body(s,a,k).p;});
c_ArmController.def("_set_vertical_path",[](py::object s,py::args a,py::kwargs k){return ArmController__set_vertical_path(s,a,k).p;});
c_ArmController.def("retract",[](py::object s,py::args a,py::kwargs k){return ArmController_retract(s,a,k).p;});
c_ArmController.def("carry",[](py::object s,py::args a,py::kwargs k){return ArmController_carry(s,a,k).p;});
c_ArmController.def("step",[](py::object s,py::args a,py::kwargs k){return ArmController_step(s,a,k).p;});
c_ArmController.def("_ready_joints",[](py::object s,py::args a,py::kwargs k){return ArmController__ready_joints(s,a,k).p;});
c_ArmController.def("grasp_coverage",[](py::object s,py::args a,py::kwargs k){return ArmController_grasp_coverage(s,a,k).p;});
c_ArmController.def("cup_world",[](py::object s,py::args a,py::kwargs k){return ArmController_cup_world(s,a,k).p;});
c_ArmController.def("cup_body",[](py::object s,py::args a,py::kwargs k){return ArmController_cup_body(s,a,k).p;});
c_ArmController.def("body_path_feasible",[](py::object s,py::args a,py::kwargs k){return ArmController_body_path_feasible(s,a,k).p;});
c_ArmController.def("world_path_feasible",[](py::object s,py::args a,py::kwargs k){return ArmController_world_path_feasible(s,a,k).p;});
c_ArmController.def("joints",[](py::object s,py::args a,py::kwargs k){return ArmController_joints(s,a,k).p;});
c_ArmController.def("is_reached",[](py::object s,py::args a,py::kwargs k){return ArmController_is_reached(s,a,k).p;});
c_ArmController.def("carried_box_pose",[](py::object s,py::args a,py::kwargs k){return ArmController_carried_box_pose(s,a,k).p;});
c_ArmController.def("reset",[](py::object s,py::args a,py::kwargs k){return ArmController_reset(s,a,k).p;});
m.attr("arms_WORLD_UP") = global("WORLD_UP").p;
m.attr("arms__EPS") = global("_EPS").p;
}

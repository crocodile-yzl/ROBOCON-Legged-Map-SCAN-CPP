// Generated native C++ migration; provenance: native/migration_reference/scan_planner.py
#include "domain_runtime.hpp"
namespace scan_planner_native {
using namespace armnav;
static V global(const std::string&);
inline V import_module(const char*n){if(std::string(n)=="math")return native_math();if(std::string(n)=="heapq")return native_heap();return py::module_::import(n);}
inline void raise_python(V x){PyErr_SetObject(reinterpret_cast<PyObject*>(Py_TYPE(x.p.ptr())),x.p.ptr());throw py::error_already_set();}
static V global(const std::string& n){
  static auto* cache=new std::unordered_map<std::string,V>;auto found=cache->find(n);if(found!=cache->end())return found->second;V v;
  if(n=="heapq"){v=import_module("heapq");cache->emplace(n,v);return v;}
  if(n=="math"){v=import_module("math");cache->emplace(n,v);return v;}
  if(n=="dataclass"){v=import_module("dataclasses").attr("dataclass");cache->emplace(n,v);return v;}
  if(n=="np"){v=import_module("numpy");cache->emplace(n,v);return v;}
  if(n=="binary_dilation"){v=dilation();cache->emplace(n,v);return v;}
  if(n=="ROBOT_RADIUS"){v=import_module("sim.config").attr("ROBOT_RADIUS");cache->emplace(n,v);return v;}
  if(n=="WALKABLE_PREFIXES"){v=tup({V("ground"),V("arena"),V("extra_area_floor"),V("start_zone"),V("extra_start_zone"),V("extra_storage"),V("extra_home"),V("gravel_"),V("wood_"),V("tire_ring"),V("L_pile"),V("stepping_stones_"),V("stairs_"),V("platform_"),V("ramp_"),V("bridge"),V("big_slope"),V("crossbar")});cache->emplace(n,v);return v;}
  if(n=="BLOCKING_PREFIXES"){v=tup({V("extra_wall"),V("extra_bar"),V("high_wall"),V("limit_frame"),V("pit_wall"),V("pit_separator")});cache->emplace(n,v);return v;}
  if(n=="BODY_BAND"){v=tup({V(0.02),V(0.62)});cache->emplace(n,v);return v;}
  if(n=="HEADINGS"){v=V(8);cache->emplace(n,v);return v;}
  if(n=="TURN_COST"){v=V(0.08);cache->emplace(n,v);return v;}
  if(n=="Z_GRAD_WEIGHT"){v=V(0.55);cache->emplace(n,v);return v;}
  if(n=="MAX_SLOPE"){v=V(1.25);cache->emplace(n,v);return v;}
  if(n=="MAX_EXPANSIONS"){v=V(120000);cache->emplace(n,v);return v;}
  if(n=="PathPlan")return import_module("sim.scan_planner").attr("PathPlan");
  if(n=="TwinCylinder")return import_module("sim.scan_planner").attr("TwinCylinder");
  if(n=="SpatialMap")return import_module("sim.scan_planner").attr("SpatialMap");
  if(n=="ScanPlanner")return import_module("sim.scan_planner").attr("ScanPlanner");
  if(n=="ScanPathFollower")return import_module("sim.scan_planner").attr("ScanPathFollower");
  if(n=="_geom_aabb")return import_module("sim.scan_planner").attr("_geom_aabb");
  if(n=="_bar_aabb")return import_module("sim.scan_planner").attr("_bar_aabb");
  return builtin(n.c_str());
}
static V _geom_aabb(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,3,{"model","data","gid"});
  V v_adr,v_count,v_data,v_gid,v_gtype,v_mat,v_model,v_mujoco,v_pos,v_size,v_verts;
  v_model=argsvalue(args,kwargs,0,"model",V(),true);
  v_data=argsvalue(args,kwargs,1,"data",V(),true);
  v_gid=argsvalue(args,kwargs,2,"gid",V(),true);
  v_mujoco = import_module("mujoco");
  v_gtype = v_model.attr("geom_type").get(v_gid);
  v_pos = v_data.attr("geom_xpos").get(v_gid);
  v_mat = call(v_data.attr("geom_xmat").get(v_gid).attr("reshape"),{V(3),V(3)},{});
  v_size = v_model.attr("geom_size").get(v_gid);
  if(cmp(v_gtype,v_mujoco.attr("mjtGeom").attr("mjGEOM_BOX"),2).truth()){
    return tup({bin(v_pos,bin(call(global("np").attr("abs"),{v_mat},{}),v_size,8),1),bin(v_pos,bin(call(global("np").attr("abs"),{v_mat},{}),v_size,8),0)});
  }
  if(cmp(v_gtype,tup({v_mujoco.attr("mjtGeom").attr("mjGEOM_CYLINDER"),v_mujoco.attr("mjtGeom").attr("mjGEOM_CAPSULE")}),8).truth()){
    return tup({bin(v_pos,bin(call(global("np").attr("abs"),{v_mat},{}),call(global("np").attr("array"),{lst({v_size.get(V(0)),v_size.get(V(0)),v_size.get(V(1))})},{}),8),1),bin(v_pos,bin(call(global("np").attr("abs"),{v_mat},{}),call(global("np").attr("array"),{lst({v_size.get(V(0)),v_size.get(V(0)),v_size.get(V(1))})},{}),8),0)});
  }
  if(cmp(v_gtype,v_mujoco.attr("mjtGeom").attr("mjGEOM_SPHERE"),2).truth()){
    return tup({bin(v_pos,v_size.get(V(0)),1),bin(v_pos,v_size.get(V(0)),0)});
  }
  if(cmp(v_gtype,v_mujoco.attr("mjtGeom").attr("mjGEOM_MESH"),2).truth()){
    v_adr = v_model.attr("mesh_vertadr").get(v_model.attr("geom_dataid").get(v_gid));
    v_count = v_model.attr("mesh_vertnum").get(v_model.attr("geom_dataid").get(v_gid));
    v_verts = bin(bin(v_model.attr("mesh_vert").get(slice(v_adr,bin(v_adr,v_count,0),V())),v_mat.attr("T"),8),v_pos,0);
    return tup({call(v_verts.attr("min"),{},{{"axis",V(0)}}),call(v_verts.attr("max"),{},{{"axis",V(0)}})});
  }
  return tup({v_pos,v_pos});
  return V();
}

static V _bar_aabb(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,3,{"model","data","gid"});
  V v_center,v_data,v_extent,v_gid,v_half_length,v_kind,v_model,v_mujoco,v_radius;
  v_model=argsvalue(args,kwargs,0,"model",V(),true);
  v_data=argsvalue(args,kwargs,1,"data",V(),true);
  v_gid=argsvalue(args,kwargs,2,"gid",V(),true);
  v_mujoco = import_module("mujoco");
  v_kind = call(global("int"),{v_model.attr("geom_type").get(v_gid)},{});
  if(cmp(v_kind,tup({call(global("int"),{v_mujoco.attr("mjtGeom").attr("mjGEOM_CYLINDER")},{}),call(global("int"),{v_mujoco.attr("mjtGeom").attr("mjGEOM_CAPSULE")},{})}),8).truth()){
    V _v1=unpack(call(global("map"),{global("float"),v_model.attr("geom_size").get(tup({v_gid,slice(V(),V(2),V())}))},{}),2);
    v_radius = _v1.get(V(0));
    v_half_length = _v1.get(V(1));
    if(cmp(v_kind,call(global("int"),{v_mujoco.attr("mjtGeom").attr("mjGEOM_CAPSULE")},{}),2).truth()){
      v_half_length = ibin(v_half_length,v_radius,0);
    }
    v_extent = bin(call(global("np").attr("abs"),{call(v_data.attr("geom_xmat").get(v_gid).attr("reshape"),{V(3),V(3)},{})},{}),call(global("np").attr("array"),{lst({v_radius,v_radius,v_half_length})},{}),8);
    v_center = v_data.attr("geom_xpos").get(v_gid);
    return tup({bin(v_center,v_extent,1),bin(v_center,v_extent,0)});
  }
  return call(global("_geom_aabb"),{v_model,v_data,v_gid},{});
  return V();
}

struct PathPlan {};
static V PathPlan___init__(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"points","length","ok","yaw_aware"});
  V v_length,v_ok,v_points,v_yaw_aware;
  v_points=argsvalue(args,kwargs,0,"points",V(),true);
  v_length=argsvalue(args,kwargs,1,"length",V(),true);
  v_ok=argsvalue(args,kwargs,2,"ok",V(true),false);
  v_yaw_aware=argsvalue(args,kwargs,3,"yaw_aware",V(true),false);
  v_self.attrset("points",v_points);
  v_self.attrset("length",v_length);
  v_self.attrset("ok",v_ok);
  v_self.attrset("yaw_aware",v_yaw_aware);
  return V();
}

struct TwinCylinder {};
static V TwinCylinder___init__(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"radius","offset"});
  V v_offset,v_radius;
  v_radius=argsvalue(args,kwargs,0,"radius",V(0.235),false);
  v_offset=argsvalue(args,kwargs,1,"offset",V(0.15),false);
  v_self.attrset("radius",call(global("float"),{v_radius},{}));
  v_self.attrset("offset",call(global("float"),{v_offset},{}));
  return V();
}

static V TwinCylinder_reach(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,0,{});
  return bin(v_self.attr("offset"),v_self.attr("radius"),0);
  return V();
}

static V TwinCylinder_samples(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,0,{});
  V v_angle,v_centre,v_count,v_k,v_pts,v_ring;
  v_pts = lst({});
  for(auto _v2:tup({neg(v_self.attr("offset")),v_self.attr("offset")}).p){
    v_centre = V(_v2);
    call(v_pts.attr("append"),{tup({v_centre,V(0.0)})},{});
    for(auto _v3:tup({tup({V(0.45),V(8)}),tup({V(1.0),V(18)})}).p){
      V _v4=unpack(V(_v3),2);
      v_ring = _v4.get(V(0));
      v_count = _v4.get(V(1));
      for(auto _v5:call(global("range"),{v_count},{}).p){
        v_k = V(_v5);
        v_angle = bin(bin(bin(V(2.0),global("math").attr("pi"),2),v_k,2),v_count,3);
        call(v_pts.attr("append"),{tup({bin(v_centre,bin(bin(v_ring,v_self.attr("radius"),2),call(global("math").attr("cos"),{v_angle},{}),2),0),bin(bin(v_ring,v_self.attr("radius"),2),call(global("math").attr("sin"),{v_angle},{}),2)})},{});
      }
    }
  }
  return call(global("np").attr("asarray"),{v_pts},{{"dtype",global("np").attr("float64")}});
  return V();
}

struct SpatialMap {};
static V SpatialMap___init__(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,6,{"model","data","resolution","dz","zmin","zmax"});
  V v_data,v_dz,v_gx,v_gy,v_model,v_mujoco,v_resolution,v_zmax,v_zmin;
  v_model=argsvalue(args,kwargs,0,"model",V(),true);
  v_data=argsvalue(args,kwargs,1,"data",V(),true);
  v_resolution=argsvalue(args,kwargs,2,"resolution",V(0.1),false);
  v_dz=argsvalue(args,kwargs,3,"dz",V(0.1),false);
  v_zmin=argsvalue(args,kwargs,4,"zmin",neg(V(0.05)),false);
  v_zmax=argsvalue(args,kwargs,5,"zmax",V(1.15),false);
  v_mujoco = import_module("mujoco");
  call(v_mujoco.attr("mj_forward"),{v_model,v_data},{});
  v_self.attrset("mujoco",v_mujoco);
  v_self.attrset("res",call(global("float"),{v_resolution},{}));
  V _v6=unpack(tup({neg(V(7.0)),V(14.0)}),2);
  v_self.attrset("x0",_v6.get(V(0)));
  v_self.attrset("x1",_v6.get(V(1)));
  V _v7=unpack(tup({neg(V(2.92)),V(2.92)}),2);
  v_self.attrset("y0",_v7.get(V(0)));
  v_self.attrset("y1",_v7.get(V(1)));
  v_self.attrset("nx",bin(call(global("int"),{call(global("round"),{bin(bin(v_self.attr("x1"),v_self.attr("x0"),1),v_self.attr("res"),3)},{})},{}),V(1),0));
  v_self.attrset("ny",bin(call(global("int"),{call(global("round"),{bin(bin(v_self.attr("y1"),v_self.attr("y0"),1),v_self.attr("res"),3)},{})},{}),V(1),0));
  v_self.attrset("z0",v_zmin);
  v_self.attrset("dz",v_dz);
  v_self.attrset("nz",bin(call(global("int"),{call(global("round"),{bin(bin(v_zmax,v_zmin,1),v_dz,3)},{})},{}),V(1),0));
  v_self.attrset("occupancy",call(global("np").attr("zeros"),{tup({v_self.attr("nz"),v_self.attr("nx"),v_self.attr("ny")})},{{"dtype",global("bool")}}));
  v_self.attrset("blocked_body",call(global("np").attr("zeros"),{tup({v_self.attr("nx"),v_self.attr("ny")})},{{"dtype",global("bool")}}));
  v_self.attrset("bar_body",call(global("np").attr("zeros_like"),{v_self.attr("blocked_body")},{}));
  v_self.attrset("nonbar_body",call(global("np").attr("zeros_like"),{v_self.attr("blocked_body")},{}));
  v_self.attrset("bar_aabbs",lst({}));
  v_self.attrset("height",call(global("np").attr("zeros"),{tup({v_self.attr("nx"),v_self.attr("ny")})},{{"dtype",global("np").attr("float64")}}));
  v_self.attrset("cover",call(global("np").attr("zeros"),{tup({v_self.attr("nx"),v_self.attr("ny")})},{{"dtype",global("bool")}}));
  call(v_self.attr("_build_occupancy"),{v_model,v_data},{});
  call(v_self.attr("_build_height"),{v_model,v_data},{});
  V _v8=unpack(call(global("np").attr("gradient"),{v_self.attr("height"),v_self.attr("res")},{}),2);
  v_gy = _v8.get(V(0));
  v_gx = _v8.get(V(1));
  v_self.attrset("slope",call(global("np").attr("hypot"),{v_gx,v_gy},{}));
  return V();
}

static V SpatialMap__build_occupancy(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"model","data"});
  V v_band_hi,v_band_lo,v_data,v_gid,v_hi,v_i0,v_i1,v_is_bar,v_j0,v_j1,v_k0,v_k1,v_lo,v_model,v_mujoco,v_name,v_provenance;
  v_model=argsvalue(args,kwargs,0,"model",V(),true);
  v_data=argsvalue(args,kwargs,1,"data",V(),true);
  v_mujoco = v_self.attr("mujoco");
  V _v9=unpack(global("BODY_BAND"),2);
  v_band_lo = _v9.get(V(0));
  v_band_hi = _v9.get(V(1));
  for(auto _v10:call(global("range"),{v_model.attr("ngeom")},{}).p){
    v_gid = V(_v10);
    if(cmp(v_model.attr("geom_group").get(v_gid),V(0),3).truth()){
      continue;
    }
    v_name = lor(call(v_model.attr("geom"),{v_gid},{}).attr("name"),[&](){return V("");});
    if(V(!call(v_name.attr("startswith"),{global("BLOCKING_PREFIXES")},{}).truth()).truth()){
      continue;
    }
    v_is_bar = call(v_name.attr("startswith"),{V("extra_bar")},{});
    V _v11=unpack((v_is_bar.truth()?call(global("_bar_aabb"),{v_model,v_data,v_gid},{}):call(global("_geom_aabb"),{v_model,v_data,v_gid},{})),2);
    v_lo = _v11.get(V(0));
    v_hi = _v11.get(V(1));
    if(cmp(v_hi.get(V(2)),V(0.1),0).truth()){
      continue;
    }
    if(lor(cmp(v_hi.get(V(2)),v_band_lo,0),[&](){return cmp(v_lo.get(V(2)),v_band_hi,4);}).truth()){
      continue;
    }
    if(v_is_bar.truth()){
      call(v_self.attr("bar_aabbs").attr("append"),{tup({call(v_lo.get(slice(V(),V(2),V())).attr("copy"),{},{}),call(v_hi.get(slice(V(),V(2),V())).attr("copy"),{},{})})},{});
      V _v12=unpack(call(v_self.attr("_tight_axis"),{v_lo.get(V(0)),v_hi.get(V(0)),v_self.attr("x0"),v_self.attr("nx")},{}),2);
      v_i0 = _v12.get(V(0));
      v_i1 = _v12.get(V(1));
      V _v13=unpack(call(v_self.attr("_tight_axis"),{v_lo.get(V(1)),v_hi.get(V(1)),v_self.attr("y0"),v_self.attr("ny")},{}),2);
      v_j0 = _v13.get(V(0));
      v_j1 = _v13.get(V(1));
    }else{
      v_i0 = call(global("max"),{V(0),call(global("int"),{call(global("np").attr("floor"),{bin(bin(v_lo.get(V(0)),v_self.attr("x0"),1),v_self.attr("res"),3)},{})},{})},{});
      v_i1 = call(global("min"),{bin(v_self.attr("nx"),V(1),1),call(global("int"),{call(global("np").attr("ceil"),{bin(bin(v_hi.get(V(0)),v_self.attr("x0"),1),v_self.attr("res"),3)},{})},{})},{});
      v_j0 = call(global("max"),{V(0),call(global("int"),{call(global("np").attr("floor"),{bin(bin(v_lo.get(V(1)),v_self.attr("y0"),1),v_self.attr("res"),3)},{})},{})},{});
      v_j1 = call(global("min"),{bin(v_self.attr("ny"),V(1),1),call(global("int"),{call(global("np").attr("ceil"),{bin(bin(v_hi.get(V(1)),v_self.attr("y0"),1),v_self.attr("res"),3)},{})},{})},{});
    }
    if(lor(cmp(v_i1,v_i0,0),[&](){return cmp(v_j1,v_j0,0);}).truth()){
      continue;
    }
    v_k0 = call(global("max"),{V(0),call(global("int"),{call(global("np").attr("floor"),{bin(bin(call(global("max"),{v_lo.get(V(2)),v_band_lo},{}),v_self.attr("z0"),1),v_self.attr("dz"),3)},{})},{})},{});
    v_k1 = call(global("min"),{bin(v_self.attr("nz"),V(1),1),call(global("int"),{call(global("np").attr("ceil"),{bin(bin(call(global("min"),{v_hi.get(V(2)),v_band_hi},{}),v_self.attr("z0"),1),v_self.attr("dz"),3)},{})},{})},{});
    v_self.attr("occupancy").set(tup({slice(v_k0,bin(v_k1,V(1),0),V()),slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}),V(true));
    v_self.attr("blocked_body").set(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}),V(true));
    v_provenance = (v_is_bar.truth()?v_self.attr("bar_body"):v_self.attr("nonbar_body"));
    v_provenance.set(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}),V(true));
  }
  return V();
}

static V SpatialMap__tight_axis(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"low","high","origin","count"});
  V v_count,v_first,v_high,v_last,v_low,v_origin;
  v_low=argsvalue(args,kwargs,0,"low",V(),true);
  v_high=argsvalue(args,kwargs,1,"high",V(),true);
  v_origin=argsvalue(args,kwargs,2,"origin",V(),true);
  v_count=argsvalue(args,kwargs,3,"count",V(),true);
  v_first = call(global("int"),{call(global("math").attr("ceil"),{bin(bin(bin(v_low,v_origin,1),v_self.attr("res"),3),V(1e-10),1)},{})},{});
  v_last = call(global("int"),{call(global("math").attr("floor"),{bin(bin(bin(v_high,v_origin,1),v_self.attr("res"),3),V(1e-10),0)},{})},{});
  if(cmp(v_first,v_last,4).truth()){
    V _v14=call(global("int"),{call(global("round"),{bin(bin(bin(bin(v_low,v_high,0),V(0.5),2),v_origin,1),v_self.attr("res"),3)},{})},{});
    v_first = _v14;
    v_last = _v14;
  }
  return tup({call(global("max"),{V(0),v_first},{}),call(global("min"),{bin(v_count,V(1),1),v_last},{})});
  return V();
}

static V SpatialMap__build_height(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"model","data"});
  V v_adr,v_count,v_data,v_faces,v_fadr,v_fnum,v_gid,v_gtype,v_hi,v_i0,v_i1,v_inside,v_j0,v_j1,v_lo,v_lx,v_ly,v_mat,v_model,v_mujoco,v_name,v_patch,v_pos,v_px,v_py,v_size,v_top,v_tri,v_verts,v_xs,v_ys;
  v_model=argsvalue(args,kwargs,0,"model",V(),true);
  v_data=argsvalue(args,kwargs,1,"data",V(),true);
  v_mujoco = v_self.attr("mujoco");
  v_xs = bin(v_self.attr("x0"),bin(v_self.attr("res"),call(global("np").attr("arange"),{v_self.attr("nx")},{}),2),0);
  v_ys = bin(v_self.attr("y0"),bin(v_self.attr("res"),call(global("np").attr("arange"),{v_self.attr("ny")},{}),2),0);
  for(auto _v15:call(global("range"),{v_model.attr("ngeom")},{}).p){
    v_gid = V(_v15);
    if(cmp(v_model.attr("geom_group").get(v_gid),V(0),3).truth()){
      continue;
    }
    v_name = lor(call(v_model.attr("geom"),{v_gid},{}).attr("name"),[&](){return V("");});
    if(V(!call(v_name.attr("startswith"),{global("WALKABLE_PREFIXES")},{}).truth()).truth()){
      continue;
    }
    v_gtype = v_model.attr("geom_type").get(v_gid);
    v_pos = v_data.attr("geom_xpos").get(v_gid);
    v_mat = call(v_data.attr("geom_xmat").get(v_gid).attr("reshape"),{V(3),V(3)},{});
    v_size = v_model.attr("geom_size").get(v_gid);
    if(cmp(v_gtype,v_mujoco.attr("mjtGeom").attr("mjGEOM_PLANE"),2).truth()){
      v_self.attr("height").set(slice(V(),V(),V()),call(global("max"),{call(global("float"),{v_pos.get(V(2))},{}),call(global("float"),{call(v_self.attr("height").attr("min"),{},{})},{})},{}));
      v_self.attr("cover").set(slice(V(),V(),V()),V(true));
      continue;
    }
    if(cmp(v_gtype,v_mujoco.attr("mjtGeom").attr("mjGEOM_BOX"),2).truth()){
      V _v16=unpack(call(global("_geom_aabb"),{v_model,v_data,v_gid},{}),2);
      v_lo = _v16.get(V(0));
      v_hi = _v16.get(V(1));
      v_i0 = call(global("max"),{V(0),call(global("int"),{call(global("np").attr("floor"),{bin(bin(v_lo.get(V(0)),v_self.attr("x0"),1),v_self.attr("res"),3)},{})},{})},{});
      v_i1 = call(global("min"),{bin(v_self.attr("nx"),V(1),1),call(global("int"),{call(global("np").attr("ceil"),{bin(bin(v_hi.get(V(0)),v_self.attr("x0"),1),v_self.attr("res"),3)},{})},{})},{});
      v_j0 = call(global("max"),{V(0),call(global("int"),{call(global("np").attr("floor"),{bin(bin(v_lo.get(V(1)),v_self.attr("y0"),1),v_self.attr("res"),3)},{})},{})},{});
      v_j1 = call(global("min"),{bin(v_self.attr("ny"),V(1),1),call(global("int"),{call(global("np").attr("ceil"),{bin(bin(v_hi.get(V(1)),v_self.attr("y0"),1),v_self.attr("res"),3)},{})},{})},{});
      if(lor(cmp(v_i1,v_i0,0),[&](){return cmp(v_j1,v_j0,0);}).truth()){
        continue;
      }
      v_px = bin(v_xs.get(slice(v_i0,bin(v_i1,V(1),0),V())).get(tup({slice(V(),V(),V()),V()})),v_pos.get(V(0)),1);
      v_py = bin(v_ys.get(slice(v_j0,bin(v_j1,V(1),0),V())).get(tup({V(),slice(V(),V(),V())})),v_pos.get(V(1)),1);
      v_lx = bin(bin(call(global("math").attr("cos"),{neg(call(global("math").attr("atan2"),{v_mat.get(tup({V(1),V(0)})),v_mat.get(tup({V(0),V(0)}))},{}))},{}),v_px,2),bin(call(global("math").attr("sin"),{neg(call(global("math").attr("atan2"),{v_mat.get(tup({V(1),V(0)})),v_mat.get(tup({V(0),V(0)}))},{}))},{}),v_py,2),1);
      v_ly = bin(bin(call(global("math").attr("sin"),{neg(call(global("math").attr("atan2"),{v_mat.get(tup({V(1),V(0)})),v_mat.get(tup({V(0),V(0)}))},{}))},{}),v_px,2),bin(call(global("math").attr("cos"),{neg(call(global("math").attr("atan2"),{v_mat.get(tup({V(1),V(0)})),v_mat.get(tup({V(0),V(0)}))},{}))},{}),v_py,2),0);
      v_inside = bin(cmp(call(global("np").attr("abs"),{v_lx},{}),v_size.get(V(0)),1),cmp(call(global("np").attr("abs"),{v_ly},{}),v_size.get(V(1)),1),7);
      v_top = call(global("float"),{bin(v_pos.get(V(2)),bin(call(global("np").attr("abs"),{v_mat.get(V(2))},{}),v_size,8),0)},{});
      v_patch = v_self.attr("height").get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}));
      v_patch.set(v_inside,call(global("np").attr("maximum"),{v_patch.get(v_inside),v_top},{}));
      v_self.attr("cover").set(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}),ibin(v_self.attr("cover").get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())})),v_inside,6));
      continue;
    }
    if(cmp(v_gtype,v_mujoco.attr("mjtGeom").attr("mjGEOM_MESH"),2).truth()){
      V _v17=unpack(call(global("_geom_aabb"),{v_model,v_data,v_gid},{}),2);
      v_lo = _v17.get(V(0));
      v_hi = _v17.get(V(1));
      if(land(cmp(bin(v_hi.get(V(2)),v_lo.get(V(2)),1),V(0.04),0),[&](){return cmp(bin(bin(v_hi.get(V(0)),v_lo.get(V(0)),1),bin(v_hi.get(V(1)),v_lo.get(V(1)),1),2),V(0.05),0);}).truth()){
        continue;
      }
      v_adr = v_model.attr("mesh_vertadr").get(v_model.attr("geom_dataid").get(v_gid));
      v_count = v_model.attr("mesh_vertnum").get(v_model.attr("geom_dataid").get(v_gid));
      v_verts = bin(bin(v_model.attr("mesh_vert").get(slice(v_adr,bin(v_adr,v_count,0),V())),v_mat.attr("T"),8),v_pos,0);
      v_fadr = v_model.attr("mesh_faceadr").get(v_model.attr("geom_dataid").get(v_gid));
      v_fnum = v_model.attr("mesh_facenum").get(v_model.attr("geom_dataid").get(v_gid));
      v_faces = v_model.attr("mesh_face").get(slice(v_fadr,bin(v_fadr,v_fnum,0),V()));
      for(auto _v18:v_faces.p){
        v_tri = V(_v18);
        call(v_self.attr("_raster_triangle"),{v_verts.get(v_tri.get(slice(V(),V(3),V()))),v_xs,v_ys},{});
      }
    }
  }
  return V();
}

static V SpatialMap__raster_triangle(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,3,{"tri","xs","ys"});
  V v_ax,v_ay,v_bx,v_by,v_cx,v_cy,v_den,v_i0,v_i1,v_inside,v_j0,v_j1,v_patch,v_px,v_py,v_tri,v_w0,v_w1,v_w2,v_xs,v_ys,v_z;
  v_tri=argsvalue(args,kwargs,0,"tri",V(),true);
  v_xs=argsvalue(args,kwargs,1,"xs",V(),true);
  v_ys=argsvalue(args,kwargs,2,"ys",V(),true);
  V _v19=unpack(tup({v_tri.get(tup({V(0),V(0)})),v_tri.get(tup({V(0),V(1)}))}),2);
  v_ax = _v19.get(V(0));
  v_ay = _v19.get(V(1));
  V _v20=unpack(tup({v_tri.get(tup({V(1),V(0)})),v_tri.get(tup({V(1),V(1)}))}),2);
  v_bx = _v20.get(V(0));
  v_by = _v20.get(V(1));
  V _v21=unpack(tup({v_tri.get(tup({V(2),V(0)})),v_tri.get(tup({V(2),V(1)}))}),2);
  v_cx = _v21.get(V(0));
  v_cy = _v21.get(V(1));
  v_den = bin(bin(bin(v_by,v_cy,1),bin(v_ax,v_cx,1),2),bin(bin(v_cx,v_bx,1),bin(v_ay,v_cy,1),2),0);
  if(cmp(call(global("abs"),{v_den},{}),V(1e-09),0).truth()){
    return V();
  }
  v_i0 = call(global("max"),{V(0),call(global("int"),{call(global("np").attr("floor"),{bin(bin(call(global("min"),{v_ax,v_bx,v_cx},{}),v_self.attr("x0"),1),v_self.attr("res"),3)},{})},{})},{});
  v_i1 = call(global("min"),{bin(v_self.attr("nx"),V(1),1),call(global("int"),{call(global("np").attr("ceil"),{bin(bin(call(global("max"),{v_ax,v_bx,v_cx},{}),v_self.attr("x0"),1),v_self.attr("res"),3)},{})},{})},{});
  v_j0 = call(global("max"),{V(0),call(global("int"),{call(global("np").attr("floor"),{bin(bin(call(global("min"),{v_ay,v_by,v_cy},{}),v_self.attr("y0"),1),v_self.attr("res"),3)},{})},{})},{});
  v_j1 = call(global("min"),{bin(v_self.attr("ny"),V(1),1),call(global("int"),{call(global("np").attr("ceil"),{bin(bin(call(global("max"),{v_ay,v_by,v_cy},{}),v_self.attr("y0"),1),v_self.attr("res"),3)},{})},{})},{});
  if(lor(cmp(v_i1,v_i0,0),[&](){return cmp(v_j1,v_j0,0);}).truth()){
    return V();
  }
  v_px = v_xs.get(slice(v_i0,bin(v_i1,V(1),0),V())).get(tup({slice(V(),V(),V()),V()}));
  v_py = v_ys.get(slice(v_j0,bin(v_j1,V(1),0),V())).get(tup({V(),slice(V(),V(),V())}));
  v_w0 = bin(bin(bin(bin(v_by,v_cy,1),bin(v_px,v_cx,1),2),bin(bin(v_cx,v_bx,1),bin(v_py,v_cy,1),2),0),v_den,3);
  v_w1 = bin(bin(bin(bin(v_cy,v_ay,1),bin(v_px,v_cx,1),2),bin(bin(v_ax,v_cx,1),bin(v_py,v_cy,1),2),0),v_den,3);
  v_w2 = bin(bin(V(1.0),v_w0,1),v_w1,1);
  v_inside = bin(bin(cmp(v_w0,neg(V(1e-06)),5),cmp(v_w1,neg(V(1e-06)),5),7),cmp(v_w2,neg(V(1e-06)),5),7);
  if(V(!call(v_inside.attr("any"),{},{}).truth()).truth()){
    return V();
  }
  v_z = bin(bin(bin(v_w0,v_tri.get(tup({V(0),V(2)})),2),bin(v_w1,v_tri.get(tup({V(1),V(2)})),2),0),bin(v_w2,v_tri.get(tup({V(2),V(2)})),2),0);
  v_patch = v_self.attr("height").get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}));
  v_patch.set(v_inside,call(global("np").attr("maximum"),{v_patch.get(v_inside),v_z.get(v_inside)},{}));
  v_self.attr("cover").set(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}),ibin(v_self.attr("cover").get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())})),v_inside,6));
  return V();
}

static V SpatialMap_to_cell(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"x","y"});
  V v_i,v_j,v_x,v_y;
  v_x=argsvalue(args,kwargs,0,"x",V(),true);
  v_y=argsvalue(args,kwargs,1,"y",V(),true);
  v_i = call(global("int"),{call(global("round"),{bin(bin(v_x,v_self.attr("x0"),1),v_self.attr("res"),3)},{})},{});
  v_j = call(global("int"),{call(global("round"),{bin(bin(v_y,v_self.attr("y0"),1),v_self.attr("res"),3)},{})},{});
  return tup({call(global("int"),{call(global("np").attr("clip"),{v_i,V(0),bin(v_self.attr("nx"),V(1),1)},{})},{}),call(global("int"),{call(global("np").attr("clip"),{v_j,V(0),bin(v_self.attr("ny"),V(1),1)},{})},{})});
  return V();
}

static V SpatialMap_to_world(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"i","j"});
  V v_i,v_j;
  v_i=argsvalue(args,kwargs,0,"i",V(),true);
  v_j=argsvalue(args,kwargs,1,"j",V(),true);
  return tup({bin(v_self.attr("x0"),bin(v_i,v_self.attr("res"),2),0),bin(v_self.attr("y0"),bin(v_j,v_self.attr("res"),2),0)});
  return V();
}

static V SpatialMap_height_at(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"i","j"});
  V v_i,v_j;
  v_i=argsvalue(args,kwargs,0,"i",V(),true);
  v_j=argsvalue(args,kwargs,1,"j",V(),true);
  return call(global("float"),{v_self.attr("height").get(tup({v_i,v_j}))},{});
  return V();
}

static V SpatialMap_slope_at(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"i","j"});
  V v_i,v_j;
  v_i=argsvalue(args,kwargs,0,"i",V(),true);
  v_j=argsvalue(args,kwargs,1,"j",V(),true);
  return call(global("float"),{v_self.attr("slope").get(tup({v_i,v_j}))},{});
  return V();
}

static V SpatialMap_snapshot(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,0,{});
  V v_i,v_j;
  return dict({{V("x0"),v_self.attr("x0")},{V("x1"),v_self.attr("x1")},{V("y0"),v_self.attr("y0")},{V("y1"),v_self.attr("y1")},{V("res"),v_self.attr("res")},{V("nx"),v_self.attr("nx")},{V("ny"),v_self.attr("ny")},{V("nz"),v_self.attr("nz")},{V("dz"),v_self.attr("dz")},{V("blocked"),([&]()->V{py::list _out;V v_i,v_j;for(auto _v22:callstar(global("zip"),{},call(global("np").attr("where"),{v_self.attr("blocked_body")},{}),{}).p){  V _v23=unpack(V(_v22),2);  v_i = _v23.get(V(0));  v_j = _v23.get(V(1));  _out.append(lst({call(global("int"),{v_i},{}),call(global("int"),{v_j},{})}).p);}return _out;}())}});
  return V();
}

struct ScanPlanner {};
static V ScanPlanner___init__(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,3,{"model","data","resolution"});
  V v_c,v_data,v_di,v_dj,v_dx,v_dy,v_flat,v_k,v_local,v_model,v_resolution,v_s,v_yaw;
  v_model=argsvalue(args,kwargs,0,"model",V(),true);
  v_data=argsvalue(args,kwargs,1,"data",V(),true);
  v_resolution=argsvalue(args,kwargs,2,"resolution",V(0.1),false);
  v_self.attrset("map",call(global("SpatialMap"),{v_model,v_data,v_resolution},{}));
  v_self.attrset("body",call(global("TwinCylinder"),{},{{"radius",V(0.235)},{"offset",V(0.15)}}));
  v_local = call(v_self.attr("body").attr("samples"),{},{});
  v_self.attrset("_local",v_local);
  v_self.attrset("_di",lst({}));
  v_self.attrset("_dj",lst({}));
  v_self.attrset("_span",lst({}));
  for(auto _v24:call(global("range"),{global("HEADINGS")},{}).p){
    v_k = V(_v24);
    v_yaw = bin(bin(bin(V(2.0),global("math").attr("pi"),2),v_k,2),global("HEADINGS"),3);
    V _v25=unpack(tup({call(global("math").attr("cos"),{v_yaw},{}),call(global("math").attr("sin"),{v_yaw},{})}),2);
    v_c = _v25.get(V(0));
    v_s = _v25.get(V(1));
    v_dx = bin(bin(v_local.get(tup({slice(V(),V(),V()),V(0)})),v_c,2),bin(v_local.get(tup({slice(V(),V(),V()),V(1)})),v_s,2),1);
    v_dy = bin(bin(v_local.get(tup({slice(V(),V(),V()),V(0)})),v_s,2),bin(v_local.get(tup({slice(V(),V(),V()),V(1)})),v_c,2),0);
    v_di = call(call(global("np").attr("round"),{bin(v_dx,v_self.attr("map").attr("res"),3)},{}).attr("astype"),{global("np").attr("int32")},{});
    v_dj = call(call(global("np").attr("round"),{bin(v_dy,v_self.attr("map").attr("res"),3)},{}).attr("astype"),{global("np").attr("int32")},{});
    v_flat = call(global("np").attr("unique"),{call(global("np").attr("stack"),{lst({v_di,v_dj})},{{"axis",V(1)}})},{{"axis",V(0)}});
    call(v_self.attr("_di").attr("append"),{v_flat.get(tup({slice(V(),V(),V()),V(0)}))},{});
    call(v_self.attr("_dj").attr("append"),{v_flat.get(tup({slice(V(),V(),V()),V(1)}))},{});
    call(v_self.attr("_span").attr("append"),{tup({call(global("int"),{call(v_flat.get(tup({slice(V(),V(),V()),V(0)})).attr("min"),{},{})},{}),call(global("int"),{call(v_flat.get(tup({slice(V(),V(),V()),V(0)})).attr("max"),{},{})},{}),call(global("int"),{call(v_flat.get(tup({slice(V(),V(),V()),V(1)})).attr("min"),{},{})},{}),call(global("int"),{call(v_flat.get(tup({slice(V(),V(),V()),V(1)})).attr("max"),{},{})},{})})},{});
  }
  v_self.attrset("_mask",([&]()->V{py::list _out;V v_k;for(auto _v26:call(global("range"),{global("HEADINGS")},{}).p){  v_k = V(_v26);  _out.append(call(v_self.attr("_footprint_kernel"),{v_k},{}).p);}return _out;}()));
  v_self.attrset("nx",v_self.attr("map").attr("nx"));
  v_self.attrset("ny",v_self.attr("map").attr("ny"));
  v_self.attrset("_bar_heads",call(v_self.attr("_bar_heading_grids"),{},{}));
  v_self.attrset("stats",dict({{V("plans"),V(0)},{V("failures"),V(0)},{V("expanded"),V(0)},{V("last_expanded"),V(0)},{V("last_ms"),V(0.0)},{V("footprint_queries"),V(0)},{V("replans"),V(0)},{V("local_checks"),V(0)},{V("local_blocked"),V(0)},{V("dead_ends"),V(0)}}));
  return V();
}

static V ScanPlanner__footprint_kernel(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"k"});
  V v_centres,v_cx,v_cy,v_di,v_gx,v_gy,v_k,v_mask,v_offset,v_r,v_radius,v_reach,v_res,v_yaw;
  v_k=argsvalue(args,kwargs,0,"k",V(),true);
  v_radius = v_self.attr("body").attr("radius");
  v_offset = v_self.attr("body").attr("offset");
  v_res = v_self.attr("map").attr("res");
  v_reach = bin(v_offset,v_radius,0);
  v_r = bin(call(global("int"),{call(global("math").attr("ceil"),{bin(v_reach,v_res,3)},{})},{}),V(1),0);
  v_yaw = bin(bin(bin(V(2.0),global("math").attr("pi"),2),v_k,2),global("HEADINGS"),3);
  v_centres = tup({tup({bin(v_offset,call(global("math").attr("cos"),{v_yaw},{}),2),bin(v_offset,call(global("math").attr("sin"),{v_yaw},{}),2)}),tup({bin(neg(v_offset),call(global("math").attr("cos"),{v_yaw},{}),2),bin(neg(v_offset),call(global("math").attr("sin"),{v_yaw},{}),2)})});
  v_di = call(global("np").attr("arange"),{neg(v_r),bin(v_r,V(1),0)},{});
  V _v27=unpack(call(global("np").attr("meshgrid"),{v_di,v_di},{{"indexing",V("ij")}}),2);
  v_gx = _v27.get(V(0));
  v_gy = _v27.get(V(1));
  v_mask = call(global("np").attr("zeros"),{tup({bin(bin(V(2),v_r,2),V(1),0),bin(bin(V(2),v_r,2),V(1),0)})},{{"dtype",global("bool")}});
  for(auto _v28:v_centres.p){
    V _v29=unpack(V(_v28),2);
    v_cx = _v29.get(V(0));
    v_cy = _v29.get(V(1));
    v_mask = ibin(v_mask,cmp(call(global("np").attr("hypot"),{bin(bin(v_gx,v_res,2),v_cx,1),bin(bin(v_gy,v_res,2),v_cy,1)},{}),bin(v_radius,bin(V(0.4),v_res,2),0),1),6);
  }
  return v_mask;
  return V();
}

static V ScanPlanner__heading_grids(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"base","scale"});
  V v_base,v_grid,v_grids,v_k,v_kernel,v_margin,v_scale;
  v_base=argsvalue(args,kwargs,0,"base",V(),true);
  v_scale=argsvalue(args,kwargs,1,"scale",V(1.0),false);
  v_margin = bin(call(global("int"),{call(global("math").attr("ceil"),{bin(bin(bin(v_self.attr("body").attr("offset"),v_scale,2),bin(v_self.attr("body").attr("radius"),v_scale,2),0),v_self.attr("map").attr("res"),3)},{})},{}),V(1),0);
  v_grids = lst({});
  for(auto _v30:call(global("range"),{global("HEADINGS")},{}).p){
    v_k = V(_v30);
    v_kernel = (cmp(v_scale,V(1.0),2).truth()?v_self.attr("_mask").get(v_k):call(v_self.attr("_footprint_kernel"),{v_k},{}));
    v_grid = bin(call(global("binary_dilation"),{v_base},{{"structure",v_kernel}}),v_self.attr("_bar_heads").get(v_k),6);
    v_grid.set(tup({slice(V(),v_margin,V()),slice(V(),V(),V())}),V(true));
    v_grid.set(tup({slice(neg(v_margin),V(),V()),slice(V(),V(),V())}),V(true));
    v_grid.set(tup({slice(V(),V(),V()),slice(V(),v_margin,V())}),V(true));
    v_grid.set(tup({slice(V(),V(),V()),slice(neg(v_margin),V(),V())}),V(true));
    call(v_grids.attr("append"),{v_grid},{});
  }
  return v_grids;
  return V();
}

static V ScanPlanner__footprint_free(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"i","j","k","grid"});
  V v_grid,v_i,v_i0,v_i1,v_j,v_j0,v_j1,v_k;
  v_i=argsvalue(args,kwargs,0,"i",V(),true);
  v_j=argsvalue(args,kwargs,1,"j",V(),true);
  v_k=argsvalue(args,kwargs,2,"k",V(),true);
  v_grid=argsvalue(args,kwargs,3,"grid",V(),true);
  V _v31=unpack(v_self.attr("_span").get(v_k),4);
  v_i0 = _v31.get(V(0));
  v_i1 = _v31.get(V(1));
  v_j0 = _v31.get(V(2));
  v_j1 = _v31.get(V(3));
  if(lor(cmp(bin(v_i,v_i0,0),V(0),0),[&](){return lor(cmp(bin(v_i,v_i1,0),v_self.attr("nx"),5),[&](){return lor(cmp(bin(v_j,v_j0,0),V(0),0),[&](){return cmp(bin(v_j,v_j1,0),v_self.attr("ny"),5);});});}).truth()){
    return V(false);
  }
  v_self.attr("stats").set(V("footprint_queries"),ibin(v_self.attr("stats").get(V("footprint_queries")),V(1),0));
  return V(!call(v_grid.get(tup({bin(v_i,v_self.attr("_di").get(v_k),0),bin(v_j,v_self.attr("_dj").get(v_k),0)})).attr("any"),{},{}).truth());
  return V();
}

static V ScanPlanner__clear_disk(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,3,{"grid","cell","radius"});
  V v_cell,v_ci,v_cj,v_grid,v_i0,v_i1,v_ii,v_j0,v_j1,v_jj,v_radius;
  v_grid=argsvalue(args,kwargs,0,"grid",V(),true);
  v_cell=argsvalue(args,kwargs,1,"cell",V(),true);
  v_radius=argsvalue(args,kwargs,2,"radius",V(),true);
  V _v32=unpack(v_cell,2);
  v_ci = _v32.get(V(0));
  v_cj = _v32.get(V(1));
  V _v33=unpack(tup({call(global("max"),{V(0),bin(v_ci,v_radius,1)},{}),call(global("min"),{bin(v_self.attr("nx"),V(1),1),bin(v_ci,v_radius,0)},{})}),2);
  v_i0 = _v33.get(V(0));
  v_i1 = _v33.get(V(1));
  V _v34=unpack(tup({call(global("max"),{V(0),bin(v_cj,v_radius,1)},{}),call(global("min"),{bin(v_self.attr("ny"),V(1),1),bin(v_cj,v_radius,0)},{})}),2);
  v_j0 = _v34.get(V(0));
  v_j1 = _v34.get(V(1));
  V _v35=unpack(global("np").attr("mgrid").get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())})),2);
  v_ii = _v35.get(V(0));
  v_jj = _v35.get(V(1));
  v_grid.set(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}),ibin(v_grid.get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())})),cmp(bin(bin(bin(v_ii,v_ci,1),V(2),5),bin(bin(v_jj,v_cj,1),V(2),5),0),bin(v_radius,v_radius,2),4),7));
  return V();
}

static V ScanPlanner__nearest_free(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,3,{"cell","grid","cargo"});
  V v_blocked,v_cargo,v_cell,v_ci,v_cj,v_di,v_dj,v_grid,v_i,v_j,v_radius;
  v_cell=argsvalue(args,kwargs,0,"cell",V(),true);
  v_grid=argsvalue(args,kwargs,1,"grid",V(),true);
  v_cargo=argsvalue(args,kwargs,2,"cargo",V(),false);
  V _v36=unpack(v_cell,2);
  v_ci = _v36.get(V(0));
  v_cj = _v36.get(V(1));
  v_blocked = (cmp(v_cargo,V(),6).truth()?v_grid:bin(v_grid,v_cargo,6));
  if(V(!v_blocked.get(tup({v_ci,v_cj})).truth()).truth()){
    return v_cell;
  }
  for(auto _v37:call(global("range"),{V(1),V(24)},{}).p){
    v_radius = V(_v37);
    for(auto _v38:call(global("range"),{neg(v_radius),bin(v_radius,V(1),0)},{}).p){
      v_di = V(_v38);
      for(auto _v39:tup({neg(v_radius),v_radius}).p){
        v_dj = V(_v39);
        for(auto _v40:tup({tup({bin(v_ci,v_di,0),bin(v_cj,v_dj,0)}),tup({bin(v_ci,v_dj,0),bin(v_cj,v_di,0)})}).p){
          V _v41=unpack(V(_v40),2);
          v_i = _v41.get(V(0));
          v_j = _v41.get(V(1));
          if(land(V(cmp(V(0),v_i,1).truth() && cmp(v_i,v_self.attr("nx"),0).truth()),[&](){return land(V(cmp(V(0),v_j,1).truth() && cmp(v_j,v_self.attr("ny"),0).truth()),[&](){return V(!v_blocked.get(tup({v_i,v_j})).truth());});}).truth()){
            return tup({v_i,v_j});
          }
        }
      }
    }
  }
  return v_cell;
  return V();
}

static V ScanPlanner__disk_mask(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"grid","x","y","radius"});
  V v_ci,v_cj,v_grid,v_i0,v_i1,v_ii,v_j0,v_j1,v_jj,v_mask,v_r,v_radius,v_x,v_y;
  v_grid=argsvalue(args,kwargs,0,"grid",V(),true);
  v_x=argsvalue(args,kwargs,1,"x",V(),true);
  v_y=argsvalue(args,kwargs,2,"y",V(),true);
  v_radius=argsvalue(args,kwargs,3,"radius",V(),true);
  V _v42=unpack(call(v_self.attr("map").attr("to_cell"),{v_x,v_y},{}),2);
  v_ci = _v42.get(V(0));
  v_cj = _v42.get(V(1));
  v_r = call(global("max"),{V(1),call(global("int"),{call(global("math").attr("ceil"),{bin(v_radius,v_self.attr("map").attr("res"),3)},{})},{})},{});
  V _v43=unpack(tup({call(global("max"),{V(0),bin(v_ci,v_r,1)},{}),call(global("min"),{bin(v_self.attr("nx"),V(1),1),bin(v_ci,v_r,0)},{})}),2);
  v_i0 = _v43.get(V(0));
  v_i1 = _v43.get(V(1));
  V _v44=unpack(tup({call(global("max"),{V(0),bin(v_cj,v_r,1)},{}),call(global("min"),{bin(v_self.attr("ny"),V(1),1),bin(v_cj,v_r,0)},{})}),2);
  v_j0 = _v44.get(V(0));
  v_j1 = _v44.get(V(1));
  V _v45=unpack(global("np").attr("mgrid").get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())})),2);
  v_ii = _v45.get(V(0));
  v_jj = _v45.get(V(1));
  v_mask = cmp(bin(bin(bin(v_ii,v_ci,1),V(2),5),bin(bin(v_jj,v_cj,1),V(2),5),0),bin(v_r,v_r,2),1);
  v_grid.set(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())}),ibin(v_grid.get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())})),v_mask,6));
  return V();
}

static V ScanPlanner__inflate(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"grid","iterations"});
  V v__,v_grid,v_iterations,v_out,v_src;
  v_grid=argsvalue(args,kwargs,0,"grid",V(),true);
  v_iterations=argsvalue(args,kwargs,1,"iterations",V(),true);
  if(cmp(v_iterations,V(0),1).truth()){
    return v_grid;
  }
  try{
    return call(global("binary_dilation"),{v_grid},{{"structure",call(global("np").attr("ones"),{tup({V(3),V(3)})},{{"dtype",global("bool")}})},{"iterations",call(global("int"),{v_iterations},{})}});
  }catch(const py::error_already_set&){
    v_out = call(v_grid.attr("copy"),{},{});
    for(auto _v46:call(global("range"),{v_iterations},{}).p){
      v__ = V(_v46);
      v_src = call(v_out.attr("copy"),{},{});
      v_out.set(tup({slice(V(1),V(),V()),slice(V(),V(),V())}),ibin(v_out.get(tup({slice(V(1),V(),V()),slice(V(),V(),V())})),v_src.get(tup({slice(V(),neg(V(1)),V()),slice(V(),V(),V())})),6));
      v_out.set(tup({slice(V(),neg(V(1)),V()),slice(V(),V(),V())}),ibin(v_out.get(tup({slice(V(),neg(V(1)),V()),slice(V(),V(),V())})),v_src.get(tup({slice(V(1),V(),V()),slice(V(),V(),V())})),6));
      v_out.set(tup({slice(V(),V(),V()),slice(V(1),V(),V())}),ibin(v_out.get(tup({slice(V(),V(),V()),slice(V(1),V(),V())})),v_src.get(tup({slice(V(),V(),V()),slice(V(),neg(V(1)),V())})),6));
      v_out.set(tup({slice(V(),V(),V()),slice(V(),neg(V(1)),V())}),ibin(v_out.get(tup({slice(V(),V(),V()),slice(V(),neg(V(1)),V())})),v_src.get(tup({slice(V(),V(),V()),slice(V(1),V(),V())})),6));
      v_out.set(tup({slice(V(1),V(),V()),slice(V(1),V(),V())}),ibin(v_out.get(tup({slice(V(1),V(),V()),slice(V(1),V(),V())})),v_src.get(tup({slice(V(),neg(V(1)),V()),slice(V(),neg(V(1)),V())})),6));
      v_out.set(tup({slice(V(),neg(V(1)),V()),slice(V(),neg(V(1)),V())}),ibin(v_out.get(tup({slice(V(),neg(V(1)),V()),slice(V(),neg(V(1)),V())})),v_src.get(tup({slice(V(1),V(),V()),slice(V(1),V(),V())})),6));
      v_out.set(tup({slice(V(1),V(),V()),slice(V(),neg(V(1)),V())}),ibin(v_out.get(tup({slice(V(1),V(),V()),slice(V(),neg(V(1)),V())})),v_src.get(tup({slice(V(),neg(V(1)),V()),slice(V(1),V(),V())})),6));
      v_out.set(tup({slice(V(),neg(V(1)),V()),slice(V(1),V(),V())}),ibin(v_out.get(tup({slice(V(),neg(V(1)),V()),slice(V(1),V(),V())})),v_src.get(tup({slice(V(1),V(),V()),slice(V(),neg(V(1)),V())})),6));
    }
    return v_out;
  }
  return V();
}

static V ScanPlanner__bar_heading_grids(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,0,{});
  V v_blocked,v_cx,v_cy,v_dx,v_dy,v_grids,v_hi,v_k,v_lo,v_sign,v_xs,v_yaw,v_ys;
  v_xs = bin(v_self.attr("map").attr("x0"),bin(v_self.attr("map").attr("res"),call(global("np").attr("arange"),{v_self.attr("nx")},{}).get(tup({slice(V(),V(),V()),V()})),2),0);
  v_ys = bin(v_self.attr("map").attr("y0"),bin(v_self.attr("map").attr("res"),call(global("np").attr("arange"),{v_self.attr("ny")},{}).get(tup({V(),slice(V(),V(),V())})),2),0);
  v_grids = lst({});
  for(auto _v47:call(global("range"),{global("HEADINGS")},{}).p){
    v_k = V(_v47);
    v_yaw = bin(bin(bin(v_k,V(2.0),2),global("math").attr("pi"),2),global("HEADINGS"),3);
    v_blocked = call(global("np").attr("zeros"),{tup({v_self.attr("nx"),v_self.attr("ny")})},{{"dtype",global("bool")}});
    for(auto _v48:tup({neg(V(1)),V(1)}).p){
      v_sign = V(_v48);
      v_cx = bin(v_xs,bin(bin(v_sign,v_self.attr("body").attr("offset"),2),call(global("math").attr("cos"),{v_yaw},{}),2),0);
      v_cy = bin(v_ys,bin(bin(v_sign,v_self.attr("body").attr("offset"),2),call(global("math").attr("sin"),{v_yaw},{}),2),0);
      for(auto _v49:v_self.attr("map").attr("bar_aabbs").p){
        V _v50=unpack(V(_v49),2);
        v_lo = _v50.get(V(0));
        v_hi = _v50.get(V(1));
        v_dx = call(global("np").attr("maximum"),{call(global("np").attr("maximum"),{bin(v_lo.get(V(0)),v_cx,1),bin(v_cx,v_hi.get(V(0)),1)},{}),V(0.0)},{});
        v_dy = call(global("np").attr("maximum"),{call(global("np").attr("maximum"),{bin(v_lo.get(V(1)),v_cy,1),bin(v_cy,v_hi.get(V(1)),1)},{}),V(0.0)},{});
        v_blocked = ibin(v_blocked,cmp(bin(bin(v_dx,v_dx,2),bin(v_dy,v_dy,2),0),bin(v_self.attr("body").attr("radius"),V(2),5),1),6);
      }
    }
    call(v_grids.attr("append"),{v_blocked},{});
  }
  return v_grids;
  return V();
}

static V ScanPlanner_bar_free_pose(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,3,{"x","y","yaw"});
  V v_cx,v_cy,v_dx,v_dy,v_hi,v_lo,v_sign,v_x,v_y,v_yaw;
  v_x=argsvalue(args,kwargs,0,"x",V(),true);
  v_y=argsvalue(args,kwargs,1,"y",V(),true);
  v_yaw=argsvalue(args,kwargs,2,"yaw",V(),true);
  for(auto _v51:tup({neg(V(1)),V(1)}).p){
    v_sign = V(_v51);
    v_cx = bin(v_x,bin(bin(v_sign,v_self.attr("body").attr("offset"),2),call(global("math").attr("cos"),{v_yaw},{}),2),0);
    v_cy = bin(v_y,bin(bin(v_sign,v_self.attr("body").attr("offset"),2),call(global("math").attr("sin"),{v_yaw},{}),2),0);
    for(auto _v52:v_self.attr("map").attr("bar_aabbs").p){
      V _v53=unpack(V(_v52),2);
      v_lo = _v53.get(V(0));
      v_hi = _v53.get(V(1));
      v_dx = call(global("max"),{bin(v_lo.get(V(0)),v_cx,1),V(0.0),bin(v_cx,v_hi.get(V(0)),1)},{});
      v_dy = call(global("max"),{bin(v_lo.get(V(1)),v_cy,1),V(0.0),bin(v_cy,v_hi.get(V(1)),1)},{});
      if(cmp(bin(bin(v_dx,v_dx,2),bin(v_dy,v_dy,2),0),bin(v_self.attr("body").attr("radius"),V(2),5),1).truth()){
        return V(false);
      }
    }
  }
  return V(true);
  return V();
}

static V ScanPlanner__segment_box_distance2(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,4,{"a","b","lo","hi"});
  V v_a,v_b,v_delta,v_denom,v_distance,v_dx,v_dy,v_far,v_hi,v_high,v_i,v_lo,v_low,v_near,v_point,v_pos,v_t,v_t0,v_t1,v_x,v_y;
  v_a=argsvalue(args,kwargs,0,"a",V(),true);
  v_b=argsvalue(args,kwargs,1,"b",V(),true);
  v_lo=argsvalue(args,kwargs,2,"lo",V(),true);
  v_hi=argsvalue(args,kwargs,3,"hi",V(),true);
  V _v54=unpack(tup({bin(v_b.get(V(0)),v_a.get(V(0)),1),bin(v_b.get(V(1)),v_a.get(V(1)),1)}),2);
  v_dx = _v54.get(V(0));
  v_dy = _v54.get(V(1));
  V _v55=unpack(tup({V(0.0),V(1.0)}),2);
  v_t0 = _v55.get(V(0));
  v_t1 = _v55.get(V(1));
  for(auto _v56:tup({tup({v_a.get(V(0)),v_dx,v_lo.get(V(0)),v_hi.get(V(0))}),tup({v_a.get(V(1)),v_dy,v_lo.get(V(1)),v_hi.get(V(1))})}).p){
    V _v57=unpack(V(_v56),4);
    v_pos = _v57.get(V(0));
    v_delta = _v57.get(V(1));
    v_low = _v57.get(V(2));
    v_high = _v57.get(V(3));
    if(cmp(call(global("abs"),{v_delta},{}),V(1e-12),0).truth()){
      if(lor(cmp(v_pos,v_low,0),[&](){return cmp(v_pos,v_high,4);}).truth()){
        V _v58=unpack(tup({V(1.0),V(0.0)}),2);
        v_t0 = _v58.get(V(0));
        v_t1 = _v58.get(V(1));
        break;
      }
    }else{
      V _v59=unpack(call(global("sorted"),{tup({bin(bin(v_low,v_pos,1),v_delta,3),bin(bin(v_high,v_pos,1),v_delta,3)})},{}),2);
      v_near = _v59.get(V(0));
      v_far = _v59.get(V(1));
      v_t0 = call(global("max"),{v_t0,v_near},{});
      v_t1 = call(global("min"),{v_t1,v_far},{});
    }
  }
  if(cmp(v_t0,v_t1,1).truth()){
    return V(0.0);
  }
  v_distance = call(global("min"),{([&]()->V{py::list _out;V v_point;for(auto _v60:tup({v_a,v_b}).p){  v_point = V(_v60);  _out.append(call(global("sum"),{([&]()->V{py::list _out;V v_i;for(auto _v61:tup({V(0),V(1)}).p){  v_i = V(_v61);  _out.append(bin(call(global("max"),{bin(v_lo.get(v_i),v_point.get(v_i),1),V(0.0),bin(v_point.get(v_i),v_hi.get(v_i),1)},{}),V(2),5).p);}return _out;}())},{}).p);}return _out;}())},{});
  v_denom = bin(bin(v_dx,v_dx,2),bin(v_dy,v_dy,2),0);
  for(auto _v62:tup({v_lo.get(V(0)),v_hi.get(V(0))}).p){
    v_x = V(_v62);
    for(auto _v63:tup({v_lo.get(V(1)),v_hi.get(V(1))}).p){
      v_y = V(_v63);
      v_t = (cmp(v_denom,V(1e-16),0).truth()?V(0.0):call(global("max"),{V(0.0),call(global("min"),{V(1.0),bin(bin(bin(bin(v_x,v_a.get(V(0)),1),v_dx,2),bin(bin(v_y,v_a.get(V(1)),1),v_dy,2),0),v_denom,3)},{})},{}));
      v_distance = call(global("min"),{v_distance,bin(bin(bin(bin(v_x,v_a.get(V(0)),1),bin(v_t,v_dx,2),1),V(2),5),bin(bin(bin(v_y,v_a.get(V(1)),1),bin(v_t,v_dy,2),1),V(2),5),0)},{});
    }
  }
  return v_distance;
  return V();
}

static V ScanPlanner__bar_segment_free(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"a","b"});
  V v_a,v_b,v_first,v_hi,v_last,v_lo,v_ox,v_oy,v_r,v_sign,v_yaw;
  v_a=argsvalue(args,kwargs,0,"a",V(),true);
  v_b=argsvalue(args,kwargs,1,"b",V(),true);
  v_yaw = call(global("math").attr("atan2"),{bin(v_b.get(V(1)),v_a.get(V(1)),1),bin(v_b.get(V(0)),v_a.get(V(0)),1)},{});
  v_r = v_self.attr("body").attr("radius");
  for(auto _v64:tup({neg(V(1)),V(1)}).p){
    v_sign = V(_v64);
    v_ox = bin(bin(v_sign,v_self.attr("body").attr("offset"),2),call(global("math").attr("cos"),{v_yaw},{}),2);
    v_oy = bin(bin(v_sign,v_self.attr("body").attr("offset"),2),call(global("math").attr("sin"),{v_yaw},{}),2);
    v_first = tup({bin(v_a.get(V(0)),v_ox,0),bin(v_a.get(V(1)),v_oy,0)});
    v_last = tup({bin(v_b.get(V(0)),v_ox,0),bin(v_b.get(V(1)),v_oy,0)});
    for(auto _v65:v_self.attr("map").attr("bar_aabbs").p){
      V _v66=unpack(V(_v65),2);
      v_lo = _v66.get(V(0));
      v_hi = _v66.get(V(1));
      if(lor(cmp(bin(call(global("max"),{v_first.get(V(0)),v_last.get(V(0))},{}),v_r,0),v_lo.get(V(0)),0),[&](){return lor(cmp(bin(call(global("min"),{v_first.get(V(0)),v_last.get(V(0))},{}),v_r,1),v_hi.get(V(0)),4),[&](){return lor(cmp(bin(call(global("max"),{v_first.get(V(1)),v_last.get(V(1))},{}),v_r,0),v_lo.get(V(1)),0),[&](){return cmp(bin(call(global("min"),{v_first.get(V(1)),v_last.get(V(1))},{}),v_r,1),v_hi.get(V(1)),4);});});}).truth()){
        continue;
      }
      if(cmp(call(v_self.attr("_segment_box_distance2"),{v_first,v_last,v_lo,v_hi},{}),bin(v_r,v_r,2),1).truth()){
        return V(false);
      }
    }
  }
  return V(true);
  return V();
}

static V ScanPlanner_free_pose(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,5,{"x","y","yaw","grid","cargo"});
  V v_c,v_cargo,v_ci,v_cj,v_grid,v_ii,v_jj,v_px,v_py,v_s,v_x,v_y,v_yaw;
  v_x=argsvalue(args,kwargs,0,"x",V(),true);
  v_y=argsvalue(args,kwargs,1,"y",V(),true);
  v_yaw=argsvalue(args,kwargs,2,"yaw",V(),true);
  v_grid=argsvalue(args,kwargs,3,"grid",V(),false);
  v_cargo=argsvalue(args,kwargs,4,"cargo",V(),false);
  if(V(!call(v_self.attr("bar_free_pose"),{v_x,v_y,v_yaw},{}).truth()).truth()){
    return V(false);
  }
  v_grid = (cmp(v_grid,V(),6).truth()?v_self.attr("map").attr("nonbar_body"):v_grid);
  V _v67=unpack(tup({call(global("math").attr("cos"),{v_yaw},{}),call(global("math").attr("sin"),{v_yaw},{})}),2);
  v_c = _v67.get(V(0));
  v_s = _v67.get(V(1));
  v_px = bin(bin(v_x,bin(v_self.attr("_local").get(tup({slice(V(),V(),V()),V(0)})),v_c,2),0),bin(v_self.attr("_local").get(tup({slice(V(),V(),V()),V(1)})),v_s,2),1);
  v_py = bin(bin(v_y,bin(v_self.attr("_local").get(tup({slice(V(),V(),V()),V(0)})),v_s,2),0),bin(v_self.attr("_local").get(tup({slice(V(),V(),V()),V(1)})),v_c,2),0);
  v_ii = call(call(global("np").attr("round"),{bin(bin(v_px,v_self.attr("map").attr("x0"),1),v_self.attr("map").attr("res"),3)},{}).attr("astype"),{global("np").attr("int32")},{});
  v_jj = call(call(global("np").attr("round"),{bin(bin(v_py,v_self.attr("map").attr("y0"),1),v_self.attr("map").attr("res"),3)},{}).attr("astype"),{global("np").attr("int32")},{});
  if(lor(call(cmp(v_ii,V(0),0).attr("any"),{},{}),[&](){return lor(call(cmp(v_jj,V(0),0).attr("any"),{},{}),[&](){return lor(call(cmp(v_ii,v_self.attr("nx"),5).attr("any"),{},{}),[&](){return call(cmp(v_jj,v_self.attr("ny"),5).attr("any"),{},{});});});}).truth()){
    return V(false);
  }
  if(call(v_grid.get(tup({v_ii,v_jj})).attr("any"),{},{}).truth()){
    return V(false);
  }
  if(cmp(v_cargo,V(),7).truth()){
    V _v68=unpack(call(v_self.attr("map").attr("to_cell"),{v_x,v_y},{}),2);
    v_ci = _v68.get(V(0));
    v_cj = _v68.get(V(1));
    if(v_cargo.get(tup({v_ci,v_cj})).truth()){
      return V(false);
    }
  }
  v_self.attr("stats").set(V("local_checks"),ibin(v_self.attr("stats").get(V("local_checks")),V(1),0));
  return V(true);
  return V();
}

static V ScanPlanner__segment_free(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,5,{"a","b","grid","cargo","step"});
  V v_a,v_b,v_cargo,v_dist,v_grid,v_k,v_n,v_step,v_t,v_yaw;
  v_a=argsvalue(args,kwargs,0,"a",V(),true);
  v_b=argsvalue(args,kwargs,1,"b",V(),true);
  v_grid=argsvalue(args,kwargs,2,"grid",V(),true);
  v_cargo=argsvalue(args,kwargs,3,"cargo",V(),false);
  v_step=argsvalue(args,kwargs,4,"step",V(),false);
  if(V(!call(v_self.attr("_bar_segment_free"),{v_a,v_b},{}).truth()).truth()){
    return V(false);
  }
  v_dist = call(global("math").attr("hypot"),{bin(v_b.get(V(0)),v_a.get(V(0)),1),bin(v_b.get(V(1)),v_a.get(V(1)),1)},{});
  if(cmp(v_dist,V(1e-06),0).truth()){
    return call(v_self.attr("free_pose"),{v_a.get(V(0)),v_a.get(V(1)),V(0.0),v_grid,v_cargo},{});
  }
  v_yaw = call(global("math").attr("atan2"),{bin(v_b.get(V(1)),v_a.get(V(1)),1),bin(v_b.get(V(0)),v_a.get(V(0)),1)},{});
  v_step = lor(v_step,[&](){return bin(v_self.attr("map").attr("res"),V(0.8),2);});
  v_n = call(global("max"),{V(2),call(global("int"),{call(global("math").attr("ceil"),{bin(v_dist,v_step,3)},{})},{})},{});
  for(auto _v69:call(global("range"),{bin(v_n,V(1),0)},{}).p){
    v_k = V(_v69);
    v_t = bin(v_k,v_n,3);
    if(V(!call(v_self.attr("free_pose"),{bin(v_a.get(V(0)),bin(bin(v_b.get(V(0)),v_a.get(V(0)),1),v_t,2),0),bin(v_a.get(V(1)),bin(bin(v_b.get(V(1)),v_a.get(V(1)),1),v_t,2),0),v_yaw,v_grid,v_cargo},{}).truth()).truth()){
      return V(false);
    }
  }
  return V(true);
  return V();
}

static V ScanPlanner_smooth(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"points","grid","cargo","max_skip"});
  V v_cargo,v_grid,v_i,v_j,v_max_skip,v_out,v_points;
  v_points=argsvalue(args,kwargs,0,"points",V(),true);
  v_grid=argsvalue(args,kwargs,1,"grid",V(),true);
  v_cargo=argsvalue(args,kwargs,2,"cargo",V(),false);
  v_max_skip=argsvalue(args,kwargs,3,"max_skip",V(14),false);
  if(cmp(call(global("len"),{v_points},{}),V(2),1).truth()){
    return v_points;
  }
  v_out = lst({v_points.get(V(0))});
  v_i = V(0);
  while(cmp(v_i,bin(call(global("len"),{v_points},{}),V(1),1),0).truth()){
    v_j = call(global("min"),{bin(call(global("len"),{v_points},{}),V(1),1),bin(v_i,v_max_skip,0)},{});
    while(land(cmp(v_j,bin(v_i,V(1),0),4),[&](){return V(!call(v_self.attr("_segment_free"),{v_points.get(v_i),v_points.get(v_j),v_grid,v_cargo},{}).truth());}).truth()){
      v_j = ibin(v_j,V(1),1);
    }
    call(v_out.attr("append"),{v_points.get(v_j)},{});
    v_i = v_j;
  }
  return v_out;
  return V();
}

static V ScanPlanner__densify(py::args args,py::kwargs kwargs){
  checkargs(args,kwargs,2,{"points","step"});
  V v_a,v_b,v_dist,v_k,v_n,v_out,v_points,v_step,v_t;
  v_points=argsvalue(args,kwargs,0,"points",V(),true);
  v_step=argsvalue(args,kwargs,1,"step",V(0.25),false);
  if(cmp(call(global("len"),{v_points},{}),V(2),0).truth()){
    return call(global("list"),{v_points},{});
  }
  v_out = lst({call(global("tuple"),{v_points.get(V(0))},{})});
  for(auto _v70:call(global("zip"),{v_points,v_points.get(slice(V(1),V(),V()))},{}).p){
    V _v71=unpack(V(_v70),2);
    v_a = _v71.get(V(0));
    v_b = _v71.get(V(1));
    v_dist = call(global("math").attr("hypot"),{bin(v_b.get(V(0)),v_a.get(V(0)),1),bin(v_b.get(V(1)),v_a.get(V(1)),1)},{});
    v_n = call(global("max"),{V(1),call(global("int"),{call(global("math").attr("ceil"),{bin(v_dist,v_step,3)},{})},{})},{});
    for(auto _v72:call(global("range"),{V(1),bin(v_n,V(1),0)},{}).p){
      v_k = V(_v72);
      v_t = bin(v_k,v_n,3);
      call(v_out.attr("append"),{tup({bin(v_a.get(V(0)),bin(bin(v_b.get(V(0)),v_a.get(V(0)),1),v_t,2),0),bin(v_a.get(V(1)),bin(bin(v_b.get(V(1)),v_a.get(V(1)),1),v_t,2),0)})},{});
    }
  }
  return v_out;
  return V();
}

static V ScanPlanner_plan(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,7,{"start","goal","cargo_obstacles","clear_start","clear_goal","extra_clearance","start_yaw"});
  V v__,v_a,v_b,v_base,v_cargo,v_cargo_obstacles,v_cells,v_clear_goal,v_clear_start,v_coarse,v_extra_clearance,v_g,v_goal,v_heads,v_i,v_j,v_k_start,v_length,v_pts,v_radius,v_s,v_start,v_start_yaw,v_t_start,v_time,v_x,v_y,v_yaw;
  v_start=argsvalue(args,kwargs,0,"start",V(),true);
  v_goal=argsvalue(args,kwargs,1,"goal",V(),true);
  v_cargo_obstacles=argsvalue(args,kwargs,2,"cargo_obstacles",tup({}),false);
  v_clear_start=argsvalue(args,kwargs,3,"clear_start",V(true),false);
  v_clear_goal=argsvalue(args,kwargs,4,"clear_goal",V(true),false);
  v_extra_clearance=argsvalue(args,kwargs,5,"extra_clearance",V(0),false);
  v_start_yaw=argsvalue(args,kwargs,6,"start_yaw",V(),false);
  v_time = import_module("time");
  v_t_start = call(v_time.attr("perf_counter"),{},{});
  v_self.attr("stats").set(V("plans"),ibin(v_self.attr("stats").get(V("plans")),V(1),0));
  v_base = call(v_self.attr("_inflate"),{call(v_self.attr("map").attr("nonbar_body").attr("copy"),{},{}),call(global("int"),{v_extra_clearance},{})},{});
  v_cargo = call(global("np").attr("zeros_like"),{v_base},{});
  for(auto _v73:v_cargo_obstacles.p){
    V _v74=unpack(V(_v73),3);
    v_x = _v74.get(V(0));
    v_y = _v74.get(V(1));
    v_radius = _v74.get(V(2));
    call(v_self.attr("_disk_mask"),{v_cargo,v_x,v_y,v_radius},{});
  }
  v_yaw = (cmp(v_start_yaw,V(),7).truth()?call(global("float"),{v_start_yaw},{}):(cmp(call(global("len"),{v_start},{}),V(2),4).truth()?call(global("float"),{v_start.get(V(2))},{}):call(global("math").attr("atan2"),{bin(v_goal.get(V(1)),v_start.get(V(1)),1),bin(v_goal.get(V(0)),v_start.get(V(0)),1)},{})));
  if(V(!call(v_self.attr("bar_free_pose"),{call(global("float"),{v_start.get(V(0))},{}),call(global("float"),{v_start.get(V(1))},{}),v_yaw},{}).truth()).truth()){
    return call(v_self.attr("_fail_plan"),{v_start,v_goal,V("起点与真实拦车杆重叠")},{});
  }
  v_s = call(v_self.attr("map").attr("to_cell"),{call(global("float"),{v_start.get(V(0))},{}),call(global("float"),{v_start.get(V(1))},{})},{});
  v_g = call(v_self.attr("map").attr("to_cell"),{call(global("float"),{v_goal.get(V(0))},{}),call(global("float"),{v_goal.get(V(1))},{})},{});
  if(v_clear_start.truth()){
    call(v_self.attr("_clear_disk"),{v_base,v_s,V(2)},{});
    call(v_self.attr("_clear_disk"),{v_cargo,v_s,V(2)},{});
  }
  if(v_clear_goal.truth()){
    call(v_self.attr("_clear_disk"),{v_cargo,v_g,V(3)},{});
  }
  v_s = call(v_self.attr("_nearest_free"),{v_s,v_base,v_cargo},{});
  v_g = call(v_self.attr("_nearest_free"),{v_g,v_base,v_cargo},{});
  v_heads = call(v_self.attr("_heading_grids"),{v_base},{});
  v_yaw = (cmp(v_start_yaw,V(),7).truth()?call(global("float"),{v_start_yaw},{}):(cmp(call(global("len"),{v_start},{}),V(2),4).truth()?call(global("float"),{v_start.get(V(2))},{}):call(global("math").attr("atan2"),{bin(v_goal.get(V(1)),v_start.get(V(1)),1),bin(v_goal.get(V(0)),v_start.get(V(0)),1)},{})));
  v_k_start = call(v_self.attr("_best_bin"),{v_s,v_yaw,v_heads,v_cargo},{});
  if(cmp(v_k_start,V(),6).truth()){
    return call(v_self.attr("_fail_plan"),{v_start,v_goal,V("起点足迹被阻挡")},{});
  }
  v_cells = call(v_self.attr("_a_star"),{v_s,v_g,v_k_start,v_heads,v_cargo},{});
  if(cmp(v_cells,V(),6).truth()){
    v_coarse = call(v_self.attr("_heading_grids"),{v_base},{{"scale",V(0.82)}});
    v_cells = call(v_self.attr("_a_star"),{v_s,v_g,v_k_start,v_coarse,v_cargo},{});
    if(cmp(v_cells,V(),6).truth()){
      v_self.attr("stats").set(V("failures"),ibin(v_self.attr("stats").get(V("failures")),V(1),0));
      return call(v_self.attr("_fail_plan"),{v_start,v_goal,V("A* 无可行路径")},{});
    }
  }
  v_pts = ([&]()->V{py::list _out;V v__,v_i,v_j;for(auto _v75:v_cells.p){  V _v76=unpack(V(_v75),3);  v_i = _v76.get(V(0));  v_j = _v76.get(V(1));  v__ = _v76.get(V(2));  _out.append(call(v_self.attr("map").attr("to_world"),{v_i,v_j},{}).p);}return _out;}());
  v_pts.set(V(0),tup({call(global("float"),{v_start.get(V(0))},{}),call(global("float"),{v_start.get(V(1))},{})}));
  v_pts.set(neg(V(1)),tup({call(global("float"),{v_goal.get(V(0))},{}),call(global("float"),{v_goal.get(V(1))},{})}));
  v_pts = call(v_self.attr("smooth"),{v_pts,v_base,v_cargo},{});
  v_pts = call(v_self.attr("_densify"),{v_pts,V(0.25)},{});
  if(call(global("any"),{([&]()->V{py::list _out;V v_a,v_b;for(auto _v77:call(global("zip"),{v_pts,v_pts.get(slice(V(1),V(),V()))},{}).p){  V _v78=unpack(V(_v77),2);  v_a = _v78.get(V(0));  v_b = _v78.get(V(1));  _out.append(V(!call(v_self.attr("_bar_segment_free"),{v_a,v_b},{}).truth()).p);}return _out;}())},{}).truth()){
    return call(v_self.attr("_fail_plan"),{v_start,v_goal,V("路径与真实拦车杆足迹冲突")},{});
  }
  v_length = call(global("sum"),{([&]()->V{py::list _out;V v_a,v_b;for(auto _v79:call(global("zip"),{v_pts,v_pts.get(slice(V(1),V(),V()))},{}).p){  V _v80=unpack(V(_v79),2);  v_a = _v80.get(V(0));  v_b = _v80.get(V(1));  _out.append(call(global("math").attr("hypot"),{bin(v_b.get(V(0)),v_a.get(V(0)),1),bin(v_b.get(V(1)),v_a.get(V(1)),1)},{}).p);}return _out;}())},{});
  v_self.attr("stats").set(V("last_ms"),call(global("round"),{bin(bin(call(v_time.attr("perf_counter"),{},{}),v_t_start,1),V(1000.0),2),V(1)},{}));
  return call(global("PathPlan"),{v_pts,v_length,V(true)},{});
  return V();
}

static V ScanPlanner__fail_plan(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,3,{"start","goal","reason"});
  V v_goal,v_reason,v_start;
  v_start=argsvalue(args,kwargs,0,"start",V(),true);
  v_goal=argsvalue(args,kwargs,1,"goal",V(),true);
  v_reason=argsvalue(args,kwargs,2,"reason",V(),true);
  v_self.attr("stats").set(V("last_ms"),V(0.0));
  v_self.attrset("last_failure",v_reason);
  return call(global("PathPlan"),{lst({tup({call(global("float"),{v_start.get(V(0))},{}),call(global("float"),{v_start.get(V(1))},{})}),tup({call(global("float"),{v_goal.get(V(0))},{}),call(global("float"),{v_goal.get(V(1))},{})})}),call(global("math").attr("hypot"),{bin(v_goal.get(V(0)),v_start.get(V(0)),1),bin(v_goal.get(V(1)),v_start.get(V(1)),1)},{}),V(false)},{});
  return V();
}

static V ScanPlanner__best_bin(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,4,{"s","yaw","heads","cargo"});
  V v_cargo,v_heads,v_k,v_order,v_s,v_yaw;
  v_s=argsvalue(args,kwargs,0,"s",V(),true);
  v_yaw=argsvalue(args,kwargs,1,"yaw",V(),true);
  v_heads=argsvalue(args,kwargs,2,"heads",V(),true);
  v_cargo=argsvalue(args,kwargs,3,"cargo",V(),true);
  v_order = call(global("sorted"),{call(global("range"),{global("HEADINGS")},{})},{{"key",V(py::cpp_function([&](py::object _a0)->py::object{V v_k(_a0);return call(global("abs"),{bin(bin(bin(bin(bin(bin(bin(v_k,V(2.0),2),global("math").attr("pi"),2),global("HEADINGS"),3),v_yaw,1),global("math").attr("pi"),0),bin(V(2.0),global("math").attr("pi"),2),4),global("math").attr("pi"),1)},{}).p;}))}});
  for(auto _v81:v_order.p){
    v_k = V(_v81);
    if(land(V(!v_heads.get(v_k).get(tup({v_s.get(V(0)),v_s.get(V(1))})).truth()),[&](){return V(!v_cargo.get(tup({v_s.get(V(0)),v_s.get(V(1))})).truth());}).truth()){
      return v_k;
    }
  }
  return V();
  return V();
}

static V ScanPlanner__a_star(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,5,{"s","g","k_start","heads","cargo"});
  V v_cargo,v_g,v_heads,v_k_start,v_s;
  v_s=argsvalue(args,kwargs,0,"s",V(),true);
  v_g=argsvalue(args,kwargs,1,"g",V(),true);
  v_k_start=argsvalue(args,kwargs,2,"k_start",V(),true);
  v_heads=argsvalue(args,kwargs,3,"heads",V(),true);
  v_cargo=argsvalue(args,kwargs,4,"cargo",V(),true);
  return call(v_self.attr("_a_star_core"),{v_s,v_g,v_k_start,v_heads,v_cargo},{});
  return V();
}

static V ScanPlanner__a_star_core(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,5,{"s","g","k_start","heads","cargo"});
  V v_HB,v_c_cur,v_came,v_cargo,v_cost,v_cur,v_di,v_dirs,v_dj,v_dk,v_expanded,v_f,v_g,v_h,v_heads,v_heap,v_i,v_j,v_k,v_k_start,v_key,v_ncost,v_ni,v_nj,v_nk,v_nx,v_ny,v_s,v_slope,v_start,v_step,v_turn,v_w_slope;
  v_s=argsvalue(args,kwargs,0,"s",V(),true);
  v_g=argsvalue(args,kwargs,1,"g",V(),true);
  v_k_start=argsvalue(args,kwargs,2,"k_start",V(),true);
  v_heads=argsvalue(args,kwargs,3,"heads",V(),true);
  v_cargo=argsvalue(args,kwargs,4,"cargo",V(),true);
  V _v82=unpack(tup({v_self.attr("nx"),v_self.attr("ny"),global("HEADINGS")}),3);
  v_nx = _v82.get(V(0));
  v_ny = _v82.get(V(1));
  v_HB = _v82.get(V(2));
  v_h=V(py::cpp_function([&](py::args args,py::kwargs kwargs)->py::object{return ([&]()->V{  checkargs(args,kwargs,2,{"i","j"});
  V v_i,v_j;
  v_i=argsvalue(args,kwargs,0,"i",V(),true);
  v_j=argsvalue(args,kwargs,1,"j",V(),true);
  return call(global("math").attr("hypot"),{bin(v_i,v_g.get(V(0)),1),bin(v_j,v_g.get(V(1)),1)},{});
  return V();}()).p;return V().p;}));
  v_start = tup({v_s.get(V(0)),v_s.get(V(1)),v_k_start});
  v_heap = lst({});
  call(global("heapq").attr("heappush"),{v_heap,tup({callstar(v_h,{},v_s,{}),V(0.0),v_start})},{});
  v_came = dict({{v_start,V()}});
  v_cost = dict({{v_start,V(0.0)}});
  v_dirs = tup({tup({V(1),V(0)}),tup({neg(V(1)),V(0)}),tup({V(0),V(1)}),tup({V(0),neg(V(1))}),tup({V(1),V(1)}),tup({V(1),neg(V(1))}),tup({neg(V(1)),V(1)}),tup({neg(V(1)),neg(V(1))})});
  v_expanded = V(0);
  while(v_heap.truth()){
    V _v83=unpack(call(global("heapq").attr("heappop"),{v_heap},{}),3);
    v_f = _v83.get(V(0));
    v_c_cur = _v83.get(V(1));
    v_cur = _v83.get(V(2));
    if(cmp(v_c_cur,call(v_cost.attr("get"),{v_cur,V(1e+18)},{}),4).truth()){
      continue;
    }
    V _v84=unpack(v_cur,3);
    v_i = _v84.get(V(0));
    v_j = _v84.get(V(1));
    v_k = _v84.get(V(2));
    if(cmp(tup({v_i,v_j}),v_g,2).truth()){
      v_self.attr("stats").set(V("expanded"),ibin(v_self.attr("stats").get(V("expanded")),v_expanded,0));
      v_self.attr("stats").set(V("last_expanded"),v_expanded);
      return call(v_self.attr("_reconstruct"),{v_came,v_cur},{});
    }
    v_expanded = ibin(v_expanded,V(1),0);
    if(cmp(v_expanded,global("MAX_EXPANSIONS"),4).truth()){
      break;
    }
    for(auto _v85:v_dirs.p){
      V _v86=unpack(V(_v85),2);
      v_di = _v86.get(V(0));
      v_dj = _v86.get(V(1));
      V _v87=unpack(tup({bin(v_i,v_di,0),bin(v_j,v_dj,0)}),2);
      v_ni = _v87.get(V(0));
      v_nj = _v87.get(V(1));
      if(V(!land(V(cmp(V(0),v_ni,1).truth() && cmp(v_ni,v_nx,0).truth()),[&](){return V(cmp(V(0),v_nj,1).truth() && cmp(v_nj,v_ny,0).truth());}).truth()).truth()){
        continue;
      }
      if(V(!call(v_self.attr("_bar_segment_free"),{call(v_self.attr("map").attr("to_world"),{v_i,v_j},{}),call(v_self.attr("map").attr("to_world"),{v_ni,v_nj},{})},{}).truth()).truth()){
        continue;
      }
      v_step = bin(v_self.attr("map").attr("res"),(land(v_di,[&](){return v_dj;}).truth()?V(1.4142):V(1.0)),2);
      v_slope = bin(call(global("abs"),{bin(v_self.attr("map").attr("height").get(tup({v_ni,v_nj})),v_self.attr("map").attr("height").get(tup({v_i,v_j})),1)},{}),v_step,3);
      if(cmp(v_slope,global("MAX_SLOPE"),4).truth()){
        continue;
      }
      if(land(v_di,[&](){return land(v_dj,[&](){return lor(v_cargo.get(tup({bin(v_i,v_di,0),v_j})),[&](){return v_cargo.get(tup({v_i,bin(v_j,v_dj,0)}));});});}).truth()){
        continue;
      }
      v_w_slope = bin(V(1.0),bin(global("Z_GRAD_WEIGHT"),call(global("min"),{v_slope,V(3.0)},{}),2),0);
      for(auto _v88:tup({neg(V(1)),V(0),V(1)}).p){
        v_dk = V(_v88);
        v_nk = bin(bin(v_k,v_dk,0),v_HB,4);
        v_turn = bin(global("TURN_COST"),call(global("abs"),{v_dk},{}),2);
        if(v_heads.get(v_nk).get(tup({v_ni,v_nj})).truth()){
          continue;
        }
        if(v_cargo.get(tup({v_ni,v_nj})).truth()){
          continue;
        }
        v_key = tup({v_ni,v_nj,v_nk});
        v_ncost = bin(bin(v_cost.get(v_cur),bin(v_step,v_w_slope,2),0),v_turn,0);
        if(cmp(v_ncost,call(v_cost.attr("get"),{v_key,V(1e+18)},{}),0).truth()){
          v_cost.set(v_key,v_ncost);
          v_came.set(v_key,v_cur);
          call(global("heapq").attr("heappush"),{v_heap,tup({bin(v_ncost,bin(call(v_h,{v_ni,v_nj},{}),v_self.attr("map").attr("res"),2),0),v_ncost,v_key})},{});
        }
      }
    }
  }
  v_self.attr("stats").set(V("expanded"),ibin(v_self.attr("stats").get(V("expanded")),v_expanded,0));
  v_self.attr("stats").set(V("last_expanded"),v_expanded);
  return V();
  return V();
}

static V ScanPlanner__reconstruct(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"came","cur"});
  V v_came,v_cells,v_cur;
  v_came=argsvalue(args,kwargs,0,"came",V(),true);
  v_cur=argsvalue(args,kwargs,1,"cur",V(),true);
  v_cells = lst({});
  while(cmp(v_cur,V(),7).truth()){
    call(v_cells.attr("append"),{v_cur},{});
    v_cur = v_came.get(v_cur);
  }
  call(v_cells.attr("reverse"),{},{});
  v_self.attr("stats").set(V("expanded"),ibin(v_self.attr("stats").get(V("expanded")),V(0),0));
  return v_cells;
  return V();
}

static V ScanPlanner_local_grid(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"pose","half"});
  V v_ci,v_cj,v_half,v_i0,v_i1,v_j0,v_j1,v_pose,v_r;
  v_pose=argsvalue(args,kwargs,0,"pose",V(),true);
  v_half=argsvalue(args,kwargs,1,"half",V(2.6),false);
  V _v89=unpack(call(v_self.attr("map").attr("to_cell"),{call(global("float"),{v_pose.get(V(0))},{}),call(global("float"),{v_pose.get(V(1))},{})},{}),2);
  v_ci = _v89.get(V(0));
  v_cj = _v89.get(V(1));
  v_r = call(global("int"),{call(global("math").attr("ceil"),{bin(v_half,v_self.attr("map").attr("res"),3)},{})},{});
  V _v90=unpack(tup({call(global("max"),{V(0),bin(v_ci,v_r,1)},{}),call(global("min"),{bin(v_self.attr("nx"),V(1),1),bin(v_ci,v_r,0)},{})}),2);
  v_i0 = _v90.get(V(0));
  v_i1 = _v90.get(V(1));
  V _v91=unpack(tup({call(global("max"),{V(0),bin(v_cj,v_r,1)},{}),call(global("min"),{bin(v_self.attr("ny"),V(1),1),bin(v_cj,v_r,0)},{})}),2);
  v_j0 = _v91.get(V(0));
  v_j1 = _v91.get(V(1));
  return tup({v_self.attr("map").attr("nonbar_body").get(tup({slice(v_i0,bin(v_i1,V(1),0),V()),slice(v_j0,bin(v_j1,V(1),0),V())})),tup({v_i0,v_j0})});
  return V();
}

struct ScanPathFollower {};
static V ScanPathFollower___init__(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"planner"});
  V v_planner;
  v_planner=argsvalue(args,kwargs,0,"planner",V(),false);
  v_self.attrset("planner",v_planner);
  v_self.attrset("plan",V());
  v_self.attrset("index",V(0));
  v_self.attrset("_window_time",V(0.0));
  v_self.attrset("_window_distance",V(0.0));
  v_self.attrset("_window_remain",V());
  v_self.attrset("_last_position",V());
  v_self.attrset("stuck",V(false));
  v_self.attrset("blocked",V(false));
  v_self.attrset("avoid",V(0.0));
  v_self.attrset("_local_clock",V(0.0));
  v_self.attrset("_local_grid",V());
  v_self.attrset("_local_origin",V());
  v_self.attrset("_last_target",V());
  v_self.attrset("local_stats",dict({{V("sweeps"),V(0)},{V("brakes"),V(0)},{V("avoidance"),V(0)}}));
  return V();
}

static V ScanPathFollower_set(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"plan"});
  V v_plan;
  v_plan=argsvalue(args,kwargs,0,"plan",V(),true);
  v_self.attrset("plan",v_plan);
  v_self.attrset("index",(cmp(call(global("len"),{v_plan.attr("points")},{}),V(1),4).truth()?V(1):V(0)));
  call(v_self.attr("reset_progress"),{},{});
  v_self.attrset("avoid",V(0.0));
  v_self.attrset("_local_grid",V());
  v_self.attrset("_last_target",V());
  return V();
}

static V ScanPathFollower_reset_progress(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,0,{});
  v_self.attrset("_window_time",V(0.0));
  v_self.attrset("_window_distance",V(0.0));
  v_self.attrset("_window_remain",V());
  v_self.attrset("_last_position",V());
  v_self.attrset("stuck",V(false));
  v_self.attrset("blocked",V(false));
  return V();
}

static V ScanPathFollower_clear(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,0,{});
  v_self.attrset("plan",V());
  v_self.attrset("index",V(0));
  v_self.attrset("_last_target",V());
  return V();
}

static V ScanPathFollower__dist_to_route(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,1,{"target"});
  V v_pts,v_target;
  v_target=argsvalue(args,kwargs,0,"target",V(),true);
  if(cmp(v_self.attr("plan"),V(),6).truth()){
    return V(0.0);
  }
  v_pts = call(global("np").attr("asarray"),{v_self.attr("plan").attr("points")},{{"dtype",global("np").attr("float64")}});
  return call(global("float"),{call(global("np").attr("min"),{call(global("np").attr("hypot"),{bin(v_pts.get(tup({slice(V(),V(),V()),V(0)})),v_target.get(V(0)),1),bin(v_pts.get(tup({slice(V(),V(),V()),V(1)})),v_target.get(V(1)),1)},{})},{})},{});
  return V();
}

static V ScanPathFollower__sweep_free(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"pose","target"});
  V v_c,v_ci,v_cj,v_dist,v_dtheta,v_dx,v_dy,v_fx,v_fy,v_grid,v_heading,v_ii,v_inside,v_jj,v_k,v_li,v_lj,v_n,v_origin,v_pose,v_px,v_py,v_pyaw,v_s,v_t,v_target,v_x,v_y,v_yaw;
  v_pose=argsvalue(args,kwargs,0,"pose",V(),true);
  v_target=argsvalue(args,kwargs,1,"target",V(),true);
  if(cmp(v_self.attr("planner"),V(),6).truth()){
    return V(true);
  }
  V _v92=unpack(v_pose,3);
  v_x = _v92.get(V(0));
  v_y = _v92.get(V(1));
  v_yaw = _v92.get(V(2));
  V _v93=unpack(tup({bin(v_target.get(V(0)),v_x,1),bin(v_target.get(V(1)),v_y,1)}),2);
  v_dx = _v93.get(V(0));
  v_dy = _v93.get(V(1));
  v_dist = call(global("math").attr("hypot"),{v_dx,v_dy},{});
  if(cmp(v_dist,V(0.12),0).truth()){
    return call(v_self.attr("planner").attr("free_pose"),{v_x,v_y,v_yaw},{});
  }
  v_heading = call(global("math").attr("atan2"),{v_dy,v_dx},{});
  v_dtheta = bin(bin(bin(bin(v_heading,v_yaw,1),global("math").attr("pi"),0),bin(V(2.0),global("math").attr("pi"),2),4),global("math").attr("pi"),1);
  v_n = call(global("max"),{V(3),call(global("int"),{call(global("math").attr("ceil"),{bin(v_dist,V(0.14),3)},{})},{})},{});
  v_grid = v_self.attr("_local_grid");
  v_origin = v_self.attr("_local_origin");
  for(auto _v94:call(global("range"),{bin(v_n,V(1),0)},{}).p){
    v_k = V(_v94);
    v_t = bin(v_k,v_n,3);
    v_px = bin(v_x,bin(v_dx,v_t,2),0);
    v_py = bin(v_y,bin(v_dy,v_t,2),0);
    v_pyaw = bin(v_yaw,bin(v_dtheta,v_t,2),0);
    if(V(!call(v_self.attr("planner").attr("bar_free_pose"),{v_px,v_py,v_pyaw},{}).truth()).truth()){
      return V(false);
    }
    if(land(cmp(v_grid,V(),7),[&](){return cmp(v_origin,V(),7);}).truth()){
      V _v95=unpack(call(v_self.attr("planner").attr("map").attr("to_cell"),{v_px,v_py},{}),2);
      v_ci = _v95.get(V(0));
      v_cj = _v95.get(V(1));
      V _v96=unpack(tup({bin(v_ci,v_origin.get(V(0)),1),bin(v_cj,v_origin.get(V(1)),1)}),2);
      v_li = _v96.get(V(0));
      v_lj = _v96.get(V(1));
      if(land(V(cmp(V(0),v_li,1).truth() && cmp(v_li,v_grid.attr("shape").get(V(0)),0).truth()),[&](){return V(cmp(V(0),v_lj,1).truth() && cmp(v_lj,v_grid.attr("shape").get(V(1)),0).truth());}).truth()){
        V _v97=unpack(tup({call(global("math").attr("cos"),{v_pyaw},{}),call(global("math").attr("sin"),{v_pyaw},{})}),2);
        v_c = _v97.get(V(0));
        v_s = _v97.get(V(1));
        v_fx = bin(bin(v_px,bin(v_self.attr("planner").attr("_local").get(tup({slice(V(),V(),V()),V(0)})),v_c,2),0),bin(v_self.attr("planner").attr("_local").get(tup({slice(V(),V(),V()),V(1)})),v_s,2),1);
        v_fy = bin(bin(v_py,bin(v_self.attr("planner").attr("_local").get(tup({slice(V(),V(),V()),V(0)})),v_s,2),0),bin(v_self.attr("planner").attr("_local").get(tup({slice(V(),V(),V()),V(1)})),v_c,2),0);
        v_ii = call(call(global("np").attr("round"),{bin(bin(v_fx,v_self.attr("planner").attr("map").attr("x0"),1),v_self.attr("planner").attr("map").attr("res"),3)},{}).attr("astype"),{global("np").attr("int32")},{});
        v_jj = call(call(global("np").attr("round"),{bin(bin(v_fy,v_self.attr("planner").attr("map").attr("y0"),1),v_self.attr("planner").attr("map").attr("res"),3)},{}).attr("astype"),{global("np").attr("int32")},{});
        v_li = bin(v_ii,v_origin.get(V(0)),1);
        v_lj = bin(v_jj,v_origin.get(V(1)),1);
        v_inside = bin(bin(bin(cmp(v_li,V(0),5),cmp(v_li,v_grid.attr("shape").get(V(0)),0),7),cmp(v_lj,V(0),5),7),cmp(v_lj,v_grid.attr("shape").get(V(1)),0),7);
        if(call(global("np").attr("any"),{v_grid.get(tup({v_li.get(v_inside),v_lj.get(v_inside)}))},{}).truth()){
          return V(false);
        }
      }
    }else{
      if(V(!call(v_self.attr("planner").attr("free_pose"),{v_px,v_py,v_pyaw},{}).truth()).truth()){
        return V(false);
      }
    }
  }
  v_self.attr("local_stats").set(V("sweeps"),ibin(v_self.attr("local_stats").get(V("sweeps")),V(1),0));
  return V(true);
  return V();
}

static V ScanPathFollower__choose_target(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,2,{"pose","nominal"});
  V v_best,v_c,v_cost,v_deviation,v_dx,v_dy,v_nominal,v_offset,v_pose,v_s,v_target,v_x,v_y,v_yaw;
  v_pose=argsvalue(args,kwargs,0,"pose",V(),true);
  v_nominal=argsvalue(args,kwargs,1,"nominal",V(),true);
  if(cmp(v_self.attr("planner"),V(),6).truth()){
    return tup({v_nominal,V(0.0)});
  }
  v_best = V();
  V _v98=unpack(v_pose,3);
  v_x = _v98.get(V(0));
  v_y = _v98.get(V(1));
  v_yaw = _v98.get(V(2));
  for(auto _v99:v_self.attr("OFFSETS").p){
    v_offset = V(_v99);
    V _v100=unpack(tup({call(global("math").attr("cos"),{v_offset},{}),call(global("math").attr("sin"),{v_offset},{})}),2);
    v_c = _v100.get(V(0));
    v_s = _v100.get(V(1));
    V _v101=unpack(tup({bin(v_nominal.get(V(0)),v_x,1),bin(v_nominal.get(V(1)),v_y,1)}),2);
    v_dx = _v101.get(V(0));
    v_dy = _v101.get(V(1));
    v_target = tup({bin(bin(v_x,bin(v_c,v_dx,2),0),bin(v_s,v_dy,2),1),bin(bin(v_y,bin(v_s,v_dx,2),0),bin(v_c,v_dy,2),0)});
    if(V(!call(v_self.attr("_sweep_free"),{v_pose,v_target},{}).truth()).truth()){
      continue;
    }
    v_deviation = call(v_self.attr("_dist_to_route"),{v_target},{});
    v_cost = bin(bin(bin(V(1.4),call(global("abs"),{v_offset},{}),2),bin(V(0.55),v_deviation,2),0),bin(bin(V(0.1),v_offset,2),v_offset,2),0);
    if(lor(cmp(v_best,V(),6),[&](){return cmp(v_cost,v_best.get(V(0)),0);}).truth()){
      v_best = tup({v_cost,v_target,v_offset});
    }
  }
  if(cmp(v_best,V(),6).truth()){
    return tup({v_nominal,V()});
  }
  return tup({v_best.get(V(1)),v_best.get(V(2))});
  return V();
}

static V ScanPathFollower_command(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,5,{"pose","lookahead","speed","fine_distance","dt"});
  V v_acc,v_ax,v_ay,v_bx,v_by,v_chosen,v_dt,v_dx,v_dy,v_err,v_ex,v_ey,v_fine_distance,v_k,v_k0,v_k1,v_lat_body,v_lookahead,v_nearest,v_offset,v_pose,v_prev,v_pts,v_remain,v_seg,v_speed,v_target,v_v,v_vx,v_vy,v_vy_cmd,v_wz,v_x,v_y,v_yaw;
  v_pose=argsvalue(args,kwargs,0,"pose",V(),true);
  v_lookahead=argsvalue(args,kwargs,1,"lookahead",V(0.75),false);
  v_speed=argsvalue(args,kwargs,2,"speed",V(0.62),false);
  v_fine_distance=argsvalue(args,kwargs,3,"fine_distance",V(0.55),false);
  v_dt=argsvalue(args,kwargs,4,"dt",V(0.02),false);
  if(lor(cmp(v_self.attr("plan"),V(),6),[&](){return V(!v_self.attr("plan").attr("points").truth());}).truth()){
    return tup({call(global("np").attr("zeros"),{V(3)},{{"dtype",global("np").attr("float32")}}),V(),V(0.0)});
  }
  v_pts = v_self.attr("plan").attr("points");
  V _v102=unpack(v_pose,3);
  v_x = _v102.get(V(0));
  v_y = _v102.get(V(1));
  v_yaw = _v102.get(V(2));
  while(land(cmp(v_self.attr("index"),bin(call(global("len"),{v_pts},{}),V(1),1),0),[&](){return cmp(call(global("math").attr("hypot"),{bin(v_pts.get(v_self.attr("index")).get(V(0)),v_x,1),bin(v_pts.get(v_self.attr("index")).get(V(1)),v_y,1)},{}),V(0.3),0);}).truth()){
    v_self.attrset("index",ibin(v_self.attr("index"),V(1),0));
  }
  v_target = v_pts.get(neg(V(1)));
  v_acc = V(0.0);
  v_prev = tup({v_x,v_y});
  for(auto _v103:call(global("range"),{v_self.attr("index"),call(global("len"),{v_pts},{})},{}).p){
    v_k = V(_v103);
    v_seg = call(global("math").attr("hypot"),{bin(v_pts.get(v_k).get(V(0)),v_prev.get(V(0)),1),bin(v_pts.get(v_k).get(V(1)),v_prev.get(V(1)),1)},{});
    if(lor(cmp(bin(v_acc,v_seg,0),v_lookahead,5),[&](){return cmp(v_k,bin(call(global("len"),{v_pts},{}),V(1),1),2);}).truth()){
      v_target = v_pts.get(v_k);
      break;
    }
    v_acc = ibin(v_acc,v_seg,0);
    v_prev = v_pts.get(v_k);
  }
  v_self.attrset("_local_clock",ibin(v_self.attr("_local_clock"),v_dt,0));
  if(lor(cmp(v_self.attr("_local_grid"),V(),6),[&](){return cmp(v_self.attr("_local_clock"),V(0.1),5);}).truth()){
    v_self.attrset("_local_clock",V(0.0));
    V _v104=unpack((cmp(v_self.attr("planner"),V(),7).truth()?call(v_self.attr("planner").attr("local_grid"),{v_pose},{}):tup({V(),V()})),2);
    v_self.attrset("_local_grid",_v104.get(V(0)));
    v_self.attrset("_local_origin",_v104.get(V(1)));
  }
  V _v105=unpack(call(v_self.attr("_choose_target"),{v_pose,v_target},{}),2);
  v_chosen = _v105.get(V(0));
  v_offset = _v105.get(V(1));
  if(cmp(v_offset,V(),6).truth()){
    v_self.attrset("blocked",V(true));
    v_self.attr("local_stats").set(V("brakes"),ibin(v_self.attr("local_stats").get(V("brakes")),V(1),0));
    if(cmp(v_self.attr("planner"),V(),7).truth()){
      v_self.attr("planner").attr("stats").set(V("local_blocked"),ibin(v_self.attr("planner").attr("stats").get(V("local_blocked")),V(1),0));
    }
    call(v_self.attr("_advance_stall"),{v_pose,v_dt,V(0.0)},{});
    return tup({call(global("np").attr("zeros"),{V(3)},{{"dtype",global("np").attr("float32")}}),v_target,call(global("math").attr("hypot"),{bin(v_pts.get(neg(V(1))).get(V(0)),v_x,1),bin(v_pts.get(neg(V(1))).get(V(1)),v_y,1)},{})});
  }
  v_self.attrset("blocked",V(false));
  if(cmp(v_offset,V(0.0),3).truth()){
    v_self.attr("local_stats").set(V("avoidance"),ibin(v_self.attr("local_stats").get(V("avoidance")),V(1),0));
  }
  v_self.attrset("avoid",v_offset);
  v_target = v_chosen;
  v_nearest = call(global("min"),{call(global("range"),{call(global("len"),{v_pts},{})},{})},{{"key",V(py::cpp_function([&](py::object _a0)->py::object{V v_k(_a0);return bin(bin(bin(v_pts.get(v_k).get(V(0)),v_x,1),V(2),5),bin(bin(v_pts.get(v_k).get(V(1)),v_y,1),V(2),5),0).p;}))}});
  v_k0 = call(global("max"),{V(0),bin(v_nearest,V(1),1)},{});
  v_k1 = call(global("min"),{bin(call(global("len"),{v_pts},{}),V(1),1),bin(v_nearest,V(1),0)},{});
  V _v106=unpack(v_pts.get(v_k0),2);
  v_ax = _v106.get(V(0));
  v_ay = _v106.get(V(1));
  V _v107=unpack(v_pts.get(v_k1),2);
  v_bx = _v107.get(V(0));
  v_by = _v107.get(V(1));
  V _v108=unpack(tup({bin(v_bx,v_ax,1),bin(v_by,v_ay,1)}),2);
  v_vx = _v108.get(V(0));
  v_vy = _v108.get(V(1));
  V _v109=unpack(tup({bin(v_x,v_pts.get(v_nearest).get(V(0)),1),bin(v_y,v_pts.get(v_nearest).get(V(1)),1)}),2);
  v_ex = _v109.get(V(0));
  v_ey = _v109.get(V(1));
  v_lat_body = bin(bin(neg(call(global("math").attr("sin"),{v_yaw},{})),v_ex,2),bin(call(global("math").attr("cos"),{v_yaw},{}),v_ey,2),0);
  V _v110=unpack(tup({bin(v_target.get(V(0)),v_x,1),bin(v_target.get(V(1)),v_y,1)}),2);
  v_dx = _v110.get(V(0));
  v_dy = _v110.get(V(1));
  v_err = bin(bin(bin(bin(call(global("math").attr("atan2"),{v_dy,v_dx},{}),v_yaw,1),global("math").attr("pi"),0),bin(V(2),global("math").attr("pi"),2),4),global("math").attr("pi"),1);
  v_remain = call(global("math").attr("hypot"),{bin(v_pts.get(neg(V(1))).get(V(0)),v_x,1),bin(v_pts.get(neg(V(1))).get(V(1)),v_y,1)},{});
  v_v = v_speed;
  if(cmp(v_remain,v_fine_distance,0).truth()){
    v_v = call(global("max"),{V(0.16),bin(bin(v_speed,v_remain,2),call(global("max"),{V(0.05),v_fine_distance},{}),3)},{});
  }
  v_v = ibin(v_v,call(global("max"),{V(0.12),bin(V(1.0),bin(call(global("abs"),{v_err},{}),V(1.35),3),1)},{}),2);
  v_v = ibin(v_v,bin(V(1.0),bin(V(0.45),call(global("min"),{call(global("abs"),{v_offset},{}),V(0.7)},{}),2),1),2);
  if(cmp(call(global("abs"),{v_err},{}),V(1.15),4).truth()){
    v_v = V(0.08);
  }
  v_wz = call(global("float"),{call(global("np").attr("clip"),{bin(V(1.9),v_err,2),neg(V(1.18)),V(1.18)},{})},{});
  v_vy_cmd = bin(call(global("float"),{call(global("np").attr("clip"),{bin(neg(V(0.75)),v_lat_body,2),neg(V(0.3)),V(0.3)},{})},{}),(cmp(v_remain,V(0.5),4).truth()?V(1.0):V(0.0)),2);
  call(v_self.attr("_advance_stall"),{v_pose,v_dt,v_remain},{});
  return tup({call(global("np").attr("array"),{lst({v_v,v_vy_cmd,v_wz})},{{"dtype",global("np").attr("float32")}}),v_target,v_remain});
  return V();
}

static V ScanPathFollower__advance_stall(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,3,{"pose","dt","remain"});
  V v_dt,v_pose,v_position,v_progress,v_remain;
  v_pose=argsvalue(args,kwargs,0,"pose",V(),true);
  v_dt=argsvalue(args,kwargs,1,"dt",V(),true);
  v_remain=argsvalue(args,kwargs,2,"remain",V(),true);
  v_position = call(global("np").attr("array"),{lst({v_pose.get(V(0)),v_pose.get(V(1))})},{{"dtype",global("np").attr("float64")}});
  if(cmp(v_self.attr("_last_position"),V(),7).truth()){
    v_self.attrset("_window_distance",ibin(v_self.attr("_window_distance"),call(global("float"),{call(global("np").attr("linalg").attr("norm"),{bin(v_position,v_self.attr("_last_position"),1)},{})},{}),0));
  }
  v_self.attrset("_last_position",v_position);
  if(land(cmp(v_remain,call(global("max"),{V(0.65),V(0.55)},{}),4),[&](){return V(!v_self.attr("blocked").truth());}).truth()){
    if(cmp(v_self.attr("_window_remain"),V(),6).truth()){
      v_self.attrset("_window_remain",v_remain);
    }
    v_self.attrset("_window_time",ibin(v_self.attr("_window_time"),v_dt,0));
    if(cmp(v_self.attr("_window_time"),V(1.6),5).truth()){
      v_progress = bin(v_self.attr("_window_remain"),v_remain,1);
      v_self.attrset("stuck",land(cmp(v_self.attr("_window_distance"),V(0.12),0),[&](){return cmp(v_progress,V(0.1),0);}));
      v_self.attrset("_window_time",V(0.0));
      v_self.attrset("_window_distance",V(0.0));
      v_self.attrset("_window_remain",v_remain);
    }
  }else{
    if(v_self.attr("blocked").truth()){
      v_self.attrset("_window_time",ibin(v_self.attr("_window_time"),v_dt,0));
      if(cmp(v_self.attr("_window_time"),V(2.0),5).truth()){
        v_self.attrset("stuck",V(true));
        v_self.attrset("_window_time",V(0.0));
        v_self.attrset("_window_distance",V(0.0));
        v_self.attrset("_window_remain",v_remain);
      }
    }else{
      call(v_self.attr("reset_progress"),{},{});
      v_self.attrset("_last_position",v_position);
    }
  }
  return V();
}

static V ScanPathFollower_done(py::object self,py::args args,py::kwargs kwargs){
  V v_self(self);
  checkargs(args,kwargs,0,{});
  return cmp(v_self.attr("plan"),V(),6);
  return V();
}

} // namespace scan_planner_native
void bind_planning(pybind11::module_& m){using namespace scan_planner_native;
m.def("_geom_aabb",[](py::args a,py::kwargs k){return _geom_aabb(a,k).p;});
m.def("_bar_aabb",[](py::args a,py::kwargs k){return _bar_aabb(a,k).p;});
py::class_<PathPlan> c_PathPlan(m,"PathPlan",py::dynamic_attr());c_PathPlan.def(py::init<>());
c_PathPlan.def("_initialize",[](py::object s,py::args a,py::kwargs k){return PathPlan___init__(s,a,k).p;});
py::class_<TwinCylinder> c_TwinCylinder(m,"TwinCylinder",py::dynamic_attr());c_TwinCylinder.def(py::init<>());
c_TwinCylinder.def("_initialize",[](py::object s,py::args a,py::kwargs k){return TwinCylinder___init__(s,a,k).p;});
c_TwinCylinder.def_property_readonly("reach",[](py::object s){return TwinCylinder_reach(s,py::tuple(),py::dict()).p;});
c_TwinCylinder.def("samples",[](py::object s,py::args a,py::kwargs k){return TwinCylinder_samples(s,a,k).p;});
py::class_<SpatialMap> c_SpatialMap(m,"SpatialMap",py::dynamic_attr());c_SpatialMap.def(py::init<>());
c_SpatialMap.def("_initialize",[](py::object s,py::args a,py::kwargs k){return SpatialMap___init__(s,a,k).p;});
c_SpatialMap.def("_build_occupancy",[](py::object s,py::args a,py::kwargs k){return SpatialMap__build_occupancy(s,a,k).p;});
c_SpatialMap.def("_tight_axis",[](py::object s,py::args a,py::kwargs k){return SpatialMap__tight_axis(s,a,k).p;});
c_SpatialMap.def("_build_height",[](py::object s,py::args a,py::kwargs k){return SpatialMap__build_height(s,a,k).p;});
c_SpatialMap.def("_raster_triangle",[](py::object s,py::args a,py::kwargs k){return SpatialMap__raster_triangle(s,a,k).p;});
c_SpatialMap.def("to_cell",[](py::object s,py::args a,py::kwargs k){return SpatialMap_to_cell(s,a,k).p;});
c_SpatialMap.def("to_world",[](py::object s,py::args a,py::kwargs k){return SpatialMap_to_world(s,a,k).p;});
c_SpatialMap.def("height_at",[](py::object s,py::args a,py::kwargs k){return SpatialMap_height_at(s,a,k).p;});
c_SpatialMap.def("slope_at",[](py::object s,py::args a,py::kwargs k){return SpatialMap_slope_at(s,a,k).p;});
c_SpatialMap.def("snapshot",[](py::object s,py::args a,py::kwargs k){return SpatialMap_snapshot(s,a,k).p;});
py::class_<ScanPlanner> c_ScanPlanner(m,"ScanPlanner",py::dynamic_attr());c_ScanPlanner.def(py::init<>());
c_ScanPlanner.def("_initialize",[](py::object s,py::args a,py::kwargs k){return ScanPlanner___init__(s,a,k).p;});
c_ScanPlanner.def("_footprint_kernel",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__footprint_kernel(s,a,k).p;});
c_ScanPlanner.def("_heading_grids",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__heading_grids(s,a,k).p;});
c_ScanPlanner.def("_footprint_free",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__footprint_free(s,a,k).p;});
c_ScanPlanner.def("_clear_disk",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__clear_disk(s,a,k).p;});
c_ScanPlanner.def("_nearest_free",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__nearest_free(s,a,k).p;});
c_ScanPlanner.def("_disk_mask",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__disk_mask(s,a,k).p;});
c_ScanPlanner.def("_inflate",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__inflate(s,a,k).p;});
c_ScanPlanner.def("_bar_heading_grids",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__bar_heading_grids(s,a,k).p;});
c_ScanPlanner.def("bar_free_pose",[](py::object s,py::args a,py::kwargs k){return ScanPlanner_bar_free_pose(s,a,k).p;});
c_ScanPlanner.def_static("_segment_box_distance2",[](py::args a,py::kwargs k){return ScanPlanner__segment_box_distance2(a,k).p;});
c_ScanPlanner.def("_bar_segment_free",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__bar_segment_free(s,a,k).p;});
c_ScanPlanner.def("free_pose",[](py::object s,py::args a,py::kwargs k){return ScanPlanner_free_pose(s,a,k).p;});
c_ScanPlanner.def("_segment_free",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__segment_free(s,a,k).p;});
c_ScanPlanner.def("smooth",[](py::object s,py::args a,py::kwargs k){return ScanPlanner_smooth(s,a,k).p;});
c_ScanPlanner.def_static("_densify",[](py::args a,py::kwargs k){return ScanPlanner__densify(a,k).p;});
c_ScanPlanner.def("plan",[](py::object s,py::args a,py::kwargs k){return ScanPlanner_plan(s,a,k).p;});
c_ScanPlanner.def("_fail_plan",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__fail_plan(s,a,k).p;});
c_ScanPlanner.def("_best_bin",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__best_bin(s,a,k).p;});
c_ScanPlanner.def("_a_star",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__a_star(s,a,k).p;});
c_ScanPlanner.def("_a_star_core",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__a_star_core(s,a,k).p;});
c_ScanPlanner.def("_reconstruct",[](py::object s,py::args a,py::kwargs k){return ScanPlanner__reconstruct(s,a,k).p;});
c_ScanPlanner.def("local_grid",[](py::object s,py::args a,py::kwargs k){return ScanPlanner_local_grid(s,a,k).p;});
py::class_<ScanPathFollower> c_ScanPathFollower(m,"ScanPathFollower",py::dynamic_attr());c_ScanPathFollower.def(py::init<>());
c_ScanPathFollower.def("_initialize",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower___init__(s,a,k).p;});
c_ScanPathFollower.def("set",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower_set(s,a,k).p;});
c_ScanPathFollower.def("reset_progress",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower_reset_progress(s,a,k).p;});
c_ScanPathFollower.def("clear",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower_clear(s,a,k).p;});
c_ScanPathFollower.def("_dist_to_route",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower__dist_to_route(s,a,k).p;});
c_ScanPathFollower.def("_sweep_free",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower__sweep_free(s,a,k).p;});
c_ScanPathFollower.def("_choose_target",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower__choose_target(s,a,k).p;});
c_ScanPathFollower.def("command",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower_command(s,a,k).p;});
c_ScanPathFollower.def("_advance_stall",[](py::object s,py::args a,py::kwargs k){return ScanPathFollower__advance_stall(s,a,k).p;});
c_ScanPathFollower.def_property_readonly("done",[](py::object s){return ScanPathFollower_done(s,py::tuple(),py::dict()).p;});
c_ScanPathFollower.attr("OFFSETS")=tup({neg(V(0.7)),neg(V(0.45)),neg(V(0.26)),neg(V(0.12)),V(0.0),V(0.12),V(0.26),V(0.45),V(0.7)}).p;
m.attr("scan_planner_WALKABLE_PREFIXES") = global("WALKABLE_PREFIXES").p;
m.attr("scan_planner_BLOCKING_PREFIXES") = global("BLOCKING_PREFIXES").p;
m.attr("scan_planner_BODY_BAND") = global("BODY_BAND").p;
m.attr("scan_planner_HEADINGS") = global("HEADINGS").p;
m.attr("scan_planner_TURN_COST") = global("TURN_COST").p;
m.attr("scan_planner_Z_GRAD_WEIGHT") = global("Z_GRAD_WEIGHT").p;
m.attr("scan_planner_MAX_SLOPE") = global("MAX_SLOPE").p;
m.attr("scan_planner_MAX_EXPANSIONS") = global("MAX_EXPANSIONS").p;
}

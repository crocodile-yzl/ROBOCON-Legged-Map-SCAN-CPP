#include "common.hpp"
#include <mujoco/mujoco.h>
#include <onnxruntime_c_api.h>
#include <dlfcn.h>
#include <memory>
#include <cstring>
namespace {
constexpr int N=12, OBS=47, HIST=5, GAIT=30;
constexpr double PI=3.14159265358979323846;
constexpr std::array<float,N> STAND={-.1f,-.9f,1.8f,.1f,.9f,-1.8f,.1f,-.9f,1.8f,-.1f,.9f,-1.8f};
constexpr std::array<float,N> SCALE={.25f,.5f,.5f,.25f,.5f,.5f,.25f,.5f,.5f,.25f,.5f,.5f};
const std::array<std::string,N> NAMES={"FL_hip_joint","FL_thigh_joint","FL_calf_joint","FR_hip_joint","FR_thigh_joint","FR_calf_joint","RL_hip_joint","RL_thigh_joint","RL_calf_joint","RR_hip_joint","RR_thigh_joint","RR_calf_joint"};
using DArray=py::array_t<double,py::array::c_style|py::array::forcecast>;
using FArray=py::array_t<float,py::array::c_style|py::array::forcecast>;
template<typename T,size_t K> py::array_t<T> arr(const std::array<T,K>& a){py::array_t<T> o(K); std::copy(a.begin(),a.end(),o.mutable_data());return o;}
double yaw_q(const double*q){return std::atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));}
std::array<float,3> grav(const double*q){return {float(2*(-q[3]*q[1]+q[0]*q[2])),float(-2*(q[3]*q[2]+q[0]*q[1])),float(1-2*(q[0]*q[0]+q[3]*q[3]))};}
py::array_t<double> matrix_q(DArray q){if(q.size()!=4)throw py::value_error("quaternion must have four values");auto p=q.data();double w=p[0],x=p[1],y=p[2],z=p[3];py::array_t<double>o({3,3});double v[]={1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y),2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x),2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)};std::copy(v,v+9,o.mutable_data());return o;}
py::array_t<double> velocity(DArray vel,DArray quat){if(vel.size()<3||quat.size()!=4)throw py::value_error("invalid velocity/quaternion");const double*q=quat.data();float x=q[1],y=q[2],z=q[3],vx=vel.data()[0],vy=vel.data()[1],vz=vel.data()[2];float dot=x*vx+y*vy+z*vz;float cx=y*vz-z*vy,cy=z*vx-x*vz,cz=x*vy-y*vx;float lx=(2*x)*dot,ly=(2*y)*dot,lz=(2*z)*dot;std::array<double,3> v={vx*(2*q[0]*q[0]-1)-2*q[0]*cx+lx,vy*(2*q[0]*q[0]-1)-2*q[0]*cy+ly,vz*(2*q[0]*q[0]-1)-2*q[0]*cz+lz};return arr(v);}
double pd(double t,double p,double v){double effort=25*(t-p)-.5*v;double maximum=std::abs(v)<20.944?17:std::max(17*(1-(std::abs(v)-20.944)/(42.935-20.944)),0.);return std::clamp(effort,-maximum,maximum);}
struct OrtSessionOwner{
 void*library=nullptr;const OrtApi*api=nullptr;OrtEnv*env=nullptr;OrtSessionOptions*options=nullptr;OrtSession*session=nullptr;OrtMemoryInfo*memory=nullptr;OrtAllocator*allocator=nullptr;std::string input,output,version;
 void check(OrtStatus*s){if(s){std::string e=api->GetErrorMessage(s);api->ReleaseStatus(s);throw std::runtime_error("ONNX Runtime: "+e);}}
 explicit OrtSessionOwner(const std::string&path){try{
  library=dlopen(CONTROL_ORT_LIBRARY,RTLD_NOW|RTLD_LOCAL);if(!library)throw std::runtime_error(std::string("Cannot load native ONNX Runtime: ")+dlerror());
  auto get=reinterpret_cast<const OrtApiBase*(*)()>(dlsym(library,"OrtGetApiBase"));if(!get)throw std::runtime_error("Missing OrtGetApiBase");auto base=get();version=base->GetVersionString();api=base->GetApi(ORT_API_VERSION);if(!api)throw std::runtime_error("ONNX Runtime "+version+" does not support required C API22");
  check(api->CreateEnv(ORT_LOGGING_LEVEL_WARNING,"robocon_cpp",&env));check(api->CreateSessionOptions(&options));check(api->CreateSession(env,path.c_str(),options,&session));check(api->CreateCpuMemoryInfo(OrtArenaAllocator,OrtMemTypeDefault,&memory));check(api->GetAllocatorWithDefaultOptions(&allocator));char*n=nullptr;check(api->SessionGetInputName(session,0,allocator,&n));input=n;allocator->Free(allocator,n);check(api->SessionGetOutputName(session,0,allocator,&n));output=n;allocator->Free(allocator,n);
 }catch(...){close();throw;} }
 void close() noexcept {if(api){if(memory)api->ReleaseMemoryInfo(memory);if(session)api->ReleaseSession(session);if(options)api->ReleaseSessionOptions(options);if(env)api->ReleaseEnv(env);}if(library)dlclose(library);library=nullptr;api=nullptr;env=nullptr;options=nullptr;session=nullptr;memory=nullptr;}
 ~OrtSessionOwner(){close();}
 py::array_t<float> run(float*history){
  int64_t shape[]={1,HIST*OBS};OrtValue*in=nullptr,*out=nullptr;check(api->CreateTensorWithDataAsOrtValue(memory,history,HIST*OBS*sizeof(float),shape,2,ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT,&in));
  const char*ins[]={input.c_str()},*outs[]={output.c_str()};const OrtValue*values[]={in};
  OrtStatus*status=api->Run(session,nullptr,ins,values,1,outs,1,&out);api->ReleaseValue(in);check(status);
  try{OrtTensorTypeAndShapeInfo*info=nullptr;check(api->GetTensorTypeAndShape(out,&info));size_t size=0;ONNXTensorElementDataType kind;check(api->GetTensorShapeElementCount(info,&size));check(api->GetTensorElementType(info,&kind));api->ReleaseTensorTypeAndShapeInfo(info);if(size!=N||kind!=ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)throw std::runtime_error("policy returned an invalid action shape/type");void*raw=nullptr;check(api->GetTensorMutableData(out,&raw));py::array_t<float>result(N);auto*f=static_cast<float*>(raw);for(int i=0;i<N;i++){if(!std::isfinite(f[i]))throw std::runtime_error("policy returned an invalid action");result.mutable_data()[i]=f[i];}api->ReleaseValue(out);return result;}catch(...){if(out)api->ReleaseValue(out);throw;}
 }
};
class SdogPolicy{
 public:
 py::object model,data,mujoco;std::unique_ptr<OrtSessionOwner>session;std::string input_name;int root_joint,qpos_adr,dof_adr,base_id,belly_id;py::array_t<int>joint_ids,actuator_ids,qpos_ids,qvel_ids;py::array_t<float>action,defaults;py::object history=py::none(),last_yaw=py::none();int step_index=0;mjModel*m;mjData*d;
 SdogPolicy(py::object mod,py::object dat,py::object path):model(mod),data(dat),mujoco(py::module_::import("mujoco")),session(std::make_unique<OrtSessionOwner>(py::str(path))),joint_ids(N),actuator_ids(N),qpos_ids(N),qvel_ids(N),action(N),defaults(arr(STAND)){
  m=reinterpret_cast<mjModel*>(mod.attr("_address").cast<uintptr_t>());d=reinterpret_cast<mjData*>(dat.attr("_address").cast<uintptr_t>());if(mj_version()!=mjVERSION_HEADER)throw std::runtime_error("MuJoCo ABI mismatch: native control requires 3.17");
  input_name=session->input;root_joint=mj_name2id(m,mjOBJ_JOINT,"root");base_id=belly_id=mj_name2id(m,mjOBJ_BODY,"base_link");if(root_joint<0||base_id<0)throw py::value_error("missing root/base_link");qpos_adr=m->jnt_qposadr[root_joint];dof_adr=m->jnt_dofadr[root_joint];for(int i=0;i<N;i++){int j=mj_name2id(m,mjOBJ_JOINT,NAMES[i].c_str());auto a=NAMES[i].substr(0,NAMES[i].size()-6);int k=mj_name2id(m,mjOBJ_ACTUATOR,a.c_str());if(j<0||k<0)throw py::value_error("missing S-Dog joint/actuator "+NAMES[i]);joint_ids.mutable_data()[i]=j;actuator_ids.mutable_data()[i]=k;qpos_ids.mutable_data()[i]=m->jnt_qposadr[j];qvel_ids.mutable_data()[i]=m->jnt_dofadr[j];action.mutable_data()[i]=0;}
 }
 // Pointer owners and address metadata are immutable in Python. Public index
 // arrays are detached snapshots; action/default remain mutable but are checked
 // before every native read, including after a Python PRE callback.
 static void validate_vector(const py::array_t<float>& value,const char*name){
  if(!value.dtype().is(py::dtype::of<float>())||value.ndim()!=1||value.shape(0)!=N||!(value.flags()&py::array::c_style))
   throw py::value_error(std::string(name)+" must be a contiguous float32 vector of 12 values");
  for(int i=0;i<N;i++)if(!std::isfinite(value.data()[i]))
   throw py::value_error(std::string(name)+" must contain only finite values");
 }
 void validate_controls()const{validate_vector(action,"action");validate_vector(defaults,"default");}
 static py::array_t<float> owned_vector(FArray value,const char*name){
  validate_vector(value,name);py::array_t<float> result(N);
  std::copy(value.data(),value.data()+N,result.mutable_data());return result;
 }
 static py::array_t<int> index_snapshot(const py::array_t<int>&value){
  py::array_t<int> result(N);std::copy(value.data(),value.data()+N,result.mutable_data());return result;
 }
 void reset(DArray spawn,double yaw){validate_controls();if(spawn.size()!=3)throw py::value_error("spawn must have three values");std::fill(d->qpos,d->qpos+m->nq,0);std::fill(d->qvel,d->qvel+m->nv,0);std::fill(d->ctrl,d->ctrl+m->nu,0);for(int i=0;i<3;i++)d->qpos[qpos_adr+i]=spawn.data()[i];d->qpos[qpos_adr+3]=std::cos(yaw/2);d->qpos[qpos_adr+6]=std::sin(yaw/2);for(int i=0;i<N;i++){d->qpos[qpos_ids.data()[i]]=defaults.data()[i];action.mutable_data()[i]=0;}history=py::none();step_index=0;last_yaw=py::none();mj_forward(m,d);}
 py::array_t<float> observe(FArray command){validate_controls();if(command.size()!=3)throw py::value_error("command must have three values");py::array_t<float>o(OBS);auto*p=o.mutable_data();for(int i=0;i<3;i++)p[i]=d->qvel[dof_adr+3+i];auto g=grav(d->qpos+qpos_adr+3);std::copy(g.begin(),g.end(),p+3);for(int i=0;i<N;i++){p[6+i]=d->qpos[qpos_ids.data()[i]]-defaults.data()[i];p[18+i]=d->qvel[qvel_ids.data()[i]];p[30+i]=action.data()[i];}std::copy(command.data(),command.data()+3,p+42);double phase=2*PI*((step_index%GAIT+GAIT)%GAIT)/GAIT;float vx=command.data()[0],vy=command.data()[1];float planar=std::sqrt(vx*vx+vy*vy);bool moving=planar+std::abs(command.data()[2])>.1f;p[45]=moving?std::sin(phase):0;p[46]=moving?std::cos(phase):0;return o;}
 void infer_step(FArray command,py::object pre,py::object post){auto o=observe(command);py::array_t<float>next({HIST,OBS});auto*p=next.mutable_data();if(history.is_none()){for(int i=0;i<HIST;i++)std::copy(o.data(),o.data()+OBS,p+i*OBS);}else{FArray old(history);if(old.size()!=HIST*OBS)throw py::value_error("invalid observation history shape");std::copy(old.data()+OBS,old.data()+HIST*OBS,p);std::copy(o.data(),o.data()+OBS,p+(HIST-1)*OBS);}history=next;action=session->run(p);validate_controls();std::array<float,N>target;for(int i=0;i<N;i++)target[i]=defaults.data()[i]+SCALE[i]*action.data()[i];for(int k=0;k<10;k++){if(!pre.is_none())pre();validate_controls();for(int i=0;i<N;i++)d->ctrl[actuator_ids.data()[i]]=pd(target[i],d->qpos[qpos_ids.data()[i]],d->qvel[qvel_ids.data()[i]]);mj_step(m,d);if(!post.is_none())post();}++step_index;}
 py::tuple pose(){py::array_t<double>pos(3),q(4);std::copy(d->qpos+qpos_adr,d->qpos+qpos_adr+3,pos.mutable_data());std::copy(d->qpos+qpos_adr+3,d->qpos+qpos_adr+7,q.mutable_data());return py::make_tuple(pos,q,yaw_q(q.data()));}
 py::array_t<double>body_velocity(){py::array_t<double>v(3),q(4);std::copy(d->qvel+dof_adr,d->qvel+dof_adr+3,v.mutable_data());std::copy(d->qpos+qpos_adr+3,d->qpos+qpos_adr+7,q.mutable_data());return velocity(v,q);}
 py::array_t<double>world_velocity(){py::array_t<double>o(3);std::copy(d->qvel+dof_adr,d->qvel+dof_adr+3,o.mutable_data());return o;}
 double yaw_rate(){return d->qvel[dof_adr+5];}
 double yaw_rate_world(){double y=yaw_q(d->qpos+qpos_adr+3);if(last_yaw.is_none()){last_yaw=py::float_(y);return 0;}double dy=std::fmod(y-last_yaw.cast<double>()+PI,2*PI);if(dy<0)dy+=2*PI;last_yaw=py::float_(y);return(dy-PI)/.02;}
 bool fallen(){return d->qpos[qpos_adr+2]<.12||std::abs(grav(d->qpos+qpos_adr+3)[2])<.45;}
 double tilt(){return std::acos(std::clamp(double(std::abs(grav(d->qpos+qpos_adr+3)[2])),-1.,1.))*180/PI;}
 py::array_t<double>base_forward(){double y=yaw_q(d->qpos+qpos_adr+3);return arr(std::array<double,2>{std::cos(y),std::sin(y)});}
};
}
void bind_robot(py::module_&m){
 m.attr("JOINT_NAMES")=py::cast(NAMES);m.attr("STAND")=arr(STAND);m.attr("JOINT_ACTION_SCALE")=arr(SCALE);
 for(auto kv:std::vector<std::pair<std::string,double>>{{"KP",25},{"KD",.5},{"EFFORT_LIMIT",17},{"FULL_TORQUE_SPEED",20.944},{"MAX_JOINT_SPEED",42.935},{"CONTROL_DT",.02},{"SIM_DT",.002},{"GAIT_PERIOD",.6},{"MOVING_COMMAND_THRESHOLD",.1}})m.attr(kv.first.c_str())=kv.second;
 m.attr("DECIMATION")=10;m.attr("HISTORY_LENGTH")=HIST;m.attr("OBS_DIM")=OBS;m.attr("GAIT_STEPS")=GAIT;
 m.def("quat_to_yaw",[](DArray q){if(q.size()!=4)throw py::value_error("quaternion must have four values");return yaw_q(q.data());});m.def("quat_to_matrix",&matrix_q);m.def("projected_gravity",[](DArray q){if(q.size()!=4)throw py::value_error("quaternion must have four values");return arr(grav(q.data()));});m.def("velocity_body",&velocity);
 m.def("pd_control",[](DArray t,DArray p,DArray v){if(t.size()!=p.size()||t.size()!=v.size())throw py::value_error("PD arrays must have equal size");py::array_t<double>o(t.size());for(ssize_t i=0;i<t.size();i++)o.mutable_data()[i]=pd(t.data()[i],p.data()[i],v.data()[i]);return o;});
 auto cls=py::class_<SdogPolicy>(m,"SdogPolicy",py::dynamic_attr());cls.def(py::init<py::object,py::object,py::object>(),py::arg("model"),py::arg("data"),py::arg("policy_path"));
 cls.def("reset",&SdogPolicy::reset,py::arg("spawn"),py::arg("yaw")=0).def("observe",&SdogPolicy::observe).def("infer_step",&SdogPolicy::infer_step,py::arg("command"),py::arg("pre_step")=py::none(),py::arg("post_step")=py::none()).def("pose",&SdogPolicy::pose).def("body_velocity",&SdogPolicy::body_velocity).def("world_velocity",&SdogPolicy::world_velocity).def("yaw_rate",&SdogPolicy::yaw_rate).def("yaw_rate_world",&SdogPolicy::yaw_rate_world).def("fallen",&SdogPolicy::fallen).def("tilt",&SdogPolicy::tilt).def("base_forward",&SdogPolicy::base_forward);
#define RW(x) cls.def_readwrite(#x,&SdogPolicy::x)
 RW(mujoco);RW(input_name);RW(history);RW(step_index);
#define RO(x) cls.def_readonly(#x,&SdogPolicy::x)
 RO(model);RO(data);RO(root_joint);RO(qpos_adr);RO(dof_adr);RO(base_id);RO(belly_id);
#undef RO
#define INDEX(x) cls.def_property_readonly(#x,[](SdogPolicy&s){return SdogPolicy::index_snapshot(s.x);})
 INDEX(joint_ids);INDEX(actuator_ids);INDEX(qpos_ids);INDEX(qvel_ids);
#undef INDEX
 cls.def_property("action",[](SdogPolicy&s){return s.action;},[](SdogPolicy&s,FArray value){s.action=SdogPolicy::owned_vector(value,"action");});
#undef RW
 cls.def_property("default",[](SdogPolicy&s){return s.defaults;},[](SdogPolicy&s,FArray value){s.defaults=SdogPolicy::owned_vector(value,"default");}).def_readwrite("_last_yaw",&SdogPolicy::last_yaw).def_property_readonly("runtime_version",[](SdogPolicy&s){return s.session->version;}).def_property_readonly("backend",[](SdogPolicy&){return "cpp";});
}

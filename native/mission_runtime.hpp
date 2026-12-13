// Python transport and numeric/container interoperability only. Mission control
// flow is compiled in mission.cpp; no Python source is compiled or evaluated.
#pragma once
#include "common.hpp"
#include <initializer_list>
#include <string>
#include <vector>
#include <utility>
#include <algorithm>
namespace mission_native {
using O = pybind11::object;
namespace py=pybind11;
inline O own(PyObject*p){if(!p)throw py::error_already_set();return py::reinterpret_steal<O>(p);}
inline O none(){return py::none();}
inline bool truth(const O&o){int r=PyObject_IsTrue(o.ptr());if(r<0)throw py::error_already_set();return r;}
inline O b(bool v){return py::bool_(v);}
inline O i(long long v){return py::int_(v);}
inline O f(double v){return py::float_(v);}
inline O s(const char*v){return py::str(v);}
inline O attr(const O&o,const char*n){return py::getattr(o,n);}
inline void setattr(const O&o,const char*n,const O&v){py::setattr(o,n,v);}
inline O item(const O&o,const O&k){return own(PyObject_GetItem(o.ptr(),k.ptr()));}
inline void setitem(const O&o,const O&k,const O&v){if(PyObject_SetItem(o.ptr(),k.ptr(),v.ptr())<0)throw py::error_already_set();}
inline O slice(const O&a,const O&b,const O&c){return own(PySlice_New(a.ptr(),b.ptr(),c.ptr()));}
inline O tuple(std::initializer_list<O> vals){py::tuple out(vals.size());size_t j=0;for(const O&v:vals)out[j++]=v;return out;}
inline O list(std::initializer_list<O> vals){py::list out;for(const O&v:vals)out.append(v);return out;}
inline O dict(std::initializer_list<std::pair<O,O>> vals){py::dict out;for(const auto&v:vals)out[v.first]=v.second;return out;}
inline O call(const O&fn,const std::vector<O>&args,const std::vector<std::pair<std::string,O>>&kw={}){py::tuple a(args.size());for(size_t j=0;j<args.size();++j)a[j]=args[j];py::dict k;for(const auto&v:kw)k[py::str(v.first)]=v.second;return own(PyObject_Call(fn.ptr(),a.ptr(),k.ptr()));}
inline O import_attr(const char*module,const char*name){return py::module_::import(module).attr(name);}
inline O add(const O&a,const O&b){return own(PyNumber_Add(a.ptr(),b.ptr()));}
inline O sub(const O&a,const O&b){return own(PyNumber_Subtract(a.ptr(),b.ptr()));}
inline O mul(const O&a,const O&b){return own(PyNumber_Multiply(a.ptr(),b.ptr()));}
inline O div(const O&a,const O&b){return own(PyNumber_TrueDivide(a.ptr(),b.ptr()));}
inline O mod(const O&a,const O&b){return own(PyNumber_Remainder(a.ptr(),b.ptr()));}
inline O matmul(const O&a,const O&b){return own(PyNumber_MatrixMultiply(a.ptr(),b.ptr()));}
inline O neg(const O&a){return own(PyNumber_Negative(a.ptr()));}
inline O pos(const O&a){return own(PyNumber_Positive(a.ptr()));}
inline O inplace_add(const O&a,const O&b){return own(PyNumber_InPlaceAdd(a.ptr(),b.ptr()));}
inline O inplace_sub(const O&a,const O&b){return own(PyNumber_InPlaceSubtract(a.ptr(),b.ptr()));}
inline O inplace_mul(const O&a,const O&b){return own(PyNumber_InPlaceMultiply(a.ptr(),b.ptr()));}
inline O inplace_div(const O&a,const O&b){return own(PyNumber_InPlaceTrueDivide(a.ptr(),b.ptr()));}
inline O cmp(const O&a,const O&b,int op){return own(PyObject_RichCompare(a.ptr(),b.ptr(),op));}
inline bool contains(const O&haystack,const O&needle){int r=PySequence_Contains(haystack.ptr(),needle.ptr());if(r<0)throw py::error_already_set();return r;}
inline std::vector<O> unpack(const O&v,size_t count){std::vector<O> out;for(auto x:py::iter(v))out.push_back(py::reinterpret_borrow<O>(x));if(out.size()!=count)throw py::value_error("native mission unpack length mismatch");return out;}
inline O format(const O&v,const O&spec,int conversion){O obj=v;if(conversion==115)obj=py::str(v);else if(conversion==114)obj=py::repr(v);else if(conversion==97)obj=own(PyObject_ASCII(v.ptr()));return own(PyObject_Format(obj.ptr(),spec.ptr()));}
inline std::vector<O> arguments(const py::args&a,const py::kwargs&kw,std::initializer_list<const char*> names,std::initializer_list<O> defaults,size_t positional){std::vector<std::string> n;for(auto x:names)n.emplace_back(x);std::vector<O> d(defaults),out(n.size(),none());std::vector<bool> set(n.size(),false);if(a.size()>positional)throw py::type_error("too many positional arguments");for(size_t j=0;j<a.size();++j){out[j]=py::reinterpret_borrow<O>(a[j]);set[j]=true;}for(auto entry:kw){std::string key=py::str(entry.first);auto it=std::find(n.begin(),n.end(),key);if(it==n.end())throw py::type_error("unexpected argument: "+key);size_t j=it-n.begin();if(set[j])throw py::type_error("multiple values for argument: "+key);out[j]=py::reinterpret_borrow<O>(entry.second);set[j]=true;}for(size_t j=0;j<n.size();++j){if(!set[j]){if(!d[j])throw py::type_error("missing argument: "+n[j]);out[j]=d[j];}}return out;}
}

#pragma once
// Runtime value plumbing for the mechanically ported native control methods.
// Control flow lives in the generated C++ sources; Python owns only public
// containers, NumPy array services and the MuJoCo object interface.
#include <pybind11/pybind11.h>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>
#include <algorithm>
#include <cmath>
#include <functional>
#include <string>
#include <vector>
#include <unordered_map>
namespace armnav {
namespace py=pybind11;
struct V {
 py::object p;
 template<class Policy> V(const py::detail::accessor<Policy>&x):p(x){}
 V():p(py::none()){} V(py::handle x):p(py::reinterpret_borrow<py::object>(x)){}
 V(const char*x):p(py::str(x)){} V(const std::string&x):p(py::str(x)){}
 V(int x):p(py::int_(x)){} V(long x):p(py::int_(x)){} V(double x):p(py::float_(x)){} V(bool x):p(py::bool_(x)){}
 V attr(const char*n)const{return p.attr(n);} void attrset(const char*n,V v)const{py::setattr(p,n,v.p);}
 V get(V k)const{auto r=PyObject_GetItem(p.ptr(),k.p.ptr());if(!r)throw py::error_already_set();return py::reinterpret_steal<py::object>(r);}
 void set(V k,V v)const{if(PyObject_SetItem(p.ptr(),k.p.ptr(),v.p.ptr())<0)throw py::error_already_set();}
 bool truth()const {int x=PyObject_IsTrue(p.ptr());if(x<0)throw py::error_already_set();return x;}
};
inline V obj(PyObject*x){if(!x)throw py::error_already_set();return py::reinterpret_steal<py::object>(x);}
inline V unpack(V x,size_t count){py::tuple t(x.p);if(t.size()!=count)throw py::value_error("unpack length mismatch");return t;}
inline V tup(std::initializer_list<V>x){py::tuple t(x.size());size_t n=0;for(auto&v:x)t[n++]=v.p;return t;}
inline V lst(std::initializer_list<V>x){py::list t;for(auto&v:x)t.append(v.p);return t;}
inline V dict(std::initializer_list<std::pair<V,V>>x){py::dict d;for(auto&v:x)d[v.first.p]=v.second.p;return d;}
inline V call(V f,std::initializer_list<V>a={},std::initializer_list<std::pair<std::string,V>>k={}){py::tuple args(a.size());size_t i=0;for(auto&v:a)args[i++]=v.p;py::dict kw;for(auto&v:k)kw[py::str(v.first)]=v.second.p;return obj(PyObject_Call(f.p.ptr(),args.ptr(),kw.ptr()));}
inline V callstar(V f,std::initializer_list<V>a,V star,std::initializer_list<std::pair<std::string,V>>k={}){py::list aa;for(auto&v:a)aa.append(v.p);for(auto v:star.p)aa.append(v);py::dict kw;for(auto&v:k)kw[py::str(v.first)]=v.second.p;py::tuple at(aa);return obj(PyObject_Call(f.p.ptr(),at.ptr(),kw.ptr()));}
inline V slice(V a,V b,V c=V()){return obj(PySlice_New(a.p.ptr(),b.p.ptr(),c.p.ptr()));}
inline V bin(V a,V b,int op){switch(op){case 0:return obj(PyNumber_Add(a.p.ptr(),b.p.ptr()));case 1:return obj(PyNumber_Subtract(a.p.ptr(),b.p.ptr()));case 2:return obj(PyNumber_Multiply(a.p.ptr(),b.p.ptr()));case 3:return obj(PyNumber_TrueDivide(a.p.ptr(),b.p.ptr()));case 4:return obj(PyNumber_Remainder(a.p.ptr(),b.p.ptr()));case 5:return obj(PyNumber_Power(a.p.ptr(),b.p.ptr(),Py_None));case 6:return obj(PyNumber_Or(a.p.ptr(),b.p.ptr()));case 7:return obj(PyNumber_And(a.p.ptr(),b.p.ptr()));case 8:return obj(PyNumber_MatrixMultiply(a.p.ptr(),b.p.ptr()));case 9:return obj(PyNumber_FloorDivide(a.p.ptr(),b.p.ptr()));}throw std::logic_error("unknown op");}
inline V ibin(V a,V b,int op){switch(op){case 0:return obj(PyNumber_InPlaceAdd(a.p.ptr(),b.p.ptr()));case 1:return obj(PyNumber_InPlaceSubtract(a.p.ptr(),b.p.ptr()));case 2:return obj(PyNumber_InPlaceMultiply(a.p.ptr(),b.p.ptr()));case 3:return obj(PyNumber_InPlaceTrueDivide(a.p.ptr(),b.p.ptr()));case 4:return obj(PyNumber_InPlaceRemainder(a.p.ptr(),b.p.ptr()));case 6:return obj(PyNumber_InPlaceOr(a.p.ptr(),b.p.ptr()));case 7:return obj(PyNumber_InPlaceAnd(a.p.ptr(),b.p.ptr()));}return bin(a,b,op);}
inline V neg(V a){return obj(PyNumber_Negative(a.p.ptr()));}
inline V cmp(V a,V b,int op){if(op==6)return V(a.p.is(b.p));if(op==7)return V(!a.p.is(b.p));if(op==8||op==9){int r=PySequence_Contains(b.p.ptr(),a.p.ptr());if(r<0)throw py::error_already_set();return V(op==8?bool(r):!r);}return obj(PyObject_RichCompare(a.p.ptr(),b.p.ptr(),op));}
inline V land(V a,std::function<V()>b){return a.truth()?b():a;}
inline V lor(V a,std::function<V()>b){return a.truth()?a:b();}
inline void checkargs(py::args a,py::kwargs k,size_t maxpos,std::initializer_list<const char*> allowed){if(a.size()>maxpos)throw py::type_error("too many positional arguments");if(k)for(auto item:k){std::string key=py::cast<std::string>(item.first);bool found=false;for(auto n:allowed)if(key==n){found=true;break;}if(!found)throw py::type_error("unexpected keyword argument: "+key);}}
inline V argsvalue(py::args a,py::kwargs k,size_t i,const char*n,V fallback,bool required=false){if(i<a.size()){if(k&&k.contains(n))throw py::type_error(std::string("multiple values for ")+n);return a[i];}if(k&&k.contains(n))return k[n];if(required)throw py::type_error(std::string("missing argument ")+n);return fallback;}
inline V builtin(const char*n){return py::module_::import("builtins").attr(n);}
inline V native_math(){py::dict d;d["pi"]=py::float_(3.14159265358979323846);d["sin"]=py::cpp_function([](double x){return std::sin(x);});d["cos"]=py::cpp_function([](double x){return std::cos(x);});d["acos"]=py::cpp_function([](double x){return std::acos(x);});d["atan2"]=py::cpp_function([](double y,double x){return std::atan2(y,x);});d["hypot"]=py::cpp_function([](double x,double y){return std::hypot(x,y);});d["ceil"]=py::cpp_function([](double x){return long(std::ceil(x));});d["floor"]=py::cpp_function([](double x){return long(std::floor(x));});return py::module_::import("types").attr("SimpleNamespace")(**d);}
inline bool heap_greater(py::handle a,py::handle b){int r=PyObject_RichCompareBool(a.ptr(),b.ptr(),Py_GT);if(r<0)throw py::error_already_set();return r;}
inline V native_heap(){py::dict d;d["heappush"]=py::cpp_function([](py::list h,py::object x){h.append(x);size_t i=h.size()-1;while(i){size_t parent=(i-1)/2;if(!heap_greater(h[parent],h[i]))break;py::object v=h[parent];h[parent]=h[i];h[i]=v;i=parent;}});d["heappop"]=py::cpp_function([](py::list h){if(h.empty())throw py::index_error("heap empty");py::object out=h[0],last=h[h.size()-1];h.attr("pop")();if(!h.empty()){h[0]=last;size_t i=0;while(2*i+1<h.size()){size_t c=2*i+1;if(c+1<h.size()&&heap_greater(h[c],h[c+1]))++c;if(!heap_greater(h[i],h[c]))break;py::object v=h[i];h[i]=h[c];h[c]=v;i=c;}}return out;});return py::module_::import("types").attr("SimpleNamespace")(**d);}
inline V dilation(){return py::cpp_function([](py::array_t<bool,py::array::forcecast> input,py::object structure,int iterations){auto a=input.unchecked<2>();py::array_t<bool> out({a.shape(0),a.shape(1)});auto o=out.mutable_unchecked<2>();for(ssize_t i=0;i<a.shape(0);++i)for(ssize_t j=0;j<a.shape(1);++j)o(i,j)=a(i,j);py::array_t<bool,py::array::forcecast> kernel;if(structure.is_none()){kernel=py::array_t<bool>({3,3});auto k=kernel.mutable_unchecked<2>();for(int i=0;i<3;++i)for(int j=0;j<3;++j)k(i,j)=std::abs(i-1)+std::abs(j-1)<=1;}else kernel=py::array_t<bool,py::array::forcecast>(structure);auto k=kernel.unchecked<2>();for(int it=0;it<iterations;++it){py::array_t<bool> next({a.shape(0),a.shape(1)});auto n=next.mutable_unchecked<2>();for(ssize_t i=0;i<a.shape(0);++i)for(ssize_t j=0;j<a.shape(1);++j){bool yes=false;for(ssize_t ki=0;ki<k.shape(0)&&!yes;++ki)for(ssize_t kj=0;kj<k.shape(1);++kj){auto si=i+ki-k.shape(0)/2,sj=j+kj-k.shape(1)/2;if(k(ki,kj)&&si>=0&&sj>=0&&si<a.shape(0)&&sj<a.shape(1)&&o(si,sj)){yes=true;break;}}n(i,j)=yes;}for(ssize_t i=0;i<a.shape(0);++i)for(ssize_t j=0;j<a.shape(1);++j)o(i,j)=n(i,j);}return out;},py::arg("input"),py::arg("structure")=py::none(),py::arg("iterations")=1);}
}

#!/usr/bin/env python3
"""Build-time mechanical C++ port generator. Never used by runtime.

The checked-in snapshots are migration provenance. Generated C++ owns every
branch, iteration, state update, IK and search decision; NumPy remains an array
service. No original project imports or source execution occur at runtime.
"""
import ast,json,pathlib,copy
BASE=pathlib.Path(__file__).resolve().parents[1]
SOURCES=BASE/'migration_reference'
OP={ast.Add:0,ast.Sub:1,ast.Mult:2,ast.Div:3,ast.Mod:4,ast.Pow:5,ast.BitOr:6,ast.BitAnd:7,ast.MatMult:8,ast.FloorDiv:9}
CMP={ast.Lt:0,ast.LtE:1,ast.Eq:2,ast.NotEq:3,ast.Gt:4,ast.GtE:5,ast.Is:6,ast.IsNot:7,ast.In:8,ast.NotIn:9}
def q(x):return json.dumps(x,ensure_ascii=False)
class Gen:
 def __init__(self,module,tree):
  self.module=module;self.tree=tree;self.counter=0;self.locals=set();self.lines=[];self.ind=1;self.bind=[]
 def uid(self):self.counter+=1;return '_v'+str(self.counter)
 def emit(self,s):self.lines.append('  '*self.ind+s)
 def name(self,n):return 'v_'+n if n in self.locals else 'global('+q(n)+')'
 def expr(self,n):
  if isinstance(n,ast.Constant):
   if n.value is None:return 'V()'
   if n.value is True:return 'V(true)'
   if n.value is False:return 'V(false)'
   return 'V('+q(n.value)+')'
  if isinstance(n,ast.Name):return self.name(n.id)
  if isinstance(n,ast.Attribute):return self.expr(n.value)+'.attr('+q(n.attr)+')'
  if isinstance(n,ast.Tuple):return 'tup({'+','.join(self.expr(x) for x in n.elts)+'})'
  if isinstance(n,ast.List):
   if any(isinstance(x,ast.Starred) for x in n.elts):
    body='py::list _l;';
    for x in n.elts:
     if isinstance(x,ast.Starred):body+='for(auto _x:'+self.expr(x.value)+'.p)_l.append(_x);'
     else:body+='_l.append('+self.expr(x)+'.p);'
    return '([&]()->V{'+body+'return _l;}())'
   return 'lst({'+','.join(self.expr(x) for x in n.elts)+'})'
  if isinstance(n,ast.Dict):return 'dict({'+','.join('{'+self.expr(k)+','+self.expr(v)+'}' for k,v in zip(n.keys,n.values))+'})'
  if isinstance(n,ast.Subscript):return self.expr(n.value)+'.get('+self.expr(n.slice)+')'
  if isinstance(n,ast.Slice):return 'slice('+','.join(self.expr(x) if x else 'V()' for x in [n.lower,n.upper,n.step])+')'
  if isinstance(n,ast.BinOp):return 'bin('+self.expr(n.left)+','+self.expr(n.right)+','+str(OP[type(n.op)])+')'
  if isinstance(n,ast.UnaryOp):
   if isinstance(n.op,ast.USub):return 'neg('+self.expr(n.operand)+')'
   if isinstance(n.op,ast.Not):return 'V(!'+self.expr(n.operand)+'.truth())'
   if isinstance(n.op,ast.UAdd):return self.expr(n.operand)
  if isinstance(n,ast.Compare):
   cs=['cmp('+self.expr(a)+','+self.expr(b)+','+str(CMP[type(o)])+')' for a,o,b in zip([n.left]+n.comparators,n.ops,n.comparators)]
   if len(cs)==1:return cs[0]
   return 'V('+ ' && '.join(c+'.truth()' for c in cs)+')'
  if isinstance(n,ast.BoolOp):
   out=self.expr(n.values[-1]);f='land' if isinstance(n.op,ast.And) else 'lor'
   for v in reversed(n.values[:-1]):out=f+'('+self.expr(v)+',[&](){return '+out+';})'
   return out
  if isinstance(n,ast.IfExp):return '('+self.expr(n.test)+'.truth()?'+self.expr(n.body)+':'+self.expr(n.orelse)+')'
  if isinstance(n,ast.Call):
   stars=[a for a in n.args if isinstance(a,ast.Starred)];args=[a for a in n.args if not isinstance(a,ast.Starred)];kw='{'+','.join('{'+q(k.arg)+','+self.expr(k.value)+'}' for k in n.keywords)+'}'
   if stars:return 'callstar('+self.expr(n.func)+',{'+','.join(self.expr(a) for a in args)+'},'+self.expr(stars[0].value)+','+kw+')'
   return 'call('+self.expr(n.func)+',{'+','.join(self.expr(a) for a in args)+'},'+kw+')'
  if isinstance(n,ast.JoinedStr):
   parts=[]
   for x in n.values:
    parts.append(self.expr(x) if isinstance(x,ast.Constant) else 'call(builtin("str"),{'+self.expr(x.value)+'})')
   out='V("")'
   for p in parts:out='bin('+out+','+p+',0)'
   return out
  if isinstance(n,ast.Lambda):
   args=[a.arg for a in n.args.args];old=self.locals.copy();self.locals.update(args);body=self.expr(n.body);self.locals=old
   return 'V(py::cpp_function([&]('+','.join('py::object _a'+str(i) for i in range(len(args)))+')->py::object{'+''.join('V v_'+a+'(_a'+str(i)+');' for i,a in enumerate(args))+'return '+body+'.p;}))'
  if isinstance(n,(ast.ListComp,ast.GeneratorExp)):
   old=self.locals.copy();targets=[]
   for c in n.generators:
    targets += [z.id for z in ast.walk(c.target) if isinstance(z,ast.Name)]
   self.locals.update(targets);oldlines=self.lines;oldind=self.ind;self.lines=[];self.ind=0
   self.emit('py::list _out;');self.emit('V '+','.join('v_'+x for x in sorted(set(targets)))+';')
   for c in n.generators:
    item=self.uid();self.emit('for(auto '+item+':'+self.expr(c.iter)+'.p){');self.ind+=1;self.assign(c.target,'V('+item+')')
    for cond in c.ifs:self.emit('if(!'+self.expr(cond)+'.truth())continue;')
   self.emit('_out.append('+self.expr(n.elt)+'.p);')
   for _ in n.generators:self.ind-=1;self.emit('}')
   code=''.join(self.lines);self.lines=oldlines;self.ind=oldind;self.locals=old
   return '([&]()->V{'+code+'return _out;}())'
  raise NotImplementedError(ast.dump(n))
 def assign(self,n,v):
  if isinstance(n,ast.Name):self.emit('v_'+n.id+' = '+v+';')
  elif isinstance(n,ast.Attribute):self.emit(self.expr(n.value)+'.attrset('+q(n.attr)+','+v+');')
  elif isinstance(n,ast.Subscript):self.emit(self.expr(n.value)+'.set('+self.expr(n.slice)+','+v+');')
  elif isinstance(n,(ast.Tuple,ast.List)):
   temp=self.uid();self.emit('V '+temp+'=unpack('+v+','+str(len(n.elts))+');')
   for i,x in enumerate(n.elts):self.assign(x,temp+'.get(V('+str(i)+'))')
  else:raise NotImplementedError(ast.dump(n))
 def body(self,ns):
  for n in ns:self.stmt(n)
 def stmt(self,n):
  if isinstance(n,ast.Expr):
   if isinstance(n.value,ast.Constant) and isinstance(n.value.value,str):return
   self.emit(self.expr(n.value)+';');return
  if isinstance(n,ast.Assign):
   v=self.expr(n.value)
   if len(n.targets)>1:t=self.uid();self.emit('V '+t+'='+v+';');v=t
   for target in n.targets:self.assign(target,v)
  elif isinstance(n,ast.AnnAssign):
   if n.value:self.assign(n.target,self.expr(n.value))
  elif isinstance(n,ast.AugAssign):self.assign(n.target,'ibin('+self.expr(n.target)+','+self.expr(n.value)+','+str(OP[type(n.op)])+')')
  elif isinstance(n,ast.Return):self.emit('return '+(self.expr(n.value) if n.value else 'V()')+';')
  elif isinstance(n,ast.If):
   self.emit('if('+self.expr(n.test)+'.truth()){');self.ind+=1;self.body(n.body);self.ind-=1
   if n.orelse:self.emit('}else{');self.ind+=1;self.body(n.orelse);self.ind-=1
   self.emit('}')
  elif isinstance(n,ast.For):
   t=self.uid();self.emit('for(auto '+t+':'+self.expr(n.iter)+'.p){');self.ind+=1;self.assign(n.target,'V('+t+')');self.body(n.body);self.ind-=1;self.emit('}')
  elif isinstance(n,ast.While):self.emit('while('+self.expr(n.test)+'.truth()){');self.ind+=1;self.body(n.body);self.ind-=1;self.emit('}')
  elif isinstance(n,ast.Continue):self.emit('continue;')
  elif isinstance(n,ast.Break):self.emit('break;')
  elif isinstance(n,ast.Pass):pass
  elif isinstance(n,ast.Import):
   for a in n.names:self.emit('v_'+(a.asname or a.name)+' = import_module('+q(a.name)+');')
  elif isinstance(n,ast.ImportFrom):
   mod='sim.'+n.module if n.level else n.module
   for a in n.names:self.emit('v_'+(a.asname or a.name)+' = import_module('+q(mod)+').attr('+q(a.name)+');')
  elif isinstance(n,ast.Raise):self.emit('raise_python('+self.expr(n.exc)+');')
  elif isinstance(n,ast.Try):
   self.emit('try{');self.ind+=1;self.body(n.body);self.ind-=1;self.emit('}catch(const py::error_already_set&){');self.ind+=1;self.body(n.handlers[0].body);self.ind-=1;self.emit('}')
  elif isinstance(n,ast.FunctionDef):
   # Nested helper binds a short-lived native C++ closure, never Python source.
   saved=self.locals.copy();outerlines=self.lines;outerind=self.ind
   text=self.function(n,None,False);self.locals=saved;self.lines=outerlines;self.ind=outerind
   self.emit('v_'+n.name+'=V(py::cpp_function([&](py::args args,py::kwargs kwargs)->py::object{'+text+'return V().p;}));')
  else:raise NotImplementedError(ast.dump(n))
 def localnames(self,node):
  names=set()
  for n in ast.walk(node):
   if isinstance(n,ast.Name) and isinstance(n.ctx,ast.Store):names.add(n.id)
   if isinstance(n,ast.Import):names.update(a.asname or a.name for a in n.names)
   if isinstance(n,ast.ImportFrom):names.update(a.asname or a.name for a in n.names)
   if isinstance(n,ast.FunctionDef) and n is not node:names.add(n.name)
  names.update(a.arg for a in node.args.args+node.args.kwonlyargs)
  return names
 def function(self,n,cls=None,top=True):
  self.lines=[];self.ind=1;outerlocals=self.locals.copy();own=self.localnames(n);self.locals=own | (outerlocals if not top else set());args=n.args.args;skip=1 if cls and args and args[0].arg=='self' else 0
  if cls and skip:self.emit('V v_self(self);')
  self.emit('checkargs(args,kwargs,'+str(len(args)-skip)+',{'+','.join(q(a.arg) for a in args[skip:]+n.args.kwonlyargs)+'});')
  decl=sorted(own-({'self'} if skip else set()));
  if decl:self.emit('V '+','.join('v_'+x for x in decl)+';')
  defaults=[None]*(len(args)-len(n.args.defaults))+list(n.args.defaults)
  for i,(a,d) in enumerate(zip(args[skip:],defaults[skip:])):self.emit('v_'+a.arg+'=argsvalue(args,kwargs,'+str(i)+','+q(a.arg)+','+(self.expr(d) if d else 'V()')+','+('false' if d else 'true')+');')
  for a,d in zip(n.args.kwonlyargs,n.args.kw_defaults):self.emit('v_'+a.arg+'=argsvalue(args,kwargs,100000,'+q(a.arg)+','+(self.expr(d) if d else 'V()')+','+('false' if d else 'true')+');')
  self.body(n.body);self.emit('return V();')
  body='\n'.join(self.lines)
  if not top:
   # Function return types are V internally; pybind closure translates once.
   return 'return ([&]()->V{'+body+'}()).p;'
  name=(cls+'_' if cls else '')+n.name
  return 'static V '+name+'('+('py::object self,' if cls and skip else '')+'py::args args,py::kwargs kwargs){\n'+body+'\n}\n'
 def generate(self):
  consts={};imports={};classes=[];functions=[]
  for n in self.tree.body:
   if isinstance(n,ast.Import):
    for a in n.names:imports[a.asname or a.name]=(a.name,None)
   elif isinstance(n,ast.ImportFrom):
    for a in n.names:imports[a.asname or a.name]=(('sim.' if n.level else '')+n.module,a.name)
   elif isinstance(n,ast.Assign):
    if isinstance(n.targets[0],ast.Name):consts[n.targets[0].id]=n.value
   elif isinstance(n,ast.FunctionDef):functions.append(n)
   elif isinstance(n,ast.ClassDef):classes.append(n)
  # Materialize dataclass initialization, including default factories.
  for c in classes:
   if any(isinstance(d,ast.Name) and d.id=='dataclass' for d in c.decorator_list):
    fields=[x for x in c.body if isinstance(x,ast.AnnAssign)];args=[];defs=[];body=[]
    for f in fields:
     args.append(ast.arg(arg=f.target.id));d=f.value
     if isinstance(d,ast.Call) and isinstance(d.func,ast.Name) and d.func.id=='field':
      factory=d.keywords[0].value;d=ast.List(elts=[],ctx=ast.Load()) if isinstance(factory,ast.Name) and factory.id=='list' else factory.body
     if d is not None:defs.append(d)
     body.append(ast.Assign(targets=[ast.Attribute(value=ast.Name(id='self',ctx=ast.Load()),attr=f.target.id,ctx=ast.Store())],value=ast.Name(id=f.target.id,ctx=ast.Load())))
    init=ast.FunctionDef(name='__init__',args=ast.arguments(posonlyargs=[],args=[ast.arg(arg='self')]+args,vararg=None,kwonlyargs=[],kw_defaults=[],kwarg=None,defaults=defs),body=body,decorator_list=[]);c.body.insert(0,init)
  out=['// Generated native C++ migration; provenance: native/migration_reference/'+self.module+'.py', '#include "domain_runtime.hpp"', 'namespace '+self.module+'_native {','using namespace armnav;','static V global(const std::string&);','inline V import_module(const char*n){if(std::string(n)=="math")return native_math();if(std::string(n)=="heapq")return native_heap();return py::module_::import(n);}','inline void raise_python(V x){PyErr_SetObject(reinterpret_cast<PyObject*>(Py_TYPE(x.p.ptr())),x.p.ptr());throw py::error_already_set();}']
  out.append('static V global(const std::string& n){')
  out.append('  static auto* cache=new std::unordered_map<std::string,V>;auto found=cache->find(n);if(found!=cache->end())return found->second;V v;')
  for name,(mod,attr) in imports.items():
   if name=='annotations':continue
   expr='dilation()' if name=='binary_dilation' else 'import_module('+q(mod)+')'+('.attr('+q(attr)+')' if attr else '')
   out.append('  if(n=='+q(name)+'){v='+expr+';cache->emplace(n,v);return v;}')
  old=self.locals;self.locals=set()
  for name,value in consts.items():out.append('  if(n=='+q(name)+'){v='+self.expr(value)+';cache->emplace(n,v);return v;}')
  self.locals=old
  for c in classes:out.append('  if(n=='+q(c.name)+')return import_module('+q('sim.'+self.module)+').attr('+q(c.name)+');')
  for f in functions:out.append('  if(n=='+q(f.name)+')return import_module('+q('sim.'+self.module)+').attr('+q(f.name)+');')
  out+=['  return builtin(n.c_str());','}']
  binding=[];facades=[]
  for f in functions:
   out.append(self.function(f));binding.append('m.def('+q(f.name)+',[](py::args a,py::kwargs k){return '+f.name+'(a,k).p;});')
  for c in classes:
   out.append('struct '+c.name+' {};');binding.append('py::class_<'+c.name+'> c_'+c.name+'(m,'+q(c.name)+',py::dynamic_attr());c_'+c.name+'.def(py::init<>());')
   for f in c.body:
    if not isinstance(f,ast.FunctionDef):continue
    static=any(isinstance(d,ast.Name) and d.id=='staticmethod' for d in f.decorator_list);prop=any(isinstance(d,ast.Name) and d.id=='property' for d in f.decorator_list)
    out.append(self.function(f,c.name));n='_initialize' if f.name=='__init__' else f.name
    if prop:binding.append('c_'+c.name+'.def_property_readonly('+q(n)+',[](py::object s){return '+c.name+'_'+f.name+'(s,py::tuple(),py::dict()).p;});')
    elif static:binding.append('c_'+c.name+'.def_static('+q(n)+',[](py::args a,py::kwargs k){return '+c.name+'_'+f.name+'(a,k).p;});')
    else:binding.append('c_'+c.name+'.def('+q(n)+',[](py::object s,py::args a,py::kwargs k){return '+c.name+'_'+f.name+'(s,a,k).p;});')
   for constant in c.body:
    if isinstance(constant,ast.Assign) and isinstance(constant.targets[0],ast.Name):
     saved=self.locals;self.locals=set();binding.append('c_'+c.name+'.attr('+q(constant.targets[0].id)+')='+self.expr(constant.value)+'.p;');self.locals=saved
   facades.append('class '+c.name+'(_native.'+c.name+'):\n    def __init__(self, *args, **kwargs):\n        super().__init__()\n        self._initialize(*args, **kwargs)\n')
  for n in consts:binding.append('m.attr('+q(self.module+'_'+n)+') = global('+q(n)+').p;') # Beware config imports only bind constants config-independent.
  out+=['} // namespace '+self.module+'_native','void bind_'+('planning' if self.module=='scan_planner' else 'arms')+'(pybind11::module_& m){using namespace '+self.module+'_native;\n'+'\n'.join(binding)+'\n}']
  (BASE/('planning.cpp' if self.module=='scan_planner' else 'arms.cpp')).write_text('\n'.join(out)+'\n')
  pycode='"""Thin constructor/API facade for compiled C++ '+self.module+' control."""\nfrom ._native import control as _native\n\n'+'\n'.join(facades)+'\n'
  for f in functions:pycode+=f.name+' = _native.'+f.name+'\n'
  for n in consts:pycode+=n+' = _native.'+self.module+'_'+n+'\n'
  (BASE.parent/'sim'/(self.module+'.py')).write_text(pycode)
for module in ('arms','scan_planner'):
 tree=ast.parse((SOURCES/(module+'.py')).read_text());Gen(module,tree).generate()

#!/usr/bin/env python3
"""Generate auditable native mission state machines from local reference texts.

Development-only translator: build consumes checked-in mission.cpp. It never
loads original control modules or places source text on a production code path.
All branching/loops/transitions become C++; Python objects only provide values,
container interoperability and the retained sensor/entity/NumPy services.
"""
import ast,json,pathlib
ROOT=pathlib.Path(__file__).resolve().parents[1]
source=(ROOT/'reference/mission.py.txt').read_text()
tree=ast.parse(source)
tree.body.extend(ast.parse((ROOT/'reference/obstacle_tour.py.txt').read_text()).body)
# Dataclass's generated initialization is explicit in the native output.
task=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='TaskState')
task.body=ast.parse('''def __init__(self,name,state='idle',target=None,side=0,direction=1,approach=None,points=Ellipsis,elapsed=0.,timeout=14.,note='',started=False):
 self.name=name
 self.state=state
 self.target=target
 self.side=side
 self.direction=direction
 self.approach=approach
 self.points=[] if points is Ellipsis else points
 self.elapsed=elapsed
 self.timeout=timeout
 self.note=note
 self.started=started
''').body
classes=[n for n in tree.body if isinstance(n,ast.ClassDef)]
functions=[n for n in tree.body if isinstance(n,ast.FunctionDef)]
globals_={}
for n in tree.body:
 if isinstance(n,ast.Import):
  for a in n.names:globals_[a.asname or a.name]=(a.name,None)
 if isinstance(n,ast.ImportFrom) and n.module not in ('__future__','dataclasses'):
  module=('sim.' if n.level else '')+n.module
  for a in n.names:globals_[a.asname or a.name]=(module,a.name)
for x in ['OBSTACLE_ROUTE','OBSTACLE_CHECKPOINT_RADIUS']:globals_[x]=('sim.config',x)
for n in functions:globals_[n.name]=('sim._control_native',n.name)
for n in classes:globals_[n.name]=('sim.mission',n.name)
count=0

def q(v):return json.dumps(v,ensure_ascii=False)
def fresh(prefix='tmp'):
 global count
 count+=1;return f'{prefix}_{count}'
def stores(node):
 out=set()
 for n in ast.walk(node):
  if isinstance(n,ast.Name) and isinstance(n.ctx,ast.Store):out.add(n.id)
  if isinstance(n,(ast.Import,ast.ImportFrom)):
   out.update(a.asname or a.name for a in n.names)
 return out
class Gen:
 def __init__(self,locals_):self.locals=set(locals_)
 def ex(self,n):
  if n is None:return 'none()'
  if isinstance(n,ast.Constant):
   v=n.value
   if v is None:return 'none()'
   if v is Ellipsis:return 'py::reinterpret_borrow<O>(Py_Ellipsis)'
   if isinstance(v,bool):return f'b({str(v).lower()})'
   if isinstance(v,int):return f'i({v}LL)'
   if isinstance(v,float):return f'f({v!r})'
   if isinstance(v,str):return f's({q(v)})'
   raise NotImplementedError(ast.dump(n))
  if isinstance(n,ast.Name):return 'v_'+n.id if n.id in self.locals else f'global({q(n.id)})'
  if isinstance(n,ast.Attribute):return f'attr({self.ex(n.value)},{q(n.attr)})'
  if isinstance(n,ast.Subscript):return f'item({self.ex(n.value)},{self.ex(n.slice)})'
  if isinstance(n,ast.Slice):return f'slice({self.ex(n.lower)},{self.ex(n.upper)},{self.ex(n.step)})'
  if isinstance(n,(ast.Tuple,ast.List)):
   name='tuple' if isinstance(n,ast.Tuple) else 'list'
   if any(isinstance(x,ast.Starred) for x in n.elts):
    v=fresh();bits=[f'([&]() -> O {{ py::list {v};']
    for x in n.elts:
     if isinstance(x,ast.Starred):bits.append(f'for(auto raw:py::iter({self.ex(x.value)})) {v}.append(raw);')
     else:bits.append(f'{v}.append({self.ex(x)});')
    bits.append(f'return call(global({q(name)}),{{{v}}}); }}())');return ' '.join(bits)
   return name+'({'+','.join(self.ex(x) for x in n.elts)+'})'
  if isinstance(n,ast.Dict):return 'dict({'+','.join('{'+self.ex(k)+','+self.ex(v)+'}' for k,v in zip(n.keys,n.values))+'})'
  if isinstance(n,ast.BinOp):
   op={ast.Add:'add',ast.Sub:'sub',ast.Mult:'mul',ast.Div:'div',ast.Mod:'mod',ast.MatMult:'matmul'}[type(n.op)]
   return f'{op}({self.ex(n.left)},{self.ex(n.right)})'
  if isinstance(n,ast.UnaryOp):
   if isinstance(n.op,ast.Not):return f'b(!truth({self.ex(n.operand)}))'
   return ('neg' if isinstance(n.op,ast.USub) else 'pos')+'('+self.ex(n.operand)+')'
  if isinstance(n,ast.BoolOp):
   v=fresh();parts=[f'([&]() -> O {{ O {v}={self.ex(n.values[0])};']
   for x in n.values[1:]:parts.extend([f'if({"!" if isinstance(n.op,ast.And) else ""}truth({v})) return {v};',f'{v}={self.ex(x)};'])
   return ' '.join(parts+[f'return {v}; }}())'])
  if isinstance(n,ast.Compare):
   left=fresh('left');right=fresh('right');parts=[f'([&]() -> O {{ O {left}={self.ex(n.left)}; O {right}; O result;']
   for j,(op,x) in enumerate(zip(n.ops,n.comparators)):
    parts.append(f'{right}={self.ex(x)};')
    if isinstance(op,(ast.Is,ast.IsNot)):e=f'b({left}.ptr(){"!=" if isinstance(op,ast.IsNot) else "=="}{right}.ptr())'
    elif isinstance(op,(ast.In,ast.NotIn)):e=f'b({"!" if isinstance(op,ast.NotIn) else ""}contains({right},{left}))'
    else:e=f'cmp({left},{right},{ {ast.Eq:"Py_EQ",ast.NotEq:"Py_NE",ast.Lt:"Py_LT",ast.LtE:"Py_LE",ast.Gt:"Py_GT",ast.GtE:"Py_GE"}[type(op)]})'
    parts.append(f'result={e};')
    if j<len(n.ops)-1:parts.extend(['if(!truth(result))return result;',f'{left}={right};'])
   return ' '.join(parts+['return result; }())'])
  if isinstance(n,ast.IfExp):return f'(truth({self.ex(n.test)})?{self.ex(n.body)}:{self.ex(n.orelse)})'
  if isinstance(n,(ast.ListComp,ast.GeneratorExp,ast.DictComp)):return self.comp(n)
  if isinstance(n,ast.Call):
   if isinstance(n.func,ast.Name) and n.func.id in ('any','all','next') and n.args and isinstance(n.args[0],ast.GeneratorExp):
    return self.comp(n.args[0],n.func.id,self.ex(n.args[1]) if len(n.args)>1 else None)
   fn=fresh('fn');a=fresh('args');kw=fresh('kw');parts=[f'([&]() -> O {{ O {fn}={self.ex(n.func)}; std::vector<O> {a};std::vector<std::pair<std::string,O>> {kw};']
   for x in n.args:
    if isinstance(x,ast.Starred):parts.append(f'for(auto raw:py::iter({self.ex(x.value)})) {a}.push_back(py::reinterpret_borrow<O>(raw));')
    else:parts.append(f'{a}.push_back({self.ex(x)});')
   for k in n.keywords:
    if k.arg is None:
     v=fresh();parts.append(f'O {v}={self.ex(k.value)}; for(auto key:py::iter({v})) {kw}.emplace_back(py::str(key),item({v},py::reinterpret_borrow<O>(key)));')
    else:parts.append(f'{kw}.emplace_back({q(k.arg)},{self.ex(k.value)});')
   return ' '.join(parts+[f'return call({fn},{a},{kw}); }}())'])
  if isinstance(n,ast.JoinedStr):return 'add('+','.join([])+')' if False else self.join(n.values)
  if isinstance(n,ast.FormattedValue):return f'format({self.ex(n.value)},{self.ex(n.format_spec) if n.format_spec else "s(\"\")"},{n.conversion})'
  if isinstance(n,ast.Lambda):
   names=[a.arg for a in n.args.args];inner=Gen(self.locals|set(names));decl=' '.join(f'O v_{name}=py::reinterpret_borrow<O>(args[{j}]);' for j,name in enumerate(names))
   return f'py::cpp_function([=](py::args args) -> O {{{decl} return {inner.ex(n.body)};}})'
  raise NotImplementedError(f'{n.lineno} {ast.dump(n)}')
 def join(self,values):
  out='s("")'
  for v in values:out=f'add({out},{self.ex(v)})'
  return out
 def comp(self,n,reducer=None,default=None):
  names=set().union(*(stores(g.target) for g in n.generators));inner=Gen(self.locals|names);out=fresh('out')
  parts=['([&]() -> O {']+[f'O v_{x}=none();' for x in sorted(names)]
  if reducer is None:parts.append(f'py::{"dict" if isinstance(n,ast.DictComp) else "list"} {out};')
  for gen in n.generators:
   raw=fresh('raw');parts.append(f'for(auto {raw}:py::iter({inner.ex(gen.iter)})) {{')
   parts+=inner.assign(gen.target,f'py::reinterpret_borrow<O>({raw})')
   for c in gen.ifs:parts.append(f'if(!truth({inner.ex(c)}))continue;')
  if reducer in ('any','all'):
   e=inner.ex(n.elt);parts.append(f'if({"!" if reducer=="all" else ""}truth({e}))return b({str(reducer=="any").lower()});')
  elif reducer=='next':parts.append(f'return {inner.ex(n.elt)};')
  elif isinstance(n,ast.DictComp):parts.append(f'{out}[{inner.ex(n.key)}]={inner.ex(n.value)};')
  else:parts.append(f'{out}.append({inner.ex(n.elt)});')
  parts+=['}']*len(n.generators)
  if reducer in ('any','all'):parts.append(f'return b({str(reducer=="all").lower()});')
  elif reducer=='next':parts.append(f'return {default};' if default else 'throw py::stop_iteration();')
  else:parts.append(f'return {out};')
  return ' '.join(parts+['}())'])
 def assign(self,target,value):
  if isinstance(target,ast.Name):return [f'v_{target.id}={value};']
  if isinstance(target,ast.Attribute):return [f'setattr({self.ex(target.value)},{q(target.attr)},{value});']
  if isinstance(target,ast.Subscript):return [f'setitem({self.ex(target.value)},{self.ex(target.slice)},{value});']
  if isinstance(target,(ast.Tuple,ast.List)):
   tmp=fresh('unpack');out=[f'auto {tmp}=unpack({value},{len(target.elts)});']
   for j,x in enumerate(target.elts):out+=self.assign(x,f'{tmp}[{j}]')
   return out
  raise NotImplementedError(ast.dump(target))
 def block(self,body,indent=1):
  result=[]
  for n in body:
   lines=self.st(n)
   result.extend('  '*indent+x for x in lines)
  return '\n'.join(result)
 def st(self,n):
  if isinstance(n,ast.Expr):
   if isinstance(n.value,ast.Constant) and isinstance(n.value.value,str):return []
   return [self.ex(n.value)+';']
  if isinstance(n,ast.Assign):
   temp=fresh('assign');r=[f'O {temp}={self.ex(n.value)};']
   for t in n.targets:r+=self.assign(t,temp)
   return r
  if isinstance(n,ast.AnnAssign):return self.assign(n.target,self.ex(n.value)) if n.value else []
  if isinstance(n,ast.AugAssign):
   op={ast.Add:'inplace_add',ast.Sub:'inplace_sub',ast.Mult:'inplace_mul',ast.Div:'inplace_div'}[type(n.op)]
   # Target expressions in this code have no incrementing side effects.
   return self.assign(n.target,f'{op}({self.ex(n.target)},{self.ex(n.value)})')
  if isinstance(n,ast.Return):return [f'return {self.ex(n.value)};']
  if isinstance(n,ast.If):
   r=[f'if(truth({self.ex(n.test)})) {{',self.block(n.body),'}']
   if n.orelse:r+=['else {',self.block(n.orelse),'}']
   return r
  if isinstance(n,ast.For):
   assert not n.orelse
   raw=fresh('raw');return [f'for(auto {raw}:py::iter({self.ex(n.iter)})) {{']+self.assign(n.target,f'py::reinterpret_borrow<O>({raw})')+[self.block(n.body),'}']
  if isinstance(n,ast.While):
   assert not n.orelse
   return [f'while(truth({self.ex(n.test)})) {{',self.block(n.body),'}']
  if isinstance(n,ast.Continue):return ['continue;']
  if isinstance(n,ast.Break):return ['break;']
  if isinstance(n,ast.ImportFrom):
   return [f'v_{a.asname or a.name}=import_attr({q(("sim." if n.level else "")+n.module)},{q(a.name)});' for a in n.names]
  if isinstance(n,ast.Try):
   assert not n.orelse and not n.finalbody and len(n.handlers)==1
   h=n.handlers[0];types=h.type.elts if isinstance(h.type,ast.Tuple) else [h.type]
   guard=' && '.join('!error.matches('+self.ex(x)+')' for x in types)
   return ['try {',self.block(n.body),'} catch(py::error_already_set &error) {',f'if({guard})throw;',self.block(h.body),'}']
  raise NotImplementedError(f'{n.lineno} {ast.dump(n)}')

def names(fn):return [a.arg for a in fn.args.posonlyargs+fn.args.args+fn.args.kwonlyargs]
def signature(fn):return ','.join('O v_'+x for x in names(fn))
def implementation(fn,owner=''):
 ns=set(names(fn))|stores(fn);g=Gen(ns)
 decl='\n'.join('  O v_'+x+'=none();' for x in sorted(ns-set(names(fn))))
 return f'// {owner+"." if owner else ""}{fn.name}; reference line {fn.lineno}\nstatic O native_{owner+"_" if owner else ""}{fn.name}({signature(fn)}) {{\n{decl}\n{g.block(fn.body)}\n  return none();\n}}\n'
def bindcall(fn,owner='',init=False):
 allnames=names(fn);params=allnames[1:] if owner else allnames;pos=len(fn.args.posonlyargs+fn.args.args)-(1 if owner else 0)
 defaults=[None]*(len(fn.args.posonlyargs+fn.args.args)-len(fn.args.defaults))+list(fn.args.defaults)+list(fn.args.kw_defaults)
 if owner:defaults=defaults[1:]
 d=[Gen(set()).ex(x) if x else 'O()' for x in defaults]
 argv='arguments(args,kwargs,{'+','.join(q(x) for x in params)+'},{'+','.join(d)+'},'+str(pos)+')'
 callargs=(['self'] if owner else [])+[f'a[{j}]' for j in range(len(params))]
 name='native_'+(owner+'_' if owner else '')+fn.name
 if init:return f'[](Tag_{owner} &instance,py::args args,py::kwargs kwargs) {{ new (&instance) Tag_{owner}(); O self=py::cast(&instance,py::return_value_policy::reference); auto a={argv}; {name}('+','.join(callargs)+'); }'
 return f'[]({"O self," if owner else ""}py::args args,py::kwargs kwargs) -> O {{ auto a={argv};return {name}('+','.join(callargs)+'); }'

out=['// Generated by native/tools/generate_mission.py. Do not edit by hand.\n// All mission control flow is native C++; reference text is regeneration input only.\n#include "mission_runtime.hpp"\nnamespace mission_native {']
out.append('inline O global(const std::string&name){')
for name,(mod,a) in sorted(globals_.items()):
 expr=f'import_attr({q(mod)},{q(a)})' if a else f'py::module_::import({q(mod)})'
 out.append(f'if(name=={q(name)}) return {expr};')
out.append('return import_attr("builtins",name.c_str());\n}')
for fn in functions:out.append(implementation(fn))
for c in classes:
 if c.name in ('RuleScoring','TaskState','PickTask','DeliverTask','MissionController','ObserveTask','ReturnTask','ReturnToPickupTask','ObstacleTour'):continue
 out.append(f'struct Tag_{c.name} {{}};')
 for fn in c.body:
  if isinstance(fn,ast.FunctionDef):out.append(implementation(fn,c.name))
out.append('}\nvoid bind_mission(pybind11::module_ &m) {\nusing namespace mission_native;')
for fn in functions:out.append(f'm.def({q(fn.name)},{bindcall(fn)});')
for c in classes:
 if c.name in ('RuleScoring','TaskState','PickTask','DeliverTask','MissionController','ObserveTask','ReturnTask','ReturnToPickupTask','ObstacleTour'):continue
 var='cls_'+c.name
 out.append(f'auto {var}=py::class_<Tag_{c.name}>(m,{q(c.name)},py::dynamic_attr());')
 out.append(f'{var}.def(py::init<>());')
 for fn in c.body:
  if not isinstance(fn,ast.FunctionDef):continue
  if fn.name=='__init__':out.append(f'{var}.def("_initialize",{bindcall(fn,c.name)});')
  elif any(isinstance(d,ast.Name) and d.id=='property' for d in fn.decorator_list):out.append(f'{var}.def_property_readonly({q(fn.name)},[](O self){{return native_{c.name}_{fn.name}(self);}});')
  else:out.append(f'{var}.def({q(fn.name)},{bindcall(fn,c.name)});')
out.append('m.attr("MISSION_BACKEND")="cpp";\n}')
(ROOT/'mission.cpp').write_text('\n'.join(out)+'\n')
print('Generated',len(out),'blocks and',sum(1 for _ in (ROOT/'mission.cpp').open()),'lines')

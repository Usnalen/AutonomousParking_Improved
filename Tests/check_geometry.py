"""Independent numerical check of the C# path geometry (not a Unity runtime test)."""
import math as m, heapq, itertools
pi=m.pi
mod=lambda x:x%(2*pi)
norm=lambda x:(x+pi)%(2*pi)-pi
R=3.6
L=2.2
W=1.15

def advance(p,s,k,g=1):
 x,y,h=p; s*=g; e=h+k*s
 return (x+s*m.cos(h),y+s*m.sin(h),norm(e)) if abs(k)<1e-8 else (x+(m.sin(e)-m.sin(h))/k,y+(m.cos(h)-m.cos(e))/k,norm(e))
def dubins(a,b,d):
 sa,sb,ca,cb,c=m.sin(a),m.sin(b),m.cos(a),m.cos(b),m.cos(a-b)
 for typ in range(6):
  if typ==0:
   v=2+d*d-2*c+2*d*(sa-sb)
   if v<0:continue
   z=m.atan2(cb-ca,d+sa-sb); t,p,q=mod(-a+z),m.sqrt(v),mod(b-z)
  elif typ==1:
   v=2+d*d-2*c+2*d*(-sa+sb)
   if v<0:continue
   z=m.atan2(ca-cb,d-sa+sb);t,p,q=mod(a-z),m.sqrt(v),mod(-b+z)
  elif typ==2:
   v=-2+d*d+2*c+2*d*(sa+sb)
   if v<0:continue
   p=m.sqrt(v);z=m.atan2(-ca-cb,d+sa+sb)-m.atan2(-2,p);t,q=mod(-a+z),mod(-b+z)
  elif typ==3:
   v=d*d-2+2*c-2*d*(sa+sb)
   if v<0:continue
   p=m.sqrt(v);z=m.atan2(ca+cb,d-sa-sb)-m.atan2(2,p);t,q=mod(a-z),mod(b-z)
  elif typ==4:
   v=(6-d*d+2*c+2*d*(sa-sb))/8
   if abs(v)>1:continue
   p=mod(2*pi-m.acos(v));t=mod(a-m.atan2(ca-cb,d-sa+sb)+p/2);q=mod(a-b-t+p)
  else:
   v=(6-d*d+2*c+2*d*(-sa+sb))/8
   if abs(v)>1:continue
   p=mod(2*pi-m.acos(v));t=mod(-a-m.atan2(ca-cb,d+sa-sb)+p/2);q=mod(b-a-t+p)
  yield ['LSL','RSR','LSR','RSL','RLR','LRL'][typ],(t,p,q)
def corners(p,pad=.12):
 x,y,h=p;c,s=m.cos(h),m.sin(h)
 return [(x+u*c-v*s,y+u*s+v*c)for u in(-.13*L-pad,.87*L+pad)for v in(-W/2-pad,W/2+pad)]
def free(p,walls):
 pts=corners(p);x,y,h=p
 if any(not (0<=a<=30 and 0<=b<=18)for a,b in pts):return False
 for a,b,w,l in walls:
  r=[(a,b),(a+w,b),(a,b+l),(a+w,b+l)]
  for u,v in [(1,0),(0,1),(m.cos(h),m.sin(h)),(-m.sin(h),m.cos(h))]:
   x1=[q*u+z*v for q,z in pts];x2=[q*u+z*v for q,z in r]
   if max(x1)<min(x2) or max(x2)<min(x1):break
  else:return False
 return True
def segfree(p,seg,walls):
 l,k,g=seg;n=max(1,m.ceil(l/.13));return all(free(advance(p,l*i/n,k,g),walls)for i in range(1,n+1))
def candidates(p,goal):
 x,y,h=p;dx,dy=goal[0]-x,goal[1]-y;angle=m.atan2(dy,dx)
 for g in [1,-1]:
  off=pi if g<0 else 0
  for kind,ls in dubins(mod(h+off-angle),mod(goal[2]+off-angle),m.hypot(dx,dy)/R):
   path=[(l*R,{'L':1,'R':-1,'S':0}[k]*g/R,g)for k,l in zip(kind,ls)if l*R>.0001]
   end=p
   for s in path:end=advance(end,*s)
   assert m.dist(end[:2],goal[:2])<.001 and abs(norm(end[2]-goal[2]))<.001,(p,goal,kind,end)
   yield path

def connect(p,goal,walls,prev):
 cs=sorted(candidates(p,goal),key=lambda path:sum(s[0]*(1.12 if s[2]<0 else 1)for s in path)+(1.8 if path and prev and prev!=path[0][2] else 0))
 for path in cs:
  q=p
  for s in path:
   if not segfree(q,s,walls):break
   q=advance(q,*s)
  else:return path

def search(start,goal,walls):
 heuristic=lambda p:m.dist(p[:2],goal[:2])+.55*R*abs(norm(p[2]-goal[2]))
 key=lambda p,g:(round(p[0]/.576),round(p[1]/.576),round((p[2]+pi)*36/(2*pi))%36,g)
 if not free(start,walls)or not free(goal,walls):return None,0
 h=[];count=itertools.count();best={key(start,1):0};heapq.heappush(h,(heuristic(start),next(count),0,start,1,[]));expanded=0
 while h and expanded<24000:
  _,_,cost,p,g,path=heapq.heappop(h)
  if cost>best[key(p,g)]+.001:continue
  expanded+=1
  if expanded==1 or expanded%5==0 or heuristic(p)<R*2:
   shot=connect(p,goal,walls,g)
   if shot is not None:return path+shot,expanded
  for gear in [1,-1]:
   for k in [0,1,-1,.5,-.5]:
    seg=(R*.32,k/R,gear)
    if not segfree(p,seg,walls):continue
    q=advance(p,*seg);c=cost+seg[0]*(1.12 if gear<0 else 1)+(1.8 if g and gear!=g else 0)+.08*abs(k);kk=key(q,gear)
    if best.get(kk,1e9)<=c:continue
    best[kk]=c;heapq.heappush(h,(c+1.35*heuristic(q),next(count),c,q,gear,path+[seg]))
 return None,expanded

def execute_profile(start,route,walls):
 # Mirrors the path cursor and bounded speed profile, conservatively using a speed factor of .35.
 p=start; i=0; part=0; speed=0.; ticks=0; last=0; changes=0
 stage=len(route)-1
 while i<len(route) and ticks<16000:
  ticks+=1; l,k,g=route[i]; rem=l-part; j=i+1
  while j<len(route) and route[j][2]==g and j!=stage: rem+=route[j][0];j+=1
  goal=min((4 if g>0 else 2)*.35,m.sqrt(7*rem)*.86)
  new=speed+max(-3.5*.025,min(2*.025,goal-speed)); move=min(rem,(speed+new)*.5*.025)
  if rem<.001:move=rem
  if last and g!=last:assert speed<.0001;changes+=1
  last=g; traveled=move
  while move>1e-10 and i<len(route) and route[i][2]==g:
   ln,c,gear=route[i]; step=min(ln-part,move); p=advance(p,step,c,gear);part+=step;move-=step
   if part>=ln-1e-8:i+=1;part=0
   else:break
  assert free(p,walls)
  speed=0 if rem-traveled<.00001 else new
 assert i==len(route) and speed==0
 return p,ticks,changes

def run():
 import random
 random.seed(12)
 for _ in range(300):
  a=(random.uniform(1,28),random.uniform(1,17),random.uniform(-pi,pi));b=(random.uniform(1,28),random.uniform(1,17),random.uniform(-pi,pi));list(candidates(a,b))
 print('300 random pose pairs: Dubins endpoint equations OK',flush=True)
 garage=[(23,6.18,5.32,.32),(23,10.5,5.32,.32),(28,6.5,.32,4)]
 for name,start,extra in [('open',(4,8.5,0),[]),('corridor',(4,8.5,0),[(9,0,.8,6.4),(9,11.6,.8,6.4)]),('yard',(3,3,pi/4),[(8,5,3,3),(13,11,3.8,2.5),(19,1,2.5,3)]),('added obstacle',(4,8.5,0),[(12,7,2,3)])]:
  walls=garage+extra;goal=(21.4,8.5,pi);route,n=search(start,goal,walls);assert route is not None,name
  route+=[((25.5+.37*L)-21.4,0,-1)];p=start
  for s in route:
   assert segfree(p,s,walls),name;p=advance(p,*s)
  assert all(23<x<28 and 6.5<y<10.5 for x,y in corners(p,0));assert route[-1][2]==-1
  e,ticks,changes=execute_profile(start,route,walls);assert m.dist(e[:2],p[:2])<.001 and abs(norm(e[2]-p[2]))<.001
  print(f'{name}: {n} nodes, {sum(s[0]for s in route):.2f}m, final {p}, no collisions on samples; {ticks*.025:.1f}s speed profile, {changes} gear changes',flush=True)
 assert search((4,8.5,0),(21.4,8.5,pi),garage+[(20,7,4,3)])[0] is None
 print('blocked target: correctly rejected')
if __name__=='__main__':run()

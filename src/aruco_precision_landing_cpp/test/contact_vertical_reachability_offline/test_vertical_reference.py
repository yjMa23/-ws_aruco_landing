"""High precision physical relaxation; no tested binary/solver or failed iterate is used."""
from decimal import Decimal,localcontext
from fractions import Fraction
from itertools import product
from pathlib import Path
import argparse,hashlib,json

D=lambda x:Decimal.from_float(float(x))
def norm(v):return sum(x*x for x in v).sqrt()
def sincos(x):
 sine=x;cosine=Decimal(1);s=x;c=Decimal(1)
 for k in range(1,45):
  s*=-x*x/Decimal((2*k)*(2*k+1));c*=-x*x/Decimal((2*k-1)*(2*k));sine+=s;cosine+=c
 return sine,cosine
def greedy(capacities,rewards,budget):
 value=0
 for capacity,reward in zip(capacities,rewards):
  used=min(max(budget,0),capacity);value+=used*reward;budget-=used
 return value
def vertex_max(capacities,rewards,budget):
 maximum=Fraction(0);n=len(capacities)
 # A box intersected with one halfspace has at most one non-bound variable at a vertex.
 for free in range(n):
  rest=[j for j in range(n) if j!=free]
  for choice in product((0,1),repeat=n-1):
   fixed={j:capacities[j]*bit for j,bit in zip(rest,choice)};remaining=budget-sum(fixed.values())
   if remaining<0:continue
   fixed[free]=min(capacities[free],remaining);maximum=max(maximum,sum(rewards[j]*v for j,v in fixed.items()))
 return maximum
def self_check():
 checked=0
 for n in (1,2):
  weights=[Fraction(w,120) for _ in range(n) for w in (1,2,2,1)]
  rewards=[Fraction(n,20)-Fraction(2*j+f,40) for j in range(n) for f in (0,1,1,2)]
  capacities=[w*20 for w in weights]
  for budget in [Fraction(0),Fraction(1,17),sum(capacities)/3,sum(capacities)*Fraction(11,17),sum(capacities)+1]:
   assert greedy(capacities,rewards,budget)==vertex_max(capacities,rewards,budget);checked+=1
 return checked
def reference(req,uav_ball=(.0001,.0001,.0001,.0001),deck_ball=(.0001,.0001,.0001,.0001),previous_thrust_error=0.,previous_rate_error=0.):
 p=list(map(D,req['physical33']));x=list(map(D,req['x0']));d=list(map(D,req['deck_nodes'][-1]));n=req['active_steps'];dt=Decimal('.05');h=n*dt
 q=[v/norm(d[6:10]) for v in d[6:10]];w,qx,qy,qz=q
 zx=2*(qx*qz-w*qy);zy=2*(qy*qz+w*qx);zz=1-2*(qx*qx+qy*qy);st=(zx*zx+zy*zy).sqrt();ct=abs(zz)
 rp,rv,ro,_=map(D,uav_ball);dp,dv,dr,dw=map(D,deck_ball)
 sr,cr=sincos(dr);sideways=st*cr+ct*sr
 centroid=[sum(p[17+3*j+k] for j in range(4))/4 for k in range(3)]
 lever=norm([centroid[k]-p[8+k] for k in range(3)]);delta=norm([centroid[k]-p[11+k] for k in range(3)])
 horizontal=norm(p[14:16])+Decimal('.15')+delta;omega=norm(d[10:13])+dw
 required=d[2]-dp-horizontal*sideways-Decimal('.01')-lever
 terminal_v=d[5]+dv+Decimal('.15')*sideways+Decimal('.05')+omega*(horizontal+lever)+Decimal('.20')*lever
 lower=p[1]-30/p[0];upper=p[1];v0=min(x[5]+rv,terminal_v-lower*h)
 capacities=[dt*Decimal(w)/6*(upper-lower) for _ in range(n) for w in (1,2,2,1)]
 rewards=[h-(Decimal(j)+fraction)*dt for j in range(n) for fraction in (Decimal(0),Decimal('.5'),Decimal('.5'),Decimal(1))]
 reachable=x[2]+rp+h*v0+lower*h*h/2+greedy(capacities,rewards,terminal_v-v0-lower*h)
 # 独立以sin/cos合成初始倾角，不复用被测atan2/long-double路径。
 qw,qx,qy,qz=x[6:10];qn=qw*qw+qx*qx+qy*qy+qz*qz
 initial_cos=(qw*qw+qz*qz-qx*qx-qy*qy)/qn
 initial_sin=2*((qw*qw+qz*qz)*(qx*qx+qy*qy)).sqrt()/qn
 free=x[2]+rp+h*(x[5]+rv)
 for k in range(n):
  thrust=max(Decimal(0),D(req['previous_control'][0])-D(previous_thrust_error)-(k+1)*(3+Decimal('4e-8')))
  sine,cosine=sincos(ro+(k+1)*(Decimal('1.5')*Decimal(3).sqrt()*dt+Decimal('16e-8')))
  acceleration=upper-thrust*(initial_cos*cosine-initial_sin*sine)/p[0]
  free+=dt*(h-(Decimal(k)+Decimal('.5'))*dt)*acceleration
 # 独立以Decimal逐步率slew与sin/cos合成姿态上界；不复用被测C++角度路径。
 previous=list(map(D,req['previous_control']));turn=ro;lo=[];hi=[]
 for k in range(n):
  rates=[min(Decimal('1.5'),abs(v)+D(previous_rate_error)+(k+1)*(Decimal('.15')+Decimal('1.15e-8'))) for v in previous[1:]]
  turn+=dt*norm(rates)
  sine,cosine=sincos(turn+(k+1)*Decimal('16e-8'))
  lower_thrust=max(Decimal(0),previous[0]-D(previous_thrust_error)-(k+1)*(3+Decimal('4e-8')))
  upper_thrust=min(Decimal(30),previous[0]+D(previous_thrust_error)+(k+1)*(3+Decimal('4e-8')))
  lo.extend([upper-upper_thrust/p[0]]*4)
  hi.extend([upper-lower_thrust*(initial_cos*cosine-initial_sin*sine)/p[0]]*4)
 weights=[dt*Decimal(w)/6 for _ in range(n) for w in (1,2,2,1)]
 base_velocity=sum(w*a for w,a in zip(weights,lo));base_position=sum(w*r*a for w,r,a in zip(weights,rewards,lo))
 stage_v=min(x[5]+rv,terminal_v-base_velocity)
 capacities=[w*(b-a) for w,a,b in zip(weights,lo,hi)]
 stage=x[2]+rp+h*stage_v+base_position+greedy(capacities,rewards,terminal_v-stage_v-base_velocity)
 reachable=min(reachable,free,stage)
 return required,terminal_v,reachable,required-reachable
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--prior',type=Path,required=True);parser.add_argument('--actual',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();assert not args.output.exists()
 manifest=json.loads((args.prior/'remaining_failures_tracking_only_manifest.json').read_text());digests={Path(row['path']).name:row['sha256'] for row in manifest};rows=[]
 with localcontext() as ctx:
  ctx.prec=70;vertices=self_check()
  for path in sorted((args.prior/'remaining_failures_tracking_only').glob('*_request.json')):
   assert hashlib.sha256(path.read_bytes()).hexdigest()==digests[path.name];req=json.loads(path.read_text())['request'];stem=path.name.removesuffix('_request.json')
   actual=json.loads((args.actual/('vertical_'+stem+'_request.json')).read_text())['request']
   for key,value in req.items():assert key in actual and actual[key]==value,(stem,key)
   observed=json.loads((args.actual/('vertical_'+stem+'_bound.json')).read_text());required,velocity,reachable,separation=reference(req)
   assert D(observed['required'])<=required and D(observed['terminal_velocity'])>=velocity and D(observed['reachable'])>=reachable
   assert Decimal('.007')<D(observed['separation'])<=separation and observed['backend_calls']==observed['commands']==observed['plant_advances']==0
   rows.append({'request':stem,'n':req['active_steps'],'exact_relaxation_separation_m':str(separation),'actual_conservative_separation_m':observed['separation'],'actual_complete_candidate_s':observed['candidate_elapsed_s']})
 assert len(rows)==6
 result={'pass':True,'original_requests_byte_sha_checked':6,'original_request_fields_identical':True,'decimal_digits':70,'independent_small_lp_vertex_cases':vertices,'minimum_actual_separation_m':min(r['actual_conservative_separation_m'] for r in rows),'maximum_candidate_s':max(r['actual_complete_candidate_s'] for r in rows),'rows':rows,'scope':'necessary ideal physical capture exclusion, not landing or real probability'}
 args.output.open('x').write(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if __name__=='__main__':main()

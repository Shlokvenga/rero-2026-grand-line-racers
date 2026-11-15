import sys, os
os.environ["RERO_TEAM"]="isla-rero-r1-shlokvenga"
sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import run as R
from island import Track, run
c=R.load_controller(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),'controller.py'))
log=[]
def wrap(s,dt,st):
    o=c(s,dt,st); log.append(([round(x,2) for x in s], round(st['e'],3), round(st['side'],3), st.get('mode'), round(st['th'],2), st.get('srch') is not None, st.get('uturn'), round(st['lost'],2), round(st['v'],2), round(st['om'],1), [round(x,2) for x in o])); return o
t=Track(sys.argv[1] if sys.argv[1].endswith('.json') else 'tracks/'+sys.argv[1]+'.json'); r=run(wrap,t,seed=int(os.environ.get("SEED",1)))
print(r)
n=int(sys.argv[2]) if len(sys.argv)>2 else 80
for l in log[-n::int(sys.argv[3]) if len(sys.argv)>3 else 1]: print(*l)

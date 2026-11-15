import sys, os, glob, importlib.util, multiprocessing as mp
os.environ["RERO_TEAM"]="isla-rero-r1-shlokvenga"
REPO=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
from island import Track, run
HERE=os.path.dirname(os.path.abspath(__file__))
CTRL=os.environ.get("CTRL", REPO+"/controller.py")
def load():
    spec=importlib.util.spec_from_file_location("ctl", CTRL); m=importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m.control
def job(a):
    path,seed=a
    r=run(load(), Track(path), seed=seed)
    return path, seed, r
if __name__=='__main__':
    seeds=int(sys.argv[1]) if len(sys.argv)>1 else 4
    paths=sorted(glob.glob(REPO+'/tracks/*.json'))+sorted(glob.glob(HERE+'/'+os.environ.get('TD','tracks')+'/*.json'))
    if len(sys.argv)>2: paths=[p for p in paths if any(k in p for k in sys.argv[2:])]
    jobs=[(p,s) for p in paths for s in range(seeds)]
    with mp.Pool(8) as pool: res=pool.map(job, jobs)
    tot=[]
    for p in paths:
        rs=[r for pp,s,r in res if pp==p]
        sc=[r['score'] for r in rs]; tot+=sc
        fails=[(s,r['progress'],r['reason'][:30]) for pp,s,r in res if pp==p and not r['finished']]
        fin=[r for r in rs if r['finished']]
        spd=sum(r['length']/r['time'] for r in fin)/max(1,len(fin))
        off=sum(r['off_path_time'] for r in rs)/len(rs)
        print("%-16s mean %5.1f min %5.1f  spd %.2f off %.2f fails %s"%(os.path.basename(p)[:-5], sum(sc)/len(sc), min(sc), spd, off, fails[:3]))
    print("OVERALL %.2f"%(sum(tot)/len(tot)))

import sys, os, glob, json, importlib.util, multiprocessing as mp, itertools
os.environ["RERO_TEAM"]="isla-rero-r1-shlokvenga"
REPO=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)
from island import Track, run
HERE=os.path.dirname(os.path.abspath(__file__))
def job(a):
    cfg,path,seed=a
    spec=importlib.util.spec_from_file_location("ctl", REPO+"/controller.py"); m=importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    m.P.update(cfg)
    r=run(m.control, Track(path), seed=seed)
    return json.dumps(cfg,sort_keys=True), os.path.basename(path), r['score'], r['finished']
if __name__=='__main__':
    grid=json.loads(sys.argv[1]); seeds=int(sys.argv[2]) if len(sys.argv)>2 else 2
    keys=list(grid); cfgs=[dict(zip(keys,v)) for v in itertools.product(*[grid[k] for k in keys])]
    paths=sorted(glob.glob(REPO+'/tracks/*.json'))+sorted(glob.glob(HERE+'/'+os.environ.get('TD','tracks')+'/*.json'))
    jobs=[(c,p,s) for c in cfgs for p in paths for s in range(seeds)]
    with mp.Pool(10) as pool: res=pool.map(job, jobs, chunksize=1)
    names=[os.path.basename(p)[:6] for p in paths]
    pass
    for c in cfgs:
        k=json.dumps(c,sort_keys=True)
        per=[sum(r[2] for r in res if r[0]==k and r[1]==os.path.basename(p))/seeds for p in paths]
        nf=sum(1 for r in res if r[0]==k and not r[3])
        print("%-50s"%k[:50], " mean %.2f fails %d"%(sum(per)/len(per), nf))

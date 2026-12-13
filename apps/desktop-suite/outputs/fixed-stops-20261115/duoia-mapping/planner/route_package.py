"""电脑导出路线包；车端校验后直接载入，不重复运行全局搜索。"""
import argparse,hashlib,json,shutil
from pathlib import Path
import numpy as np
from config import Config
from geometry import Map,wrap

def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def validate(path,grid):
 if path.ndim!=2 or path.shape[1]!=5 or len(path)<2 or not np.isfinite(path).all():raise ValueError('Invalid route array')
 if np.any(path[:,3]!=1):raise ValueError('Reverse route is not supported')
 ds=np.linalg.norm(np.diff(path[:,:2],axis=0),axis=1)
 if np.any(ds>grid.cfg.path_spacing*1.6):raise ValueError('Route sampling gap')
 if np.max(abs(path[:,4]))>1/grid.cfg.minimum_radius+.002:raise ValueError('Curvature exceeds vehicle limit')
 if not grid.clear(path):raise ValueError('Route body sweep intersects map')
 delta=np.diff(path[:,:2],axis=0);yaw=path[:-1,2]+np.array([wrap(x) for x in np.diff(path[:,2])])/2
 usable=ds>1e-5
 heading=np.arctan2(delta[:,1],delta[:,0]);err=np.array([abs(wrap(x)) for x in heading-yaw])
 if np.any(err[usable]>.10):raise ValueError('Path position and heading disagree')
 return True

def export(folder,route,out,cfg,tasks):
 folder=Path(folder);out=Path(out)
 if out.exists():raise FileExistsError('Choose a new package directory')
 path=np.load(route);validate(path,Map(folder,cfg))
 out.mkdir(parents=True);assets={}
 for name in ['map.json','map.pgm','start_pose.json','end_pose.json']:
  shutil.copy2(folder/name,out/name);assets[name]=digest(out/name)
 np.save(out/'route.npy',path);assets['route.npy']=digest(out/'route.npy')
 (out/'manifest.json').write_text(json.dumps(dict(schema=1,mode='forward_only_candidate',assets=assets,config=cfg.to_dict(),tasks=tasks,field_verified=False),indent=2))
 return out

def load(folder):
 folder=Path(folder);m=json.loads((folder/'manifest.json').read_text())
 if m['schema']!=1 or m['mode']!='forward_only_candidate':raise ValueError('Unsupported package')
 for name in ['map.json','map.pgm','start_pose.json','end_pose.json','route.npy']:
  if digest(folder/name)!=m['assets'].get(name):raise ValueError('Package checksum mismatch: '+name)
 cfg=Config(**m['config']);grid=Map(folder,cfg);path=np.load(folder/'route.npy');validate(path,grid)
 return grid,path,m

if __name__=='__main__':
 from config import CFG
 p=argparse.ArgumentParser();p.add_argument('--map',type=Path,required=True);p.add_argument('--route',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--tasks',type=Path);a=p.parse_args()
 print(export(a.map,a.route,a.out,CFG,json.loads(a.tasks.read_text()) if a.tasks else []))

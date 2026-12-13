"""已知栅格地图边界与整车矩形检查；灰色未知区不当作可行驶区。"""
import json,math
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree


def wrap(a):return math.atan2(math.sin(a),math.cos(a))


def integrate(p,d,k):
    x,y,a=p;b=a+d*k
    if abs(k)<1e-9:return (x+d*math.cos(a),y+d*math.sin(a),a)
    return (x+(math.sin(b)-math.sin(a))/k,y+(math.cos(a)-math.cos(b))/k,wrap(b))


from collections import OrderedDict
from types import SimpleNamespace
from threading import RLock
import copy

# Per-process immutable static map cache. Dynamic cones and control parameters
# stay on each Map instance. At most 3 maps / 128 MiB estimated cache payload.
_MAP_CACHE=OrderedDict()
_CACHE_LOCK=RLock()
_CACHE_LIMIT=128*1024*1024
_CACHE_COUNTS={'hits':0,'misses':0}


def _asset_key(directory):
    result=[str(directory)]
    for name in ('map.json','map.pgm'):
        st=(directory/name).stat()
        result.extend((st.st_dev,st.st_ino,st.st_size,st.st_mtime_ns,st.st_ctime_ns))
    return tuple(result)


def clear_map_cache():
    with _CACHE_LOCK:
        _MAP_CACHE.clear()
        _CACHE_COUNTS.update(hits=0,misses=0)


def map_cache_info():
    with _CACHE_LOCK:
        return dict(_CACHE_COUNTS,entries=len(_MAP_CACHE),estimated_bytes=sum(v[1] for v in _MAP_CACHE.values()),limit_bytes=_CACHE_LIMIT)


def _load_assets(directory):
    assets=SimpleNamespace()
    assets.meta=json.loads((directory/'map.json').read_text(encoding='utf-8'))
    assets.pixels=np.flipud(np.array(Image.open(directory/'map.pgm')))
    assets.res=assets.meta['resolution'];assets.origin=np.array(assets.meta['origin'][:2]);assets.angle=assets.meta['origin'][2]
    c,s=math.cos(assets.angle),math.sin(assets.angle);assets.rotation=np.array([[c,-s],[s,c]])
    occ=(255-assets.pixels.astype(float))/255
    assets.free=occ<.196;assets.shape=assets.free.shape
    assets.distance=distance_transform_edt(assets.free)*assets.res
    rows,cols=np.where(~assets.free)
    cells=np.column_stack((cols+.5,rows+.5))*assets.res
    assets.obstacles=cells@assets.rotation.T+assets.origin
    assets.tree=cKDTree(assets.obstacles)
    arrays=[v for v in vars(assets).values() if isinstance(v,np.ndarray)]
    for array in arrays:array.setflags(write=False)
    assets.tree.data.setflags(write=False)
    assets.tree.indices.setflags(write=False)
    estimated=sum(v.nbytes for v in arrays)+assets.tree.data.nbytes*2+assets.tree.indices.nbytes*2
    return assets,estimated


def _cached_assets(directory):
    with _CACHE_LOCK:
        key=_asset_key(directory)
        if key in _MAP_CACHE:
            _CACHE_COUNTS['hits']+=1
            value=_MAP_CACHE.pop(key);_MAP_CACHE[key]=value
            return value[0]
        _CACHE_COUNTS['misses']+=1
        value=_load_assets(directory)
        if key!=_asset_key(directory):raise RuntimeError('Map changed while loading; reload the saved map')
        for previous in list(_MAP_CACHE):
            if previous[0]==key[0]:del _MAP_CACHE[previous]
        if value[1]<=_CACHE_LIMIT:
            _MAP_CACHE[key]=value
            while len(_MAP_CACHE)>3 or sum(v[1] for v in _MAP_CACHE.values())>_CACHE_LIMIT:
                _MAP_CACHE.popitem(last=False)
        return value[0]


class Map:
    def __init__(self,directory,cfg,cones=()):
        self.directory=Path(directory);self.cfg=cfg;self.cones=cones
        assets=_cached_assets(self.directory.resolve())
        self.__dict__.update(vars(assets))
        self.meta=copy.deepcopy(assets.meta)

    def ij(self,points):
        return np.floor(((np.asarray(points)-self.origin)@self.rotation)/self.res).astype(int)

    def pose_clear(self,pose,sweep_padding=0.):
        p=self.cfg;x,y,a=pose[:3]
        # 分离轴检查真实方形墙格，不用墙格外接圆额外膨胀整张地图。
        margin=p.wall_margin+sweep_padding
        hx=max(p.front_extent,p.rear_extent)+margin;hy=p.half_width+margin
        c,s=math.cos(a),math.sin(a)
        corners=np.array([[u*c-v*s+x,u*s+v*c+y] for u in (-p.rear_extent-margin,p.front_extent+margin) for v in (-hy,hy)])
        ij=self.ij(corners)
        if np.any(ij<0) or np.any(ij[:,0]>=self.shape[1]) or np.any(ij[:,1]>=self.shape[0]):return False
        ids=self.tree.query_ball_point([x,y],math.hypot(hx,hy)+self.res/math.sqrt(2))
        if ids:
            d=self.obstacles[ids]-[x,y];bx=d[:,0]*c+d[:,1]*s;by=-d[:,0]*s+d[:,1]*c
            relative=a-self.angle;cell_support=self.res/2*(abs(math.cos(relative))+abs(math.sin(relative)))
            body_axes=(bx>-p.rear_extent-margin-cell_support)&(bx<p.front_extent+margin+cell_support)&(abs(by)<hy+cell_support)
            center=(p.front_extent-p.rear_extent)/2;half_length=(p.front_extent+p.rear_extent)/2+margin
            delta=(d-np.array([c,s])*center)@self.rotation
            extent_x=half_length*abs(math.cos(relative))+hy*abs(math.sin(relative))+self.res/2
            extent_y=half_length*abs(math.sin(relative))+hy*abs(math.cos(relative))+self.res/2
            if np.any(body_axes&(abs(delta[:,0])<extent_x)&(abs(delta[:,1])<extent_y)):return False
        for cone in self.cones:
            dx,dy=cone[0]-x,cone[1]-y;bx=dx*c+dy*s;by=-dx*s+dy*c
            qx=max(-p.rear_extent-margin-bx,0.,bx-p.front_extent-margin);qy=max(abs(by)-p.half_width-margin,0.)
            if math.hypot(qx,qy)<p.cone_radius+p.cone_margin:return False
        return True

    def clear(self,poses):
        """扫掠包络：插值中心/朝向，补偿采样间的位移及车头角点转动。"""
        points=np.asarray(poses)
        if len(points)==0:return False
        radius=math.hypot(max(self.cfg.front_extent,self.cfg.rear_extent)+self.cfg.wall_margin,self.cfg.half_width+self.cfg.wall_margin)
        samples=[points[0,:3],points[-1,:3]];pads=[0.,0.]
        for a,b in zip(points[:-1],points[1:]):
            distance=math.dist(a[:2],b[:2]);angle=wrap(b[2]-a[2])
            steps=max(1,math.ceil((distance+radius*abs(angle))/self.cfg.path_spacing))
            padding=(distance+radius*abs(angle))/(2*steps)
            for u in (np.arange(steps)+.5)/steps:
                pose=[*(a[:2]+u*(b[:2]-a[:2])),a[2]+u*angle]
                samples.append(pose);pads.append(padding)
        return self.batch_clear(np.asarray(samples),np.asarray(pads))

    def batch_clear(self,poses,padding):
        """Same rectangle/cell separating-axis check, batched for startup search."""
        return bool(np.all(self.pose_clear_mask(poses,padding)))

    def pose_clear_mask(self,poses,padding):
        """逐姿态返回同一矩形检查结果，允许多条候选圆弧共用一次树查询。"""
        padding=np.broadcast_to(padding,(len(poses),))
        clear=np.ones(len(poses),dtype=bool)
        p=self.cfg;xy=poses[:,:2];a=poses[:,2];c=np.cos(a);s=np.sin(a)
        margin=p.wall_margin+padding;hy=p.half_width+margin
        hx=max(p.front_extent,p.rear_extent)+margin
        for u in (-p.rear_extent-margin,p.front_extent+margin):
            for v in (-hy,hy):
                corners=xy+np.column_stack((u*c-v*s,u*s+v*c));ij=self.ij(corners)
                clear &= (ij[:,0]>=0)&(ij[:,1]>=0)&(ij[:,0]<self.shape[1])&(ij[:,1]<self.shape[0])
        lists=self.tree.query_ball_point(xy,np.hypot(hx,hy)+self.res/math.sqrt(2))
        lengths=np.fromiter((len(v) for v in lists),int,count=len(poses))
        if lengths.sum():
            row=np.repeat(np.arange(len(poses)),lengths);ids=np.concatenate(lists).astype(int)
            d=self.obstacles[ids]-xy[row];cc=c[row];ss=s[row];mm=margin[row];hh=hy[row]
            bx=d[:,0]*cc+d[:,1]*ss;by=-d[:,0]*ss+d[:,1]*cc
            relative=a[row]-self.angle;support=self.res/2*(abs(np.cos(relative))+abs(np.sin(relative)))
            body=(bx>-p.rear_extent-mm-support)&(bx<p.front_extent+mm+support)&(abs(by)<hh+support)
            center=(p.front_extent-p.rear_extent)/2;half=(p.front_extent+p.rear_extent)/2+mm
            delta=(d-np.column_stack((cc,ss))*center)@self.rotation
            ex=half*abs(np.cos(relative))+hh*abs(np.sin(relative))+self.res/2
            ey=half*abs(np.sin(relative))+hh*abs(np.cos(relative))+self.res/2
            clear[row[body&(abs(delta[:,0])<ex)&(abs(delta[:,1])<ey)]]=False
        for cone in self.cones:
            d=np.asarray(cone)-xy;bx=d[:,0]*c+d[:,1]*s;by=-d[:,0]*s+d[:,1]*c
            qx=np.maximum.reduce((-p.rear_extent-margin-bx,np.zeros(len(xy)),bx-p.front_extent-margin))
            qy=np.maximum(abs(by)-hy,0.)
            clear[np.hypot(qx,qy)<p.cone_radius+p.cone_margin]=False
        return clear

    def clear_many(self,routes):
        """同形状圆弧批量扫掠，采样/中点膨胀与 clear 完全一致。"""
        routes=np.asarray(routes);count,width,_=routes.shape
        if count==0:return np.zeros(0,dtype=bool)
        a=routes[:,:-1,:3];b=routes[:,1:,:3]
        d=np.linalg.norm(b[:,:,:2]-a[:,:,:2],axis=2)
        dyaw=np.arctan2(np.sin(b[:,:,2]-a[:,:,2]),np.cos(b[:,:,2]-a[:,:,2]))
        radius=math.hypot(max(self.cfg.front_extent,self.cfg.rear_extent)+self.cfg.wall_margin,self.cfg.half_width+self.cfg.wall_margin)
        steps=np.maximum(1,np.ceil((d+radius*abs(dyaw))/self.cfg.path_spacing).astype(int))
        samples=[routes[:,0,:3],routes[:,-1,:3]];pads=[np.zeros(count),np.zeros(count)];owners=[np.arange(count),np.arange(count)]
        for k in range(int(steps.max())):
            active=steps>k;row,edge=np.where(active);u=(k+.5)/steps[active]
            samples.append(np.column_stack((a[row,edge,:2]+u[:,None]*(b[row,edge,:2]-a[row,edge,:2]),a[row,edge,2]+u*dyaw[active])))
            pads.append((d[active]+radius*abs(dyaw[active]))/(2*steps[active]));owners.append(row)
        flags=self.pose_clear_mask(np.vstack(samples),np.concatenate(pads));ok=np.ones(count,dtype=bool)
        ok[np.concatenate(owners)[~flags]]=False
        return ok

    def gap(self,pose):
        i,j=self.ij(pose[:2]);return self.distance[j,i] if 0<=j<self.shape[0] and 0<=i<self.shape[1] else 0.

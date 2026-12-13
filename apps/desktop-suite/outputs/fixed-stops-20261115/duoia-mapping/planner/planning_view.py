"""Portable saved-map/route preview. Failed plans never display an old route."""
import base64,html,json,math
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from config import CFG,Config
from geometry import Map

def render(folder,package=None,open_browser=False):
 folder=Path(folder);out=Path(package) if package else folder
 cfg=Config(**json.loads((out/'manifest.json').read_text())['config']) if package and (out/'manifest.json').exists() else CFG
 g=Map(folder,cfg);meta=g.meta
 def pose(name):
  p=json.loads((folder/(name+'_pose.json')).read_text(encoding='utf-8'));return [p['x'],p['y'],p['yaw_rad']]
 start,end=pose('start'),pose('end')
 routefile=out/'route.npy' if package else None
 route=np.load(routefile) if routefile and routefile.exists() else None
 failure=json.loads((folder/'planning-failure.json').read_text(encoding='utf-8')) if route is None and (folder/'planning-failure.json').exists() else None
 fontfile=Path('C:/Windows/Fonts/msyh.ttc')
 font=ImageFont.truetype(str(fontfile),20) if fontfile.exists() else ImageFont.load_default()
 small=ImageFont.truetype(str(fontfile),16) if fontfile.exists() else font
 raw=Image.open(folder/'map.pgm').convert('RGB');w,h=raw.size
 def pixel(xy):
  ij=(np.asarray(xy)-g.origin)@g.rotation/g.res
  return (float(ij[0]),float(h-ij[1]))
 def footprint(p):
  x,y,a=p;c,s=math.cos(a),math.sin(a)
  return [pixel((x+u*c-v*s,y+u*s+v*c)) for u,v in [(-cfg.rear_extent,-cfg.half_width),(cfg.front_extent,-cfg.half_width),(cfg.front_extent,cfg.half_width),(-cfg.rear_extent,cfg.half_width)]]
 # Draw at high resolution so a 40x30 cm footprint remains legible.
 factor=4;im=raw.resize((w*factor,h*factor),Image.Resampling.NEAREST);d=ImageDraw.Draw(im)
 def point(xy):return tuple(v*factor for v in pixel(xy))
 if route is not None:d.line([point(p[:2]) for p in route],fill='#00a9de',width=5)
 if package and (out/'manifest.json').exists():
  manifest=json.loads((out/'manifest.json').read_text(encoding='utf-8'))
  for i,task in enumerate(manifest.get('tasks',[]),1):
   if task.get('source')!='occupied_map_component':continue
   x,y=point(task['nominal_xy']);radius=cfg.cone_radius/g.res*factor
   d.ellipse((x-radius,y-radius,x+radius,y+radius),outline='#df9200',width=3)
   d.text((x+radius+4,y),'桶'+str(i),font=small,fill='#a86400')
 for p,color in [(start,'#1aaf50'),(end,'#ed394c')]:
  poly=[tuple(v*factor for v in q) for q in footprint(p)];d.polygon(poly,outline=color,width=4)
  x,y=point(p[:2]);d.ellipse((x-5,y-5,x+5,y+5),fill=color)
  d.line([(x,y),point((p[0]+.35*math.cos(p[2]),p[1]+.35*math.sin(p[2])))],fill=color,width=3)
 cx,cy=point(end[:2]);radius=1./g.res*factor
 zoom=im.crop((int(cx-radius),int(cy-radius),int(cx+radius),int(cy+radius))).resize((560,560),Image.Resampling.NEAREST)
 canvas=Image.new('RGB',(1500,1000),'#17212b');draw=ImageDraw.Draw(canvas)
 overview=im.copy();overview.thumbnail((890,820));canvas.paste(overview,(10,100));canvas.paste(zoom,(930,110))
 state='规划成功：蓝线为本次新路线' if route is not None else ('规划失败：本次没有生成路线' if failure else '地图预览：未提供规划结果')
 draw.text((15,12),state,font=font,fill='white');draw.text((15,45),folder.name,font=small,fill='#c8d6e5')
 draw.text((930,75),'终点附近 2m × 2m 放大',font=font,fill='white')
 lines=['绿：起点及车身；红：终点及车身','白：已知空闲；灰/黑：不可行驶区',f'车身 {2*cfg.half_width:.2f}m宽 × {cfg.front_extent+cfg.rear_extent:.2f}m长',f'硬膨胀 {cfg.wall_margin:.2f}m；转弯半径 {cfg.minimum_radius:.2f}m',f'终点 x={end[0]:.3f}, y={end[1]:.3f}',f'当前朝向车身检查：{"通过" if g.pose_clear(end) else "冲突"}']
 for i,line in enumerate(lines):draw.text((930,690+i*35),line,font=small,fill='#e5edf3')
 if failure:draw.text((15,935),'失败原因：'+failure['error'],font=font,fill='#ff8994')
 png=out/'planning-preview.png';canvas.save(png)
 page=out/'planning-preview.html';page.write_text('<meta charset="utf-8"><title>本次路线规划</title><body style="background:#17212b;color:white;font:18px sans-serif"><h2>'+html.escape(state)+'</h2><p>'+html.escape(str(folder.resolve()))+'</p><img style="max-width:100%" src="data:image/png;base64,'+base64.b64encode(png.read_bytes()).decode()+'"><p>这是保存地图中的规划结果，不是实时定位或实际行驶轨迹。</p>',encoding='utf-8')
 if open_browser:
  import webbrowser
  webbrowser.open(page.resolve().as_uri())
 print('PLANNING PREVIEW: '+str(page.resolve()),flush=True)
 return png

if __name__=='__main__':
 import argparse
 p=argparse.ArgumentParser();p.add_argument('--map',type=Path,required=True);p.add_argument('--package',type=Path);a=p.parse_args();render(a.map,a.package)

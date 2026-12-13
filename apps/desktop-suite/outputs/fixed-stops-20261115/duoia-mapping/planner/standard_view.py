"""Side-by-side canonical reference and unmodified measured occupancy."""
import json,html
from pathlib import Path
import numpy as np
from standard_track import geometry,transform

def draw_pillow(out,grid,path,t,r):
    # Uses only bundled Pillow/Numpy: the portable kit does not require Matplotlib.
    from PIL import Image,ImageDraw,ImageFont
    image=Image.new('RGB',(2000,850),'white');d=ImageDraw.Draw(image)
    font_path=Path('C:/Windows/Fonts/msyh.ttc')
    def font(size):return ImageFont.truetype(str(font_path),size) if font_path.exists() else ImageFont.load_default()
    f=font(22);small=font(17);title=font(29)
    walls,cones=geometry(t);g=t['geometry'];L,W,l,z=g['length_m'],g['width_m'],g['lane_m'],g['zone_m']
    canonical=transform(path[:,:2],r,True);bounds=transform([[0,0],[L,0],[L,W],[0,W]],r)
    limits=[np.array([[-.25,-.25],[L+.25,W+.25]]),np.array([bounds.min(axis=0)-.3,bounds.max(axis=0)+.3])]
    project=[]
    for n,lim in enumerate(limits):
        span=lim[1]-lim[0];scale=min(920/span[0],560/span[1]);offset=np.array([40+n*1000+(920-span[0]*scale)/2,100+(560-span[1]*scale)/2])
        def xy(p,lim=lim,scale=scale,offset=offset):
            q=(np.asarray(p)-lim[0])*[scale,-scale]+offset+[0,(lim[1,1]-lim[0,1])*scale]
            return tuple(q.tolist())
        project.append(xy)
    d.text((45,25),'PDF 标准图：统一调参底图',font=title,fill='#25364a')
    d.text((1045,25),'实测地图：标准墙匹配与微调路线',font=title,fill='#25364a')
    p=project[0]
    for x,y in [(0,0),(L-z,W-l)]:
        q1=p([x,y+l]);q2=p([x+z,y]);d.rectangle([q1,q2],fill='#deebf2')
    for a,b in walls:d.line([p(a),p(b)],fill='#34475f',width=5)
    for c in cones:
        x,y=p(c);d.ellipse((x-13,y-13,x+13,y+13),fill='#2475ac')
    d.line([p([t['stops']['zebra_x_m'],0]),p([t['stops']['zebra_x_m'],l])],fill='#e65141',width=3)
    d.line([p([L-g['divider_m'],W-l]),p([L-g['divider_m'],W])],fill='#8b4fd8',width=3)
    p=project[1]
    # Draw raw grid cells at their original map coordinates including origin yaw.
    for row in range(grid.shape[0]):
        for col in range(grid.shape[1]):
            cell=np.array([[col,row],[col+1,row],[col+1,row+1],[col,row+1]])*grid.res@grid.rotation.T+grid.origin
            if np.any(cell.max(axis=0)<limits[1][0]) or np.any(cell.min(axis=0)>limits[1][1]):continue
            v=int(grid.pixels[row,col]);d.polygon([p(c) for c in cell],fill=(v,v,v))
    for a,b in transform(walls,r):
        for u in np.arange(0,1,.04):d.line([p(a+(b-a)*u),p(a+(b-a)*min(u+.024,1))],fill='#e49b43',width=3)
    for n,route in enumerate([canonical,path[:,:2]]):
        p=project[n];d.line([p(c) for c in route],fill='#148f73',width=4)
        terminal=r.get('finish',{}).get('terminal_straight',{})
        if terminal.get('applied'):
            d.line([p(c) for c in route[terminal['straight_start_index']:]],fill='#2168d2',width=6)
        x,y=p(route[0]);d.rectangle((x-6,y-6,x+6,y+6),fill='#23384c')
        x,y=p(route[-1]);d.text((x-14,y-20),'★',font=font(35),fill='#b68f00')
        for k,color in [('zebra','#e65141'),('light','#8b4fd8')]:
            xy=r['events'][k]['map_xy'];xy=transform(xy,r,True) if n==0 else xy
            x,y=p(xy);d.ellipse((x-9,y-9,x+9,y+9),fill=color)
    d.text((45,690),'绿线：规划路线    蓝线：拟合终点直线段    蓝点：标准桶位',font=f,fill='#25364a')
    d.text((1045,690),'绿线：真实栅格碰撞校验后的路线    虚线：匹配墙体',font=f,fill='#25364a')
    d.text((45,735),'红点：斑马线制动触发    紫点：灯前制动触发    ★：终点目标',font=f,fill='#25364a')
    d.text((45,785),'触发点不等于停稳位置；制动提前量须实车校准。地图栅格未拉伸、未清除障碍。',font=small,fill='#806128')
    image.save(out/'standard-match.png')

def render(out,grid,path,t,r):
    draw_pillow(out,grid,path,t,r)
    terminal=r.get('finish',{}).get('terminal_straight',{})
    curved=np.flatnonzero(abs(path[:,4])>1e-8);stop=int(curved[0]) if len(curved) else len(path)-1
    initial_length=float(np.linalg.norm(np.diff(path[:stop+1,:2],axis=0),axis=1).sum())
    rows=''.join('<tr><td>'+html.escape(k)+'</td><td>'+html.escape(str(v))+'</td></tr>' for k,v in {
        '起步连续直线长度（米）':round(initial_length,3),
        '起步直线方向（地图角度，度）':round(float(np.degrees(path[0,2])),2),
        '起步要求':'车头对齐起步直线后再发车',
        '墙体匹配中位偏差（米）':round(r['wall_median_m'],3),'墙体匹配P90偏差（米）':round(r['wall_p90_m'],3),
        '标准墙覆盖率':round(r['template_wall_coverage'],3),'沿长/宽缩放':r['axis_scales'],
        '两个桶采用实测位置，修正量（米）':r['cone_adjustments_m'],
        '斑马线制动所在路线里程（米）':round(r['events']['zebra']['route_s_m'],3),
        '灯前制动所在路线里程（米）':round(r['events']['light']['route_s_m'],3),
        '终点车体中心至前墙目标（米）':r['finish']['front_wall_center_gap_m'],
        '末段向内平移（米，前进方向右侧）':terminal.get('inward_offset_m',0),
        '末段直线优化':('已应用' if terminal.get('applied') else '未应用')+' / '+terminal.get('reason','旧版路线'),
        '灯后预期停车点至转直点（米）':round(terminal['actual_after_light_m'],3) if 'actual_after_light_m' in terminal else '按终点直线长度处理',
        '转直位置依据':'灯前预期停车点；不是制动触发点，实车制动位移另行验证',
        '末段连续直线长度 前→后（米）':str(round(terminal.get('before_straight_m',0),3))+' → '+str(round(terminal.get('after_straight_m',0),3))}.items())
    page='''<!doctype html><meta charset="utf-8"><title>标准比赛图匹配结果</title><style>body{font:16px system-ui;max-width:1400px;margin:30px auto;color:#203048}img{width:100%}td{border-bottom:1px solid #ddd;padding:10px}aside{background:#fff3d9;padding:16px}</style><h1>标准比赛图 → 实测地图 → 比赛路线</h1><p>标准几何采用 PDF 正文尺寸 8×4m，不按插图像素测量。绿色线是本次实际规划结果；橙色虚线是模板墙。地图栅格未修改，绕桶按扫描位置校正。</p><img src="standard-match.png"><table>'''+rows+'''</table><aside>这是几何规划与逻辑验证，不是实车完赛证明。制动提前量尚需实车确认；触发标记不是最终停稳位置。实测宽度与标准不同会明确显示，不会以拉伸地图掩盖差异。</aside><p>调参入口：07-标准比赛图调参.cmd。改完后运行 02（继续规划上传），新建图也会自动重新匹配。速度和舵机参数继续由原调参工作台管理。</p>'''
    page=page.replace('运行 02（继续规划上传）','运行 03（补做规划上传）')
    (out/'standard-match.html').write_text(page,encoding='utf-8')

"""Shared whitelist for workstation and vehicle; calibration/mission are immutable."""
import math,hashlib,json,re
SCHEMA=[
 dict(key='tracking_method',label='寻迹算法',group='寻迹',options={'rpp':'RPP（曲率调速纯追踪）','predictive_pp':'预测 Pure Pursuit','pure_pursuit':'Pure Pursuit','pid':'横向P + 航向P + 曲率前馈'},default='predictive_pp',help='第三项是现有代码中的 pid 分支，实际没有横向 I/D；不伪装为完整 PID。'),
 dict(key='lookahead',label='基础前视距离',group='寻迹',min=.3,max=1.5,step=.01,unit='m',help='实际前视 = 基础距离 + 速度前视系数 × 实测速度。'),
 dict(key='speed_lookahead_gain',label='速度前视系数',group='寻迹',min=0,max=.5,step=.01,unit='s',default=.2),
 dict(key='prediction_s',label='预测时间',group='寻迹',min=0,max=1,step=.01,unit='s',help='仅预测 Pure Pursuit 使用；不是已标定的硬件延迟。'),
 dict(key='heading_gain',label='预测算法航向增益',group='寻迹',min=0,max=1,step=.01,unit='',help='仅预测 Pure Pursuit 使用。'),
 dict(key='rpp_lateral_accel',label='RPP 横向加速度限值',group='RPP 弯道调速',min=.2,max=None,step=.05,unit='m/s²',default=1.5,optional_legacy=True,help='仅RPP：弯速上限约为√(此值÷曲率)。越小弯道越慢。1.5是首轮候选，不是实测轮胎极限。'),
 dict(key='rpp_min_speed',label='RPP 弯道调速下限',group='RPP 弯道调速',min=.1,max=None,step=.05,unit='m/s',default=.7,optional_legacy=True,help='仅曲率调速的下限；仍不超过该段设定速度。终点、斑马线及红绿灯停车可降到零。'),
 dict(key='rpp_preview_distance',label='RPP 最小减速预览距离',group='RPP 弯道调速',min=.3,max=None,step=.1,unit='m',default=2.,optional_legacy=True,help='至少提前查看这么远的弯道；实测速度高时扩展到v²/(2×减速度)。按剩余距离计算提前减速，不是立即降到未来弯速。'),
 dict(key='lateral_p_gain',label='横向 P 增益',group='寻迹',min=0,max=3,step=.05,unit='rad/m',default=1.3,help='仅横向P + 航向P算法使用。'),
 dict(key='heading_p_gain',label='航向 P 增益',group='寻迹',min=0,max=2,step=.05,unit='',default=.8,help='仅横向P + 航向P算法使用。'),
 dict(key='gyro_enabled',label='陀螺仪内环（1开 / 0关）',group='陀螺仪转向内环',min=0,max=1,step=1,integer=True,unit='',default=0,optional_legacy=True,help='在现有寻迹输出上按实际角速度补偿。只在正常行驶使用；停车、制动或数据过期时回到原流程。旧版参数缺失时默认关闭。'),
 dict(key='light_heading_enabled',label='红绿灯前陀螺仪回正',group='陀螺仪转向内环',min=0,max=1,step=1,integer=True,checkbox=True,unit='',default=0,optional_legacy=True,help='固定红绿灯制动点前最后 1 米的直线路段，按路线朝向和实测角速度微调转向，开始制动时退出。'),
 dict(key='gyro_kp',label='陀螺仪反馈强度',group='陀螺仪转向内环',min=0,max=1,step=.01,unit='',default=.12,optional_legacy=True,help='按车速归一化的角速度P反馈；转得不足则补舵、过快则收舵。增大更积极，过大可能振荡；先用0.12，没有积分和微分项。'),
 dict(key='gyro_filter_tau',label='陀螺仪滤波时间',group='陀螺仪转向内环',min=0,max=.3,step=.01,unit='s',default=.06,optional_legacy=True,help='一阶低通时间常数；越大越平滑，但反馈越迟。默认0.06秒，自动拟合暂不改变。'),
 dict(key='gyro_max_correction',label='陀螺仪最大补舵',group='陀螺仪转向内环',min=0,max=.15,step=.005,unit='rad',default=.04,optional_legacy=True,help='限制内环额外指令幅度，0.04对应约52个PWM单位；最终仍服从端点与变化率。不是实际车轮角度，自动拟合暂不改变。'),
 dict(key='straight_speed',label='直线目标速度',group='速度 PI',min=0,exclusive_min=True,max=None,reference_min=.1,reference_max=1.3,step=.01,unit='m/s'),
 dict(key='turn_speed',label='弯道目标速度',group='速度 PI',min=0,exclusive_min=True,max=None,reference_min=.1,reference_max=.9,step=.01,unit='m/s'),
 dict(key='acceleration',label='目标加速度上限',group='速度 PI',min=.1,max=None,step=.05,unit='m/s²'),
 dict(key='deceleration',label='目标减速度上限',group='速度 PI',min=.2,max=None,step=.05,unit='m/s²',help='寻迹目标速度斜率，不改变斑马线或红灯制动脉冲。'),
 dict(key='speed_kp',label='速度 Kp',group='速度 PI',min=0,max=None,step=1,unit='PWM/(m/s)'),
 dict(key='speed_ki',label='速度 Ki',group='速度 PI',min=0,max=None,step=.1,unit='PWM/m'),
 dict(key='forward_pwm',label='前馈 PWM',group='电机 / 舵机',min=1500,max=None,step=1,integer=True,unit='μs'),
 dict(key='forward_min',label='超速分支 PWM 基准',group='电机 / 舵机',min=1500,max=None,step=1,integer=True,unit='μs',help='现有控制器超速时限制到此值减1；不是所有输出的硬下限。'),
 dict(key='forward_max',label='前进 PWM 上限',group='电机 / 舵机',min=1500,max=None,step=1,integer=True,unit='μs',help='不超出现有驱动上限1562。'),
 dict(key='startup_pwm',label='起步补偿 PWM',group='电机 / 舵机',min=1500,max=None,step=1,integer=True,unit='μs'),
 dict(key='startup_boost_s',label='起步补偿时长',group='电机 / 舵机',min=0,max=None,step=.01,unit='s'),
 dict(key='steering_right_scale',label='右转指令补偿',group='电机 / 舵机',min=.7,max=None,step=.01,unit='×',help='倍率不设上限；最终指令仍受右转极限PWM与舵角变化率约束。调整指令幅度，不是力矩控制。'),
 dict(key='steering_left_pwm',label='左转幅度上限',group='转向限幅与速率',min=1501,max=2500,step=1,integer=True,unit='μs',default=1900,optional_legacy=True,help='中位为 1500 μs，数值越大，允许的左转指令越大。'),
 dict(key='steering_right_pwm',label='右转幅度下限（越小转幅越大）',group='转向限幅与速率',min=500,max=1499,step=1,integer=True,unit='μs',default=1050,optional_legacy=True),
 dict(key='steering_left_scale',label='左转指令补偿',group='电机 / 舵机',min=.7,max=1.5,step=.01,unit='×'),
 dict(key='steering_rate',label='转向指令变化速率上限',group='转向限幅与速率',min=.5,max=2.5,step=.1,unit='rad/s'),
]
KEYS={s['key'] for s in SCHEMA}
LEGACY_OPTIONAL={s['key'] for s in SCHEMA if s.get('optional_legacy')}
def digest(values):return hashlib.sha256(json.dumps(values,sort_keys=True,separators=(',',':'),ensure_ascii=True).encode()).hexdigest()
def validate(values):
 if not isinstance(values,dict) or not KEYS-LEGACY_OPTIONAL<=set(values) or not set(values)<=KEYS:raise ValueError('参数字段缺失或包含不允许修改的字段')
 out={}
 for s in SCHEMA:
  if s['key'] not in values:continue # Preserve historical request bytes/hash.
  v=values[s['key']]
  if 'options' in s:
   if not isinstance(v,str) or v not in s['options']:raise ValueError('不支持的寻迹算法')
  else:
   if isinstance(v,bool) or not isinstance(v,(float,int)) or not math.isfinite(v):raise ValueError(s['label']+'必须为有效数字')
   if s.get('exclusive_min') and v<=s['min']:raise ValueError(s['label']+'必须大于0')
   if v<s['min'] or (s.get('max') is not None and v>s['max']):raise ValueError(s['label']+'超出范围')
   if s.get('integer'):
    if int(v)!=v:raise ValueError(s['label']+'必须为整数')
    v=int(v)
  out[s['key']]=v
 if not out['forward_min']<=out['forward_pwm']<=out['forward_max']:raise ValueError('PWM需满足：基准 ≤ 前馈 ≤ 上限')
 if out['startup_pwm']>out['forward_max']:raise ValueError('起步PWM不能高于前进上限')
 return out

def effective_values(values,cfg):
 """Resolve fields absent in old requests from this release's startup config."""
 return validate({s['key']:values.get(s['key'],cfg.get(s['key'],s.get('default'))) for s in SCHEMA})
def extract(cfg):
 return validate({s['key']:cfg.get(s['key'],s.get('default')) for s in SCHEMA})
def request_check(d):
 if not isinstance(d,dict) or d.get('schema')!=1 or not re.fullmatch(r'[A-Za-z0-9_-]{1,80}',d.get('id','')):raise ValueError('无效参数版本')
 if d.get('mode') not in ('next_run','stationary'):raise ValueError('无效应用方式')
 values=validate(d.get('values'))
 if digest(values)!=d.get('hash'):raise ValueError('参数校验和不一致')
 return values

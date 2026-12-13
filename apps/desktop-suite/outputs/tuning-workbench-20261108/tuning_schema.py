"""Shared whitelist for workstation and vehicle; calibration/mission are immutable."""
import math,hashlib,json,re
SCHEMA=[
 dict(key='tracking_method',label='寻迹算法',group='寻迹',options={'rpp':'RPP（曲率调速纯追踪）','predictive_pp':'预测 Pure Pursuit','pure_pursuit':'Pure Pursuit','pid':'横向P + 航向P + 曲率前馈'},default='predictive_pp',help='第三项是现有代码中的 pid 分支，实际没有横向 I/D；不伪装为完整 PID。'),
 dict(key='lookahead',label='基础前视距离',group='寻迹',min=.3,max=1.5,step=.01,unit='m',help='实际前视 = 基础距离 + 速度前视系数 × 实测速度。'),
 dict(key='speed_lookahead_gain',label='速度前视系数',group='寻迹',min=0,max=.5,step=.01,unit='s',default=.2),
 dict(key='prediction_s',label='预测时间',group='寻迹',min=0,max=1,step=.01,unit='s',help='预测PP使用指令模型；新RPP使用有效陀螺仪的实测角速度预测，最多0.3秒。RPP设0恢复无预测。历史RPP未启用时此项无效；不是已标定硬件延迟。'),
 dict(key='heading_gain',label='预测算法航向增益',group='寻迹',min=0,max=1,step=.01,unit='',help='仅预测 Pure Pursuit 使用。'),
 dict(key='rpp_lateral_accel',label='RPP 横向加速度限值',group='RPP 弯道调速',min=.2,max=None,step=.05,unit='m/s²',default=1.5,optional_legacy=True,help='仅RPP：弯速上限约为√(此值÷曲率)。越小弯道越慢。1.5是首轮候选，不是实测轮胎极限。'),
 dict(key='rpp_min_speed',label='RPP 弯道调速下限',group='RPP 弯道调速',min=.1,max=None,step=.05,unit='m/s',default=.7,optional_legacy=True,help='仅曲率调速的下限；仍不超过该段设定速度。终点、斑马线及红绿灯停车可降到零。'),
 dict(key='rpp_preview_distance',label='RPP 最小减速预览距离',group='RPP 弯道调速',min=.3,max=None,step=.1,unit='m',default=2.,optional_legacy=True,help='至少提前查看这么远的弯道；实测速度高时扩展到v²/(2×减速度)。按剩余距离计算提前减速，不是立即降到未来弯速。'),
 dict(key='lateral_p_gain',label='横向 P 增益',group='寻迹',min=0,max=3,step=.05,unit='rad/m',default=1.3,help='仅横向P + 航向P算法使用。'),
 dict(key='heading_p_gain',label='航向 P 增益',group='寻迹',min=0,max=2,step=.05,unit='',default=.8,help='仅横向P + 航向P算法使用。'),
 dict(key='gyro_enabled',label='陀螺仪内环（1开 / 0关）',group='陀螺仪转向内环',min=0,max=1,step=1,integer=True,unit='',default=0,optional_legacy=True,help='在现有寻迹输出上按实际角速度补偿。只在正常行驶使用；停车、制动或数据过期时回到原流程。旧版参数缺失时默认关闭。'),
 dict(key='gyro_kp',label='陀螺仪反馈强度',group='陀螺仪转向内环',min=0,max=1,step=.01,unit='',default=.12,optional_legacy=True,help='按车速归一化的角速度P反馈；转得不足则补舵、过快则收舵。增大更积极，过大可能振荡；先用0.12，没有积分和微分项。'),
 dict(key='gyro_filter_tau',label='陀螺仪滤波时间',group='陀螺仪转向内环',min=0,max=.3,step=.01,unit='s',default=.06,optional_legacy=True,help='一阶低通时间常数；越大越平滑，但反馈越迟。默认0.06秒，自动拟合暂不改变。'),
 dict(key='gyro_max_correction',label='陀螺仪最大补舵',group='陀螺仪转向内环',min=0,max=.15,step=.005,unit='rad',default=.04,optional_legacy=True,help='限制内环额外指令幅度，0.04对应约52个PWM单位；最终仍服从端点与变化率。不是实际车轮角度，自动拟合暂不改变。'),
 dict(key='straight_speed',label='直线目标速度',group='速度 PI',min=0,exclusive_min=True,max=None,reference_min=.1,reference_max=1.3,step=.01,unit='m/s'),
 dict(key='turn_speed',label='弯道目标速度',group='速度 PI',min=0,exclusive_min=True,max=None,reference_min=.1,reference_max=.9,step=.01,unit='m/s'),
 dict(key='acceleration',label='目标加速度上限',group='速度 PI',min=.1,max=None,step=.05,unit='m/s²',help='可手动输入大于0.8的数值，不设固定上限。限制目标速度每秒增加量；实际加速仍取决于速度PI、电机PWM上限与抓地力。'),
 dict(key='deceleration',label='目标减速度上限',group='速度 PI',min=.2,max=None,step=.05,unit='m/s²',help='寻迹目标速度斜率，不改变斑马线或红灯制动脉冲。'),
 dict(key='speed_kp',label='速度 Kp',group='速度 PI',min=0,max=None,step=1,unit='PWM/(m/s)'),
 dict(key='speed_ki',label='速度 Ki',group='速度 PI',min=0,max=None,step=.1,unit='PWM/m'),
 dict(key='forward_pwm',label='前馈 PWM',group='电机 / 舵机',min=1500,max=None,step=1,integer=True,unit='μs'),
 dict(key='forward_min',label='超速分支 PWM 基准',group='电机 / 舵机',min=1500,max=None,step=1,integer=True,unit='μs',help='现有控制器超速时限制到此值减1；不是所有输出的硬下限。'),
 dict(key='forward_max',label='前进 PWM 上限',group='电机 / 舵机',min=1500,max=None,step=1,integer=True,unit='μs',help='输入不设上限；车端驱动仍使用本轮启动上限。超出驱动能力的版本不能下发，需另外调整车端启动配置。'),
 dict(key='startup_pwm',label='起步补偿 PWM',group='电机 / 舵机',min=1500,max=None,step=1,integer=True,unit='μs'),
 dict(key='startup_boost_s',label='起步补偿时长',group='电机 / 舵机',min=0,max=None,step=.01,unit='s'),
 dict(key='steering_right_scale',label='右转指令补偿',group='电机 / 舵机',min=0,exclusive_min=True,max=None,step=.01,unit='×',help='倍率不设上限；最终指令仍受右转极限PWM与舵角变化率约束。调整指令幅度，不是力矩控制。'),
 dict(key='steering_right_pwm',label='右转极限 PWM（越小转得越大）',group='电机 / 舵机',min=500,max=1499,step=10,integer=True,unit='μs',default=1050,optional_legacy=True,help='可手调至500；数值越小，右舵指令越大。仅右转端点，左端1900不变；支持下一轮或停稳后热应用。'),
 dict(key='steering_left_scale',label='左转指令补偿',group='电机 / 舵机',min=0,exclusive_min=True,max=1.5,step=.01,unit='×'),
 dict(key='steering_rate',label='舵角指令变化率',group='电机 / 舵机',min=.1,max=2.5,step=.1,unit='rad/s'),
]
if __import__('os').environ.get('DUOIA_VEHICLE','main')=='main':
 SCHEMA = [s for s in SCHEMA if s['key'] not in ('steering_right_pwm','steering_rate')] + [
  dict(key='light_heading_enabled',label='红绿灯前陀螺仪回正',group='陀螺仪转向内环',min=0,max=1,step=1,integer=True,checkbox=True,unit='',default=0,optional_legacy=True,help='固定红绿灯制动点前最后 1 米的直线路段，按路线朝向和实测角速度微调转向，开始制动时退出。'),
  dict(key='steering_left_pwm',label='左转幅度上限',group='转向限幅与速率',min=1501,max=2500,step=1,integer=True,unit='μs',default=1900,optional_legacy=True,help='中位为 1500 μs，数值越大，允许的左转指令越大。'),
  dict(key='steering_right_pwm',label='右转幅度下限（越小转幅越大）',group='转向限幅与速率',min=500,max=1499,step=1,integer=True,unit='μs',default=1050,optional_legacy=True),
  dict(key='steering_rate',label='转向指令变化速率上限',group='转向限幅与速率',min=.5,max=2.5,step=.1,unit='rad/s'),
 ]
if __import__('os').environ.get('DUOIA_VEHICLE')=='backup':
 SCHEMA += [
 {'key': 'turn_left_enabled', 'label': '启用左转定点补偿', 'group': '定点转向补偿', 'min': 0, 'max': 1, 'step': 1, 'integer': True, 'checkbox': True, 'unit': '', 'default': 0, 'optional_legacy': True, 'help': '勾选后按当前路线里程切换倍率；关闭沿用原左转指令补偿。大弯为同向累计转角≥90°的路段，进出各0.3米平滑过渡。'},
 {'key': 'turn_left_normal', 'label': '左转 · 其他位置倍率', 'group': '定点转向补偿', 'min': 0.05, 'max': 1.5, 'step': 0.01, 'unit': '×', 'default': 0.5, 'optional_legacy': True, 'help': '直接替代该方向的原转向倍率；0.65表示乘0.65，不是额外增加65%。仅勾选该方向时生效。'},
 {'key': 'turn_left_large', 'label': '左转 · 大弯区间倍率', 'group': '定点转向补偿', 'min': 0.05, 'max': 1.5, 'step': 0.01, 'unit': '×', 'default': 0.65, 'optional_legacy': True, 'help': '直接替代该方向的原转向倍率；0.65表示乘0.65，不是额外增加65%。仅勾选该方向时生效。'},
 {'key': 'turn_right_enabled', 'label': '启用右转定点补偿', 'group': '定点转向补偿', 'min': 0, 'max': 1, 'step': 1, 'integer': True, 'checkbox': True, 'unit': '', 'default': 0, 'optional_legacy': True, 'help': '勾选后按当前路线里程切换倍率；关闭沿用原右转指令补偿。大弯为同向累计转角≥90°的路段，进出各0.3米平滑过渡。'},
 {'key': 'turn_right_normal', 'label': '右转 · 其他位置倍率', 'group': '定点转向补偿', 'min': 0.05, 'max': 1.5, 'step': 0.01, 'unit': '×', 'default': 0.5, 'optional_legacy': True, 'help': '直接替代该方向的原转向倍率；0.65表示乘0.65，不是额外增加65%。仅勾选该方向时生效。'},
 {'key': 'turn_right_large', 'label': '右转 · 大弯区间倍率', 'group': '定点转向补偿', 'min': 0.05, 'max': 1.5, 'step': 0.01, 'unit': '×', 'default': 0.65, 'optional_legacy': True, 'help': '直接替代该方向的原转向倍率；0.65表示乘0.65，不是额外增加65%。仅勾选该方向时生效。'},
 ]
if __import__('os').environ.get('DUOIA_VEHICLE')=='backup':
 SCHEMA += [
 {'key': 'first_segment_enabled', 'label': '启用第一段（斑马线前）限速', 'group': '分段速度', 'min': 0, 'max': 1, 'step': 1, 'integer': True, 'checkbox': True, 'unit': '', 'default': 0, 'optional_legacy': True, 'help': '按距斑马线制动触发点的剩余里程递减目标速度，同时限制速度上限；过斑马线后退出。原制动和等待不变。'},
 {'key': 'first_segment_max_speed', 'label': '第一段（斑马线前） · 速度上限', 'group': '分段速度', 'min': 0, 'exclusive_min': True, 'max': None, 'step': 0.05, 'unit': 'm/s', 'default': 1.0, 'optional_legacy': True, 'help': '仅第一段有效，仍受原曲率和终点约束；目标速度按现有加减速斜率变化。'},
 {'key': 'first_segment_deceleration', 'label': '第一段（斑马线前） · 减速速率', 'group': '分段速度', 'min': 0, 'max': None, 'step': 0.05, 'unit': 'm/s²', 'default': 0.5, 'optional_legacy': True, 'help': '默认0.5，与原减速度一致；0沿用全局值。用于剩余距离减速公式及目标下降斜率，越小越早减速，越大越晚减速；不改变刹车PWM。'},
 {'key': 'finish_segment_enabled', 'label': '启用终点限速', 'group': '分段速度', 'min': 0, 'max': 1, 'step': 1, 'integer': True, 'checkbox': True, 'unit': '', 'default': 1, 'optional_legacy': True, 'help': '控制原有终点距离减速；取消仅关闭提前减速，不关闭终点停车判定或墙距制动。旧版本默认开启。'},
 {'key': 'finish_segment_max_speed', 'label': '终点 · 速度上限', 'group': '分段速度', 'min': 0, 'exclusive_min': False, 'max': None, 'step': 0.05, 'unit': 'm/s', 'default': 0.0, 'optional_legacy': True, 'help': '红绿灯放行后的终点段额外上限；0表示不另设上限，沿用直线/弯道目标。不会提高原目标速度。'},
 {'key': 'finish_segment_deceleration', 'label': '终点 · 减速速率', 'group': '分段速度', 'min': 0, 'max': None, 'step': 0.05, 'unit': 'm/s²', 'default': 0.5, 'optional_legacy': True, 'help': '0沿用全局目标减速度；正数用于原终点距离减速公式及其目标下降斜率。数值越大，允许更晚、更快减速；不改变终点位置或反转制动。'},
 ]
KEYS={s['key'] for s in SCHEMA}
EXTRA_SCHEMA=[dict(key=k,label=label,group=group,min=lo,max=hi,step='any',unit=unit,integer=unit=='PWM' or k=='traffic_wait_timeout_enabled') for k,label,group,lo,hi,unit in [
 ('servo_center_pwm','舵机中位','车辆标定',1450,1550,'PWM'),
 ('servo_min_pwm','舵机右端输出下限','车辆标定',1110,1499,'PWM'),
 ('servo_max_pwm','舵机左端输出上限','车辆标定',1501,1900,'PWM'),
 ('steering_limit','左转指令上限','车辆标定',.01,.30,'rad'),
 ('align_distance_m','起点位置误差上限','启动管理',.01,.15,'m'),
 ('align_angle_rad','起点航向误差上限','启动管理',.01,.15,'rad'),
 ('ready_hold_s','持续就绪时间','启动管理',1,10,'s')]]
EXTRA_SCHEMA.append(dict(key='brake_pwm',label='反转刹车 PWM（越小越强）',group='制动',min=1000,max=1499,step=1,integer=True,unit='PWM',default=1356,optional_legacy=True,help='作用于斑马线、红绿灯和终点反转制动；下一轮生效，保持原制动时长。'))
EXTRA_SCHEMA.append(dict(key='zebra_brake_reverse_s',label='斑马线反向制动时长',group='制动',min=.1,max=.5,step=.01,unit='s',default=.25,optional_legacy=True,help='只调整斑马线第二段反向制动；原值0.25秒，可按0.01秒调整，下一轮生效。停稳后等待仍为3秒。'))
if __import__('os').environ.get('DUOIA_VEHICLE')=='backup':SCHEMA+=EXTRA_SCHEMA;KEYS.update(s['key'] for s in EXTRA_SCHEMA)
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

"""前进候选的统一参数（米、秒、弧度）；不读旧轨迹/旧恢复状态机。"""
from dataclasses import dataclass, asdict
import math

@dataclass(frozen=True)
class Config:
    wheelbase: float = .305       # 旧轴距估计，待尺量
    front_extent: float = .20     # 基准点至车头
    rear_extent: float = .20      # 基准点至车尾
    half_width: float = .15       # 半车宽
    wall_margin: float = 0.       # 不额外硬膨胀车身
    requested_radius: float = .96 # 按现有舵角估计的下限候选，待实车确认
    steering_limit: float = 400/1300 # 旧舵机限幅，不等于已标定路面转角
    path_spacing: float = .025
    straight_speed: float = .40   # 新版候选速度，实车未验证
    turn_speed: float = .27
    reverse_speed: float = .18    # 仅用于旧算法代价接口；绝不输出倒车
    cone_radius: float = .14      # 桶体/底座近似半径，无额外膨胀
    cone_margin: float = 0.
    cone_clearance: float = .05   # 绕桩候选额外侧向空间（软偏好）
    first_cone_extra_clearance: float = 0. # 第一桶额外净距；旧路线包默认不变
    second_cone_extra_clearance: float = 0. # 第二桶额外净距；旧路线包兼容
    first_cone_path_offset: float = 0. # 沿可用通道向外调整第一桶门点
    lookahead: float = .38
    prediction_s: float = .20     # 延迟补偿候选，不称为实测延迟
    heading_gain: float = .30
    acceleration: float = .35
    deceleration: float = .6
    steering_rate: float = 1.5
    end_tolerance: float = .12
    control_hz: float = 30.
    local_hz: float = 3.          # 局部小候选集后台算，控制不等它
    detection_timeout: float = .65
    detector_hz: float = 8.
    camera_height: float = .20
    camera_pitch_down: float = 0.
    camera_offset_x: float = .07  # 暂估，实际需量；与雷达不是必然同一位置
    confidence_min: float = .55
    forward_pwm: int = 1548
    forward_min: int = 1536
    forward_max: int = 1562
    motor_neutral: int = 1500
    speed_kp: float = 55.
    speed_ki: float = 8.
    startup_pwm: int = 1562
    startup_boost_s: float = .15   # 一次起步补偿；已动立即撤销
    # 以下只给离线旧搜索器作统一比较，不进入车端运行。
    primitive_length: float = .20
    search_xy: float = .09
    search_yaw: float = .14
    connector_max_length: float = 10.
    forward_delay_seconds: float = .20
    steering_prediction_seconds: float = .20
    steering_right_scale: float = 1.0 # 右转道路转角到舵机指令比例；旧路线默认不补偿
    steering_left_scale: float = 1.0  # 左转保持原映射，不增加机械舵角上限
    @property
    def minimum_radius(self):return max(self.requested_radius,self.wheelbase/math.tan(self.steering_limit))
    def to_dict(self):return asdict(self)

# 2026-10-31: +20% speed candidate, same predictive pursuit and speed PI.
# Prediction is a controller tuning value, not measured hardware latency.
CFG=Config(speed_kp=22.,speed_ki=2.,acceleration=.35,requested_radius=1.35,straight_speed=1.02,turn_speed=.648,
           lookahead=.95,prediction_s=.05,heading_gain=1/3,
           steering_right_scale=1.2,cone_clearance=.18,first_cone_extra_clearance=.15,second_cone_extra_clearance=.05,first_cone_path_offset=.05)

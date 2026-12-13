// Workstation-only editing aids. Neither defines nor changes vehicle limits.
(function(root){
 const guide={
 rpp_lateral_accel:{what:'RPP曲率调速：v≤√(横向加速度/曲率)。',up:'允许更高弯速，给转向的时间更少。',down:'急弯更慢，出弯恢复原设定速度。',watch:'候选1.5，不是实测抓地力极限；看实测速度是否跟得上减速目标。'},
 rpp_min_speed:{what:'只限制曲率调速的最低速度，停车仍可到0。',up:'减少急弯降速，可能减弱曲率限速效果。',down:'允许急弯进一步降速。',watch:'低于该段设定上限才有作用；先保持0.7。'},
 rpp_preview_distance:{what:'提前读取弯道，用v²=v弯²+2ad计算减速目标。',up:'能更早看到前面的弯道。',down:'预览缩短可能导致减速太晚。',watch:'高速时至少预览实测速度对应的减速距离。'},
 tracking_method:{what:'选择如何把路线偏差转换为转向指令；速度仍由下方PI控制。',up:'预测Pure Pursuit：含预测和航向修正；Pure Pursuit：按前视点转向；横向P方案：横向P、航向P加曲率前馈。',down:'现有“pid”分支没有横向I/D。切换后，只有对应算法使用的参数生效。',watch:'先保持速度不变，对比同一路线的横向P95、航向误差与转向振荡。'},
 lookahead:{what:'向前看多远来追踪路线；实际前视=基础距离+速度前视系数×实测速度。',up:'通常更平顺，但急弯容易切角、贴内侧或跟不上路线变化。',down:'更贴近局部路线，但容易左右修正频繁、放大定位噪声。',watch:'看弯道横向偏差和舵机指令是否来回摆；Pure Pursuit和RPP均用于转向。'},
 speed_lookahead_gain:{what:'车速每增加1m/s，额外增加多少米前视距离。',up:'高速时看得更远、通常更平顺；可能加重弯道切角。',down:'高速时更紧跟路线，但更容易频繁修正。',watch:'配合基础前视看高速段偏差；横向P算法不使用它计算转向，但前视区间仍用于速度选择。'},
 prediction_s:{what:'预测PP按指令模型前推；新版RPP按有效陀螺仪实测角速度前推，最多0.3秒，设0关闭。',up:'转向修正更提前；过大会预测过头、扩大误差。',down:'更依赖当前位置；过小可能转弯偏晚。',watch:'预测PP与新RPP使用；这不是测得的硬件纯延迟。新RPP首次候选0.12秒，旧日志没有prediction标记时不回填预测。'},
 heading_gain:{what:'预测Pure Pursuit对“车头方向与路线方向不一致”的修正强度。',up:'方向修正更强，但可能过度转向或摆动。',down:'方向变化更柔和，但大航向误差恢复较慢。',watch:'仅预测Pure Pursuit使用；结合航向误差与转向指令判断。'},
 lateral_p_gain:{what:'横向P方案中，每米横向偏差对应的转向修正增益。',up:'回到路线更积极，过大容易振荡或打满舵。',down:'修正较缓，可能较长时间偏在路线一侧。',watch:'仅“横向P + 航向P + 曲率前馈”使用；当前Pure Pursuit不受它影响。'},
 heading_p_gain:{what:'横向P方案中的航向误差修正增益。',up:'车头对齐更积极，但可能来回摆动。',down:'方向修正较慢，出弯后可能更久才能对齐。',watch:'仅横向P方案使用；先观察航向误差，再看是否伴随横向摆动。'},
 straight_speed:{what:'直线路段的速度目标，不代表电机一定能达到该速度。',up:'直道更快，但入弯前减速距离和停车距离也会增加。',down:'响应余量更大，完赛时间增加。',watch:'看目标/里程计速度差、PWM是否长期到上限；开启比例锁定后弯速同步变化。'},
 turn_speed:{what:'前视区间曲率超过现有阈值时使用的弯道速度目标。',up:'过弯更快，但横向惯性、外抛和跟踪误差可能增加。',down:'转弯余量更大，过慢可能受电机低速特性影响。',watch:'看两个桶与大弯的横向误差；比例锁定时调整它也会反算直线速度。'},
 acceleration:{what:'目标速度每秒允许增加的最大值，限制起步和恢复后的提速斜率。',up:'起步/恢复更快，但更容易冲、超调或打滑。',down:'加速更柔和，到达目标速度更慢。',watch:'观察斑马线后恢复阶段的速度曲线；这是目标斜率，不是保证的实际加速度。'},
 deceleration:{what:'目标速度每秒允许下降的最大值，也参与终点前目标减速。',up:'目标能更快降到弯速，但执行器不一定跟得上；终点目标减速距离也会变化。',down:'目标下降更缓，减速过渡更长；实际效果还取决于PWM响应。',watch:'对比入弯目标与实测速度；不改变斑马线、红灯的反向制动脉冲。'},
 speed_kp:{what:'速度PI的比例项：按“目标速度−实测速度”直接修正PWM。',up:'对速度误差反应更强，过大可能抖动、超调或频繁限幅。',down:'速度响应更平缓，但跟随目标更慢。',watch:'看速度误差与PWM同步变化；PWM已到上限时，单加Kp未必能再提速。'},
 speed_ki:{what:'速度PI的积分项：积累持续误差，补偿长期偏快或偏慢。',up:'更快消除持续偏差，但可能增加超调与恢复拖尾。',down:'积分影响更弱，可能留下稳定速度差。',watch:'现有积分有截断，停止时清零；先调前馈/Kp，再小幅调Ki。'},
 forward_pwm:{what:'正向速度PI的基础前馈PWM，误差修正在此基础上叠加。',up:'整体驱动力更大，低误差时也可能偏快。',down:'基础驱动力减小，可能起步困难或持续偏慢。',watch:'单位为协议PWM值；需满足基准≤前馈≤上限，看同速下误差和限幅。'},
 forward_min:{what:'实测速度超过目标0.04m/s时，现有代码将PWM限制到此值减1或更低。',up:'超速时允许的PWM更高，减速作用可能变弱。',down:'超速时更明显地减小驱动力，可能更容易掉速。',watch:'它不是输出硬下限，也不是反向刹车力度；主要看入弯超速段。'},
 forward_max:{what:'限制正向PWM的最大输出，工作台最高保持当前驱动边界1562。',up:'允许更大的正向输出，但可能增加加速突兀和超调。',down:'降低最大驱动力，也可能限制目标速度的实现。',watch:'不能超过当前启动驱动上限；降低时须同时满足前馈与起步PWM不高于它。'},
 startup_pwm:{what:'车辆尚未被确认移动时，用于短时起步补偿的PWM。',up:'更容易克服静摩擦，但起步可能更冲。',down:'起步更柔和，但可能启动慢或不动。',watch:'只在尚未移动且补偿时间窗口内生效；不是全程巡航PWM。'},
 startup_boost_s:{what:'起步补偿允许持续的最长时间；检测到移动后会提前结束。',up:'补偿窗口更长，但未及时检测到移动时可能更冲。',down:'补偿更短，可能不足以克服静摩擦。',watch:'结合起步PWM调；不要把正常定位/视觉预热等待当成电机起步慢。'},
 steering_right_pwm:{what:'右转最大范围的PWM端点；中位1500，可调至500。数值越小，允许右转范围越大。',up:'例如1050改为1100：收小右转极限，恢复原端点。',down:'例如1000改为990：允许再向右打10 µs。驱动指令下限500 µs，机械端点需实测。',watch:'该参数只控制右转端点。建议每次10–20，观察实际轮角和是否顶到机械限位；这不是舵机力矩。支持停稳后热应用。'},
 steering_right_scale:{what:'右转角度指令的倍率补偿，无倍率上限；最终输出仍受右转极限PWM约束，不是舵机电流或扭矩控制。',up:'相同道路转向需求下向右打舵更多；过大会多转或更早饱和。',down:'右转指令更轻，可能出现右弯转不过去。',watch:'右端点由右转幅度参数设置。看右弯航向误差，不能仅凭“感觉无力”一直加大。'},
 steering_left_scale:{what:'左转角度指令的倍率补偿，与右转倍率独立。',up:'相同需求下左转指令更大，过大容易多转。',down:'左转指令更轻，可能导致左弯外抛。',watch:'看左弯与出弯段；软件补偿不会增加舵机额定力矩或机械转角范围。'},
 steering_rate:{what:'限制软件转向指令每秒能变化多少弧度，不是实测舵机转速。',up:'转向指令变化更快，但可能出现急打舵、抖动或硬件跟不上。',down:'指令更平滑，但入弯和左右换向可能变慢。',watch:'对比指令曲线斜率与车体角速度；硬件响应仍需实测。'},
 gyro_enabled:{what:'在现有寻迹转向上增加陀螺仪角速度P反馈。0关闭、1开启；旧版本兼容默认0。',up:'设为1后，对参考角速度与实测角速度的差值作有上限的附加修正。',down:'设为0后恢复原寻迹转向输出。',watch:'只有实测速度至少0.25m/s且IMU有效新鲜时参与；停车制动不使用此反馈。先看有效覆盖率与转向残差，再核验路线横偏。'},
 gyro_kp:{what:'陀螺仪角速度内环的比例增益，初始0.12；按速度与左右转补偿换算成舵机附加指令，没有积分和微分项。',up:'同样角速度误差对应更大修正；执行延迟下过大可能振荡，达到端点后再增大不一定有效。',down:'减轻角速度纠偏，通常更缓和，但持续欠转可能恢复较慢。',watch:'同时看残差RMSE、正负交替、修正受限比例与路线误差；不能只凭残差正负决定增减。'},
 gyro_filter_tau:{what:'陀螺仪一阶低通滤波的时间常数，初始0.06秒；按每份新消息的源时间间隔更新。',up:'滤波更平滑，但反馈延迟增加，快速换向时可能滞后。',down:'反馈更快，但更多测量噪声进入转向修正。',watch:'对比原始与滤波角速度、弯道响应和直线摆动；重复读取同一帧不会重复滤波。'},
 gyro_max_correction:{what:'陀螺仪反馈最多额外修改多少舵机指令，初始0.04rad，约52PWM；最终仍受左右端点及转向变化率约束。',up:'允许更大的附加纠偏，但可能增加过冲与摆动；不能突破舵机端点。',down:'限制内环作用，降低过强修正，也可能留下持续转向误差。',watch:'看修正量与受限比例；若原寻迹已打满右舵，增大此值不能再扩大实际右转范围。'}
 };
 function ratio(values){const s=values.straight_speed,t=values.turn_speed;return Number.isFinite(s)&&s>0&&Number.isFinite(t)&&t>0?t/s:null}
 function linked(values,key,value,lockedRatio){const out={...values,[key]:value};if(!Number.isFinite(value)||value<=0||!Number.isFinite(lockedRatio)||lockedRatio<=0)return out;if(key==='straight_speed')out.turn_speed=Number((value*lockedRatio).toPrecision(12));else if(key==='turn_speed')out.straight_speed=Number((value/lockedRatio).toPrecision(12));return out}
 function runView(runs,current,comparison,followLatest){
  const id=(followLatest?runs[0]?.id:runs.find(r=>r.id===current)?.id)||runs[0]?.id||'';
  const selected=runs.find(r=>r.id===id);
  const baseline=comparison==='auto'?selected?.comparison?.baseline_id:comparison;
  return {id,latest:runs[0]?.id||'',key:JSON.stringify([id,comparison,selected,runs.find(r=>r.id===baseline)])};
 }
 function initialParameters(state){
  const live=state.online&&state.vehicle?.live?.tuning,next=state.online&&state.vehicle?.tuning;
  if(live?.values)return {...live,values:live.effective_values||live.values,hash:live.effective_hash||live.hash,id:live.version,source:'本轮控制器实际生效'};
  if(next?.values)return {...next,values:next.effective_values||next.values,hash:next.effective_hash||next.hash,id:next.version,source:'车端下次启动配置'};
  const last=state.runs?.find(r=>r.parameters?.length),used=last?.parameters.at(-1);
  if(used?.values)return {...used,source:'上一轮实际使用（'+last.id+'）；当前车端尚未确认'};
  const saved=state.versions?.at(-1);return saved?{...saved,source:'最近保存版本；尚无实测或车端确认'}:null;
 }
 root.TuningAid={guide,ratio,linked,runView,initialParameters};if(typeof module!=='undefined')module.exports=root.TuningAid;
})(typeof window==='undefined'?globalThis:window);

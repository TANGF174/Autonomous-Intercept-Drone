# 小火箭无人机最终交接文档

> 最终方案确认：2026-12-19
> 项目目录：`/home/ubuntu22/Autonomous-Intercept-Drone`
> PX4 目录：`/home/ubuntu22/PX4-Autopilot`
> ROS 2 工作区：`/home/ubuntu22/ros2_ws`

## 1. 最终结论

小火箭无人机部分到此结束，只保留两项成果：

1. **版本 B 小火箭尾座式模型及其稳定圆周飞行基线**；
2. **15 m/s、60° 斜交目标的最终视觉拦截方案：PNG 主导 + 温和 FOV 边缘保护**。

最终拦截链路：

```text
目标四旋翼起飞并加速到 15 m/s 单向直飞
  → 发射管理器按预计相机捕获窗口选择发射时机
  → 小火箭以 19 m/s、25° 仰角离架
  → PX4 转换为固定翼并由移动路径 + TECS 稳定速度和高度
  → 连续稳定 3 s 后发布 GUIDANCE_READY
  → YOLO 连续确认目标并申请控制权
  → 发射管理器停止发布设定值
  → 视觉 PNG 独占发布移动路径
  → 目标靠近视场边缘时温和 FOV 偏置介入
  → 真值距离 0.74 m 进入 0.8 m 成功半径
```

日志采样到的最小距离约为 `0.2 m`。目标真值不参与接管后的视觉制导，只用于发射前捕获窗口调度和接管后的距离评分。

## 2. 必须保持的设计原则

### 2.1 不使用预计算固定交会点

发射前预测只决定“何时发射，才能让目标在转换完成后位于可检测距离和视场内”。预测结果不会传给视觉导引器。

视觉接管后的中后段路线完全由相机检测框和 PNG 在线决定。移动路径点每个控制周期都会更新，不是固定交会点。

### 2.2 真值只用于调度和评分

接管后的控制输入仅来自：

- YOLO/跟踪器输出的检测框；
- 小火箭自身位置、速度与姿态；
- PNG 和 FOV 保护内部状态。

目标真值位置仅用于：

- 发射前预测相机捕获窗口；
- 记录当前距离和最小距离；
- 判断是否进入 `0.8 m` 成功半径。

### 2.3 控制权必须唯一

状态机：

```text
READY → ALIGNING → ARMING → LAUNCHING → CAPTURE
      → GUIDANCE_READY → GUIDANCE_ACTIVE
```

视觉节点连续检测到目标后调用：

```text
/rocket_launch/claim_guidance
```

服务成功时，发射管理器原子地停止发布 Offboard 设定值，视觉 PNG 随后独占发布。不得让两个节点同时控制 `/fmu/in/trajectory_setpoint`。

## 3. 保留的版本 B 稳定圆周模型

模型：`simulation/gz/models/rocket_quadtailsitter_b/`

主要特征：

- 质量约 `1.6 kg`；
- 惯量约 `Ixx=0.046`、`Iyy=0.039`、`Izz=0.023 kg·m²`；
- 四个真实 rotor link 与可见螺旋桨中心一致；
- 四个独立 `AdvancedLiftDrag` X 翼面板；
- 总等效翼面积约 `0.12 m²`；
- 前视相机话题 `/camera/image`；
- 固定翼阶段仍以四电机差动推力为主，可见舵面未接 PX4 servo。

启动：

```bash
cd /home/ubuntu22/Autonomous-Intercept-Drone
./run_rocket_quadtailsitter_b.sh
```

PX4 终端：

```text
param set MIS_TAKEOFF_ALT 30
param set NAV_LOITER_RAD 60
commander takeoff
commander mode auto:loiter
commander transition
```

代表性结果：

- `100 m` 指令形成约 `102.0 m` 圆，空速约 `21.6 m/s`；
- `60 m` 指令形成约 `62.8 m` 稳定圆，空速约 `22.7 m/s`；
- 60 m 圆持续约 104 s，没有增长型偏航振荡或电机持续触底。

约 60 m 是当前稳妥基线，不应把更小半径描述为已经具备充分裕度。

## 4. 最终拦截场景

### 4.1 几何与目标运动

- 小火箭发射航向：NED `90°`，向东；
- 发射仰角：`25°`；
- 发射速度：`19 m/s`；
- 目标初始 Gazebo ENU：`(206, 300)`；
- 目标全局 NED 原点偏置：北 `300 m`、东 `206 m`；
- 目标高度：`8 m`；
- 目标 NED 航向：`150°`；
- 目标最大速度：`15 m/s`；
- 目标加速度：`4 m/s²`；
- 目标与小火箭初始航向夹角：`60°`；
- 目标只做单向直线，不返航、不变向。

目标加速运动：

```text
t_a = v_max / a

t <= t_a:
  v(t) = a t
  s(t) = 1/2 a t²

t > t_a:
  v(t) = v_max
  s(t) = 1/2 a t_a² + v_max(t - t_a)
```

NED 平面方向：

```text
d_N = cos(ψ_T)
d_E = sin(ψ_T)
p_T(t) = p_T(0) + s(t)[d_N, d_E]
```

实现位于 `uav_target_sim/src/uav_target_sim.cpp` 的 `move_linear_one_way()`。

### 4.2 两阶段自动发射

第一阶段要求目标 PX4 实测水平速度：

```text
|v_T| >= 14 m/s
```

并连续稳定 `0.7 s`。

第二阶段预测 `T_ready=18.6 s` 后的捕获几何：

```text
p_T,pred = p_T,now + v_T,now T_ready
p_R,pred = p_R,0 + 295 m [cos(90°), sin(90°)]
h_R,pred = 7.3 m
```

自动发射门限：

```text
70 m <= predicted_range <= 90 m
|azimuth_error| <= 30°
|elevation_error| <= 12°
```

最新成功试验触发时预测距离 `75.2 m`、方位误差 `-17.9°`。

## 5. 相机 LOS 与 PNG

检测框中心误差：

```text
e_x = x + w/2 - W/2
e_y = y + h/2 - H/2
```

图像偏角：

```text
θ_x = atan2(e_x, f)
θ_y = atan2(e_y, f)
```

尾座式固定翼阶段使用实测速度方向作为相机前向基准，避免悬停机体系四元数引入约 90° 误差：

```text
χ = atan2(v_E, v_N)
γ = atan2(v_D, sqrt(v_N² + v_E²))
λ_az = χ + θ_x
λ_el = γ + θ_y + θ_boresight
```

相机俯仰补偿为 `-13°`。

离散 PNG：

```text
Δλ_k = wrap(λ_k - λ_{k-1})
χ_cmd,k+1 = χ_cmd,k + N Δλ_k
```

当前导航系数 `N=2.2`，并限制：

- 航迹方向与 LOS 最大偏置 `35°`；
- 航迹命令变化率 `15°/s`；
- 飞行路径角 `±6°`；
- 飞行路径角变化率 `3°/s`。

## 6. 温和 FOV 边缘保护

最终组合：

```text
χ_dot_cmd = N λ_dot + χ_dot_fov
```

中央安全区内 `χ_dot_fov=0`，完全由 PNG 主导。只有目标靠近水平图像边缘且仍向外运动时，FOV 项才平滑介入。

视场位置比例：

```text
ρ = |e_x| / (W/2)
u = clamp((ρ - 0.55) / (0.85 - 0.55), 0, 1)
b(u) = u²(3 - 2u)
```

边缘偏置：

```text
s = sign(θ_x)
θ_dot_out = max(0, s θ_dot_x)

χ_dot_fov = clamp(
  s b(u)(K_p|θ_x| + K_d θ_dot_out),
  -6°/s,
  +6°/s
)
```

当前 `K_p=0.55`、`K_d=0.18`。`6°/s` 与 `18.5 m/s`、约 `12°` 滚转能力相匹配：

```text
χ_dot_max ≈ g tan(12°) / 18.5 ≈ 6.5°/s
```

## 7. PX4 固定翼实现

固定翼不能像四旋翼一样直接横移或刹停。最终方案不直接发布原始滚转、俯仰和推力，而是让 PNG 生成连续路径，由 PX4 NPFG/TECS 实现。

每个周期在己机前方 `L=35 m` 创建移动路径点：

```text
p_sp,N = p_N + L cos(χ_cmd)
p_sp,E = p_E + L sin(χ_cmd)
v_sp,N = V_cmd cos(χ_cmd)
v_sp,E = V_cmd sin(χ_cmd)
```

高度路径：

```text
D_dot_sp = clamp(V_cmd sin(γ_cmd), ±2 m/s)
```

高度限制为 `5～20 m`。`TrajectorySetpoint.acceleration` 保持为 NaN，不注入额外曲率或尾追控制。

### 7.1 末端速度

视觉巡航命令 `18.5 m/s`，允许范围 `17～20 m/s`。检测框变大时逐渐降低到 `17 m/s`：

```text
q = clamp((max(w,h) - 14) / (60 - 14), 0, 1)
V_cmd = 18.5 + q(17.0 - 18.5)
```

该减速只使用检测框尺寸，不使用目标真值距离。

## 8. 最终参数

发射与捕获：

```text
launch_heading_deg             = 90
launch_elevation_deg           = 25
launch_speed_mps               = 19
capture_distance_m             = 55
capture_altitude_gain_m        = 10
capture_target_speed_mps       = 20
capture_stable_s               = 3
capture_min_speed_mps          = 18
capture_max_speed_mps          = 22
guidance_ready_distance_m      = 45
```

固定翼 PX4：

```text
FW_AIRSPD_STALL = 12
FW_AIRSPD_MIN   = 15
FW_AIRSPD_TRIM  = 18
FW_AIRSPD_MAX   = 22
FW_THR_TRIM     = 0.25
FW_THR_MAX      = 0.45
VT_ARSP_TRANS   = 17
VT_F_TRANS_DUR  = 2.0
```

视觉：

```text
navigation_gain                = 2.2
cruise_speed_mps               = 18.5
terminal_speed_mps             = 17
max_course_los_offset_deg      = 35
max_course_rate_deg_s          = 15
fov_guard_start_fraction       = 0.55
fov_guard_full_fraction        = 0.85
fov_guard_kp                   = 0.55
fov_guard_kd                   = 0.18
fov_guard_rate_limit_deg_s     = 6
path_lookahead_m               = 35
hit_radius_m                   = 0.8
```

YOLO：

```text
detector_conf_threshold = 0.25
business_conf_threshold = 0.25
enable_tracking         = true
```

## 9. 最终成功结果

最新保留日志：2026-12-17 23:20 左右。

```text
目标实测稳定巡航速度：15.3 m/s
发射初速度 ENU：(17.22, 0.00, 8.03) m/s
发射到视觉接管：约 13.7 s
自动调度触发到视觉接管：约 18.7 s
视觉接管距离：74.0 m
接管到进入成功半径：约 7.6 s
首次成功距离：0.74 m
日志采样最小距离：约 0.2 m
```

接管后，目标从图像中央区域逐步靠近边缘，FOV 偏置从 `0` 平滑增加到 `-6°/s`，速度命令从 `18.5 m/s` 降至 `17 m/s`，最终进入 `0.8 m` 成功半径。

## 10. 最终文件结构

### 模型与场景

- `simulation/gz/models/rocket_quadtailsitter_b/`
- `simulation/gz/models/rocket_launcher/`
- `simulation/gz/plugins/rocket_launch_impulse/`
- `simulation/gz/worlds/rocket_quadtailsitter_b_world.sdf`
- `simulation/gz/worlds/rocket_intercept_world.sdf`
- `simulation/gz/config/rocket_intercept.yaml`
- `simulation/gz/rocket_quadtailsitter_b_bridge.yaml`
- `simulation/gz/quadtailsitter_camera_server.config`

### 最终控制链路

- `run_rocket_quadtailsitter_b.sh`：稳定圆周模型；
- `run_rocket_intercept_test.sh`：最终拦截入口；
- `run_rocket_intercept_stack.sh`：完整仿真进程启动器；
- `uav_launch_manager/uav_launch_manager/launch_manager.py`：发射、稳定与控制权交接；
- `uav_target_sim/`：15 m/s 单向直线目标；
- `uav_vision_dectect/`：YOLO 与跟踪；
- `uav_rocket_vision_png/`：最终 PNG + FOV 路径控制；
- `tools/build_rocket_intercept_stack.sh`：构建目标、检测和制导节点；
- `tools/build_rocket_launch_manager.sh`：构建发射管理器；
- `tools/build_rocket_launch_plugin.sh`：构建发射插件。

### 结果证据

- `rocket_launch_manager.log`
- `rocket_intercept_guidance.log`
- `rocket_intercept_target_control.log`
- `rocket_intercept_target_px4.log`
- `rocket_intercept_yolo.log`
- `latest_success_target_aligned.png`
- `tools/plot_intercept_topdown.py`

轨迹图当前使用目标航向对齐坐标，纵轴 100%，横轴 90%。

## 11. 启动与绘图

最终拦截：

```bash
cd /home/ubuntu22/Autonomous-Intercept-Drone
./run_rocket_intercept_test.sh
```

无 GUI：

```bash
ENABLE_GUI=0 ./run_rocket_intercept_test.sh
```

重新构建：

```bash
./tools/build_rocket_launch_plugin.sh
./tools/build_rocket_launch_manager.sh
./tools/build_rocket_intercept_stack.sh
```

重新生成轨迹图：

```bash
python3 tools/plot_intercept_topdown.py \
  --output latest_success_target_aligned.png
```

## 12. 仿真限制

- 强制解锁码 `21196`、`from_external=False`、`FD_FAIL_P=85`、`FD_ESCS_EN=0` 仅用于 SITL；
- 20 m/s 左右的发射和固定翼参数不能直接换算成真实发射器规格；
- 当前气动是面板近似，不包含完整失速、旋涡、机体遮挡或柔性；
- 可见舵面没有接入控制分配；
- 当前结论来自一个代表性成功试验，若继续研究应先重复运行并统计成功率；
- 命中后目标越过并离开前视相机是固定翼的自然限制，不影响已完成的 0.8 m 判定。

## 13. 仓库注意事项

- 根目录文本日志每次运行会被覆盖，重要试验应提前归档；
- PX4 ULog 位于 `.px4-sitl/` 下的时间戳目录；
- 当前工作树仍含原项目自身的其他无人机包，不属于小火箭最终链路，不应随意删除；
- 不要执行 `git reset --hard` 或大范围清理原项目文件。

## 14. 新对话开场语

```text
请先完整阅读 /home/ubuntu22/Autonomous-Intercept-Drone/handoff.md。小火箭项目已经定版：保留版本 B 稳定圆周模型，以及 15 m/s、60° 斜交目标的“PNG 主导 + 温和 FOV 边缘保护”视觉拦截。接管后由 PNG 生成移动路径，PX4 NPFG/TECS 实现固定翼控制；不使用固定交会点、目标真值闭环、直接姿态控制、曲率前馈或强制尾追增强。最新成功距离 0.74 m，日志最小约 0.2 m。
```

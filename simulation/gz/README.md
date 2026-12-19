# 小火箭无人机 Gazebo 仿真

该目录只保留两条已验证主线：

1. 版本 B 小火箭四旋翼尾座式的稳定固定翼圆周飞行；
2. 版本 B 小火箭对 15 m/s、60° 斜交目标的最终视觉拦截。

## 保留的模型

- `models/rocket_quadtailsitter_b/`：约 1.6 kg 的小火箭尾座式模型，四个独立 X 翼气动面、前视相机和四电机差动推力控制；
- `models/rocket_launcher/`：25° 倾斜发射架；
- `plugins/rocket_launch_impulse/`：释放发射架并施加约 0.2 s 有限物理推力。

四块可见舵面尚未接入 PX4 servo。当前仍是 Gazebo 工程近似模型，不是 CFD 或真实飞行认证模型。

## 稳定圆周模型

```bash
cd /home/ubuntu22/Autonomous-Intercept-Drone
./run_rocket_quadtailsitter_b.sh
```

PX4 终端中：

```text
param set MIS_TAKEOFF_ALT 30
param set NAV_LOITER_RAD 60
commander takeoff
commander mode auto:loiter
commander transition
```

已验证约 60 m 指令可形成约 62.8 m 稳定圆周，代表空速约 22.7 m/s。详细结果见 `README_rocket_quadtailsitter_b.md`。

## 最终视觉拦截

```bash
cd /home/ubuntu22/Autonomous-Intercept-Drone
./run_rocket_intercept_test.sh
```

最终链路：

```text
15 m/s 单向直线目标
  → 两阶段发射窗口调度
  → 25° 倾斜发射与固定翼转换
  → 连续 3 s 稳定直飞
  → YOLO 锁定
  → PNG 主导 + 温和 FOV 边缘保护
  → PX4 NPFG/TECS 实现移动视觉路径
```

当前成功基线在真值距离 0.74 m 时进入 0.8 m 成功半径，日志采样最小距离约 0.2 m。真值只用于发射前捕获窗口调度和接管后的评分，不参与接管后的视觉制导。

## 关键文件

- `worlds/rocket_quadtailsitter_b_world.sdf`：稳定圆周场景；
- `worlds/rocket_intercept_world.sdf`：最终拦截场景；
- `config/rocket_intercept.yaml`：发射、捕获与接管参数；
- `rocket_quadtailsitter_b_bridge.yaml`：相机到 `/camera/image` 的 ROS 2 桥接；
- `quadtailsitter_camera_server.config`：关闭不需要的 GstCameraSystem，保留原始图像传感器。

完整交接见项目根目录 `handoff.md`。

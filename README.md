# 炒茶机械臂 — Tea Frying Robot

基于 SO-ARM101 六自由度机械臂 + LeRobot 模仿学习 + PID 温控 + OpenCV 视觉，复现绿茶杀青（炒青）工序。

## 快速开始

### 1. 硬件连接

```
┌──────────┐    串口     ┌───────────┐    SPI     ┌────────────┐
│ Arduino  │◄───────────│ MAX6675 x2 │◄─────────│ K型热电偶 x2 │
│  Nano    │    PWM      └───────────┘           └────────────┘
│          │─────────────► SSR ──► 电磁炉 (220V)
│          │
│          │    USB       ┌──────────┐
│          │◄────────────│ 上位机     │
└──────────┘             │ (PC/Jetson)│
                          └──────────┘
                               │ USB
                          ┌────┴────┐
                          │ 摄像头   │
                          └─────────┘
```

### 2. Arduino 固件烧录

```bash
# 用 Arduino IDE 打开
arduino/tea_wok_controller/tea_wok_controller.ino

# 选择板子: Arduino Nano (ATmega328P Old Bootloader)
# 选择端口, 点击上传
```

### 3. Python 环境

```bash
cd python
pip install -r requirements.txt
pip install lerobot    # 机械臂控制框架
```

### 4. 启动系统

```bash
# 演示模式 (温控 + 视觉, 不需要机械臂)
python tea_frying_controller.py --port COM3 --mode demo

# 完整模式 (需要 SO-101 机械臂 + LeRobot)
python tea_frying_controller.py --port COM3 --mode full --policy outputs/tea_frying_act

# 同时录制数据
python tea_frying_controller.py --port COM3 --mode demo --record
```

### 5. 录制炒茶示范

```bash
# 1) 校准机械臂
lerobot-calibrate --robot-type so101_follower

# 2) 遥操作录制
lerobot-teleoperate --leader so101_leader --follower so101_follower
lerobot-record --robot-path lerobot/so101_follower --camera 0 --fps 30 \
  --repo-id my-org/tea-frying-v1 --episode 0

# 3) 训练策略
lerobot-train --policy act --dataset.repo-id my-org/tea-frying-v1 \
  --output_dir outputs/tea_frying_act --training.offline_steps 100000

# 4) 部署
python tea_frying_controller.py --mode full --policy outputs/tea_frying_act
```

## 项目结构

```
tea-frying-robot/
├── arduino/
│   └── tea_wok_controller/
│       └── tea_wok_controller.ino    # PID 温控固件
├── python/
│   ├── tea_frying_controller.py      # 主控程序
│   └── requirements.txt
├── stl/
│   └── spatula_design_notes.h        # 炒茶铲设计说明
└── README.md
```

## 硬件清单

见 plan 文件或 `spatula_design_notes.h` 中的详细 BOM。

## 安全警告

- 锅温可达 280°C, 请保持安全距离
- 220V 交流回路务必与低压控制回路隔离
- 首次运行须有人在场, 确认紧急停止功能正常
- 建议在通风良好处操作 (茶叶加热产生烟气)

#!/usr/bin/env python3
"""
炒茶机械臂主控程序 — DayLog Tea Frying Controller

使用方法:
  python tea_frying_controller.py --policy outputs/tea_frying_act

依赖: lerobot, opencv-python, pyserial, torch, numpy
"""

import argparse
import json
import os
import signal
import sys
import time
from dataclasses import dataclass
from datetime import datetime

import cv2
import numpy as np
import serial

# ── 配置文件 ──────────────────────────────────────────────────


@dataclass
class Config:
    # 串口
    arduino_port: str = "/dev/ttyUSB0"  # Windows: "COM3"
    arduino_baud: int = 115200

    # 摄像头
    camera_index: int = 0
    camera_width: int = 640
    camera_height: int = 480
    camera_fps: int = 30

    # 温度曲线 (°C)
    temp_curve: tuple = (280, 280, 260, 240, 220, 200, 180)

    # 视觉参数
    green_hsv_low: tuple = (35, 40, 40)
    green_hsv_high: tuple = (85, 255, 255)
    green_done_threshold: float = 75.0  # G 通道均值 < 此值 = 杀青完成
    green_burn_threshold: float = 60.0  # G 通道均值 < 此值 = 过火

    # 安全
    max_wok_temp: float = 320.0
    emergency_stop_on_temp: bool = True

    # 录制
    record_dir: str = "recordings"
    episode_timeout: int = 300  # 每段最长 5 分钟


# ── 硬件驱动 ──────────────────────────────────────────────────


class WokController:
    """炒茶锅温控器 (Arduino PID)"""

    def __init__(self, port: str, baud: int = 115200):
        self.ser = serial.Serial(port, baud, timeout=1)
        time.sleep(2)  # Arduino 复位等待
        self._flush()
        self.temperature = 25.0
        self.setpoint = 0.0
        self.pid_output = 0
        self.stage = 0
        self.pid_enabled = False

    def _flush(self):
        while self.ser.in_waiting:
            self.ser.readline()

    def set_temp(self, target_c: float):
        self.ser.write(f"T:{target_c:.0f}\n".encode())

    def stop(self):
        self.ser.write(b"STOP\n")

    def set_stage(self, stage: int):
        self.ser.write(f"STAGE:{stage}\n".encode())

    def start_curve(self):
        self.ser.write(b"CURVE\n")

    def update(self) -> dict:
        """读取串口状态, 返回 {temp, setpoint, output, stage, pid_on}"""
        while self.ser.in_waiting:
            line = self.ser.readline().decode().strip()
            if line.startswith("STATUS:"):
                parts = line[7:].split(",")
                for p in parts:
                    k, _, v = p.partition("=")
                    if k == "T":
                        self.temperature = float(v)
                    elif k == "SP":
                        self.setpoint = float(v)
                    elif k == "OUT":
                        self.pid_output = int(v)
                    elif k == "STAGE":
                        self.stage = int(v)
                    elif k == "PID":
                        self.pid_enabled = (v == "ON")
            elif line.startswith("EMERGENCY:"):
                print(f"[WARN] 紧急停止: {line[10:]}")
            elif line.startswith("AUTO_ADVANCE:"):
                print(f"[INFO] 温度曲线推进: {line[14:]}")
        return {
            "temp": self.temperature,
            "setpoint": self.setpoint,
            "output": self.pid_output,
            "stage": self.stage,
            "pid_on": self.pid_enabled,
        }

    def close(self):
        self.stop()
        self.ser.close()


class TeaVision:
    """茶叶计算机视觉监控"""

    def __init__(self, camera_index: int = 0, width: int = 640, height: int = 480, fps: int = 30):
        self.cap = cv2.VideoCapture(camera_index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)

        self.hsv_low = np.array([35, 40, 40])
        self.hsv_high = np.array([85, 255, 255])

    def read(self):
        ret, frame = self.cap.read()
        if not ret:
            return None
        return frame

    def analyze(self, frame) -> dict:
        """分析茶叶颜色, 返回 {green_mean, is_done, is_burned, hsv_mask}"""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_low, self.hsv_high)

        if np.sum(mask) < 100:  # 绿色区域太小, 可能没拍到茶叶
            return {"green_mean": 0, "is_done": False, "is_burned": False, "mask": mask}

        green_mean = cv2.mean(frame, mask=mask)[1]  # G 通道
        return {
            "green_mean": round(green_mean, 1),
            "is_done": green_mean < 75,
            "is_burned": green_mean < 60,
            "mask": mask,
        }

    def annotate(self, frame, vision_result: dict):
        """在画面上叠加诊断信息"""
        g = vision_result["green_mean"]
        status = "DONE" if vision_result["is_done"] else "FIRING"
        if vision_result["is_burned"]:
            status = "BURNED!"

        overlay = frame.copy()
        # 绿色区域高亮
        overlay[vision_result["mask"] > 0] = (0, 255, 0)
        frame = cv2.addWeighted(frame, 0.7, overlay, 0.3, 0)

        cv2.putText(frame, f"G-mean: {g:.0f}  {status}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        return frame

    def close(self):
        self.cap.release()


# ── 策略接口 ──────────────────────────────────────────────────


class TeaFryingPolicy:
    """炒茶策略包装 (LeRobot ACT / Diffusion)"""

    def __init__(self, policy_path: str):
        print(f"[INFO] 加载策略: {policy_path}")
        # 实际使用 LeRobot 加载模型
        # from lerobot.policies import ACTPolicy
        # self.policy = ACTPolicy.from_pretrained(policy_path)
        # self.policy.eval()
        self.policy_path = policy_path
        self.policy = None  # 替换为实际加载
        self.device = "cuda"  # 或 "cpu"

    def predict(self, observation: dict) -> np.ndarray:
        """输入观察, 输出动作 (关节角度数组)"""
        if self.policy is None:
            # 未加载真实模型时的占位输出
            return np.zeros(6, dtype=np.float32)
        with torch.no_grad():
            action = self.policy.predict(observation)
        return action.cpu().numpy()


# ── 主循环 ──────────────────────────────────────────────────


class TeaFryingController:
    """炒茶主控制器"""

    def __init__(self, config: Config, policy_path: str = None):
        self.cfg = config
        self.wok = WokController(config.arduino_port, config.arduino_baud)
        self.vision = TeaVision(
            config.camera_index,
            config.camera_width,
            config.camera_height,
            config.camera_fps,
        )
        self.policy = TeaFryingPolicy(policy_path) if policy_path else None
        self.running = False
        self.current_stage = 0
        self.start_time = None

        # 创建录制目录
        os.makedirs(config.record_dir, exist_ok=True)

        # 信号处理
        signal.signal(signal.SIGINT, self._sig_handler)
        signal.signal(signal.SIGTERM, self._sig_handler)

    def _sig_handler(self, signum, frame):
        print("\n[INFO] 收到退出信号, 正在安全停止...")
        self.shutdown()

    def shutdown(self):
        self.running = False
        self.wok.stop()
        self.wok.close()
        self.vision.close()
        print("[INFO] 系统已安全停止")
        sys.exit(0)

    def run_demo(self):
        """演示模式: 只用 PID 温控 + CV, 不控制机械臂"""
        print("=" * 50)
        print("  炒茶机械臂 — 演示模式")
        print("  温控 + 视觉监控 (无机械臂)")
        print("=" * 50)

        self.running = True
        self.start_time = time.time()
        self.wok.start_curve()

        last_report = 0
        frame_count = 0

        while self.running:
            # ── 1. 摄像头 ──
            frame = self.vision.read()
            if frame is None:
                time.sleep(0.01)
                continue
            frame_count += 1

            # ── 2. 视觉分析 ──
            result = self.vision.analyze(frame)
            annotated = self.vision.annotate(frame.copy(), result)

            # ── 3. 温控 ──
            status = self.wok.update()

            # ── 4. 安全检查 ──
            if self.cfg.emergency_stop_on_temp and status["temp"] > self.cfg.max_wok_temp:
                print(f"[EMERGENCY] 锅温过高: {status['temp']:.0f}°C")
                self.wok.stop()
                break

            if result["is_burned"]:
                print("[WARN] 检测到过火, 停止加热")
                self.wok.stop()
                break

            if result["is_done"] and status["stage"] >= len(self.cfg.temp_curve) - 1:
                print("[INFO] 杀青完成!")
                self.wok.stop()
                break

            # ── 5. 每秒状态输出 ──
            if time.time() - last_report > 1.0:
                elapsed = time.time() - self.start_time
                print(
                    f"  [{elapsed:5.0f}s] "
                    f"锅温={status['temp']:5.1f}°C "
                    f"目标={status['setpoint']:4.0f}°C "
                    f"G均值={result['green_mean']:4.0f} "
                    f"阶段={status['stage']} "
                    f"FPS={frame_count / (time.time() - last_report):.0f}"
                )
                frame_count = 0
                last_report = time.time()

            # ── 6. 超时 ──
            if time.time() - self.start_time > self.cfg.episode_timeout:
                print("[INFO] 到达最长时长限制")
                self.wok.stop()
                break

            # ── 7. 窗口显示 ──
            cv2.imshow("Tea Frying Monitor", annotated)
            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("s"):
                self.wok.stop()
            elif key == ord("r"):
                self.wok.start_curve()

        self.wok.stop()
        cv2.destroyAllWindows()

    def run_with_robot(self):
        """完整模式: PID 温控 + CV + 机械臂策略推理"""
        print("[INFO] 完整模式需要 LeRobot + SO-101 机械臂连接")
        print("[INFO] 当前为框架代码, 请按实际硬件修改 lerobot 调用")
        # 此处根据实际 LeRobot API 填写; 框架同 run_demo()
        self.run_demo()


# ── CLI ──────────────────────────────────────────────────────


def main():
    parser = argparse.ArgumentParser(description="炒茶机械臂控制系统")
    parser.add_argument("--port", default="/dev/ttyUSB0",
                        help="Arduino 串口 (Windows: COM3, Linux: /dev/ttyUSB0)")
    parser.add_argument("--camera", type=int, default=0,
                        help="摄像头索引")
    parser.add_argument("--policy", default=None,
                        help="LeRobot 训练好的策略路径")
    parser.add_argument("--mode", choices=["demo", "full"], default="demo",
                        help="运行模式: demo (温控+视觉), full (加机械臂)")
    parser.add_argument("--record", action="store_true",
                        help="录制视频和传感器数据")
    args = parser.parse_args()

    config = Config(
        arduino_port=args.port,
        camera_index=args.camera,
    )

    ctrl = TeaFryingController(config, policy_path=args.policy)

    try:
        if args.mode == "full":
            ctrl.run_with_robot()
        else:
            ctrl.run_demo()
    except KeyboardInterrupt:
        ctrl.shutdown()


if __name__ == "__main__":
    main()

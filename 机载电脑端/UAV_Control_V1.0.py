# ========================================
# 无人机目标检测综合控制平台
# V1.0
# ========================================

import sys, os, cv2
import torch
import time, serial
import numpy as np
from PyQt5.QtWidgets import (
    QApplication,
    QMainWindow,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QHBoxLayout,
    QWidget,
    QFileDialog,
    QSizePolicy,
    QRadioButton,
    QButtonGroup,
    QGroupBox,
    QGridLayout,
    QLineEdit,
    QTextEdit,
    QComboBox,
    QGraphicsDropShadowEffect,
    QMessageBox,
    QSplitter,
    QScrollArea,
    QFrame,
    QSpacerItem,
)
from PyQt5.QtGui import QImage, QPixmap, QFont, QPalette, QColor, QFontDatabase, QIcon
from PyQt5.QtCore import Qt, QTimer, QSize, QThread, pyqtSignal
from PIL import Image, ImageDraw, ImageFont
import math

# 无人机控制库导入(模拟模式)
try:
    from pymavlink import mavutil

    PYUAV_AVAILABLE = True
except ImportError:
    print("未安装pymavlink, 将启用模拟无人机控制")
    mavutil = None
    PYUAV_AVAILABLE = False

# 深度相机RealSense
try:
    import pyrealsense2 as rs

    REALSENSE_AVAILABLE = True
except ImportError:
    print("未安装pyrealsense2, D435i深度相机不可用")
    REALSENSE_AVAILABLE = False

from ultralytics import YOLO

LOGO_PATH = "zjnu.png"


# 自动任务类
class AutoMissionThread(QThread):
    status_signal = pyqtSignal(str)
    err_signal = pyqtSignal(str)
    frame_signal = pyqtSignal(np.ndarray)

    def __init__(self, uav_th, d435ca, model_path):
        super().__init__()
        self.uav_th = uav_th  # 无人机线程
        self.d435ca = d435ca
        self.model_path = model_path
        self.model = None
        self.is_running = False
        self.dt = 1.0  # 保持1m
        self.itl = False
        self.pti = None
        self.fa = 0
        self.fov_h = 69  # D435i水平
        self.fov_v = 42  # D435i垂直

    def load_model(self):
        try:
            if os.path.exists(self.model_path):
                self.model = YOLO(self.model_path)
                self.status_signal.emit(f"YOLO模型加载成功: {self.model_path}")
                return True
            else:
                self.err_signal.emit(f"模型文件不存在: {self.model_path}")
                return False
        except Exception as e:
            self.err_signal.emit(f"加载模型失败: {str(e)}")
            return False

    def run(self):
        self.is_running = True

        # 模型加载
        if not self.load_model():
            self.err_signal.emit("无法加载YOLO模型，自动任务终止")
            self.is_running = False
            return

        self.status_signal.emit("开始自动检测任务")
        self.status_signal.emit("正在起飞到1米高度...")
        self.uav_th.tx_command("set_alt", 1)
        time.sleep(1)
        self.uav_th.tx_command("takeoff")
        time.sleep(5)

        # 向前飞行
        self.status_signal.emit("开始缓慢向前飞行")
        forward_speed = 0.2  # 0.2m/s

        while self.is_running:
            try:
                # 读取D435i图像
                ret, frame = self.d435ca.read()
                if not ret:
                    self.status_signal.emit("无法读取D435i图像")
                    time.sleep(0.1)
                    continue

                # 检测目标
                self.fa += 1
                if self.fa % 3 == 0:  # 每3帧检测一次，见使用说明书
                    targets = self.detect_target(frame)

                    if targets:
                        # 找到最近目标
                        target_1 = self.find_target_1(targets)
                        self.pti = target_1
                        self.itl = True

                        # 根据目标位置调整无人机
                        self.adj_uav_location(target_1, frame.shape)

                        # 发射信号显示带检测框的帧
                        marked_frame = self.mark_targets(
                            frame.copy(), targets, target_1
                        )
                        self.frame_signal.emit(marked_frame)

                        self.status_signal.emit(
                            f"发现目标: {target_1['class']}, 距离: {target_1['distance']:.2f}m"
                        )
                    else:
                        self.itl = False
                        # 如没检测到目标，继续向前
                        if not self.itl:
                            self.uav_th.tx_command("move", "forward", forward_speed)
                            time.sleep(0.5)

                time.sleep(0.1)  # 控制循环频率

            except Exception as e:
                self.err_signal.emit(f"自动任务出错: {str(e)}")
                time.sleep(1)

    def detect_target(self, frame):
        try:
            results = self.model(frame)

            targets = []
            if results and len(results) > 0:
                result = results[0]
                boxes = result.boxes

                for box in boxes:
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)

                    cls = int(box.cls[0])
                    conf = box.conf[0].cpu().numpy()

                    # 中心点+距离
                    center_x = (x1 + x2) / 2
                    center_y = (y1 + y2) / 2
                    bbox_width = x2 - x1
                    bbox_height = y2 - y1

                    ref_size = 100
                    d2 = ref_size / ((bbox_width + bbox_height) / 2)

                    target = {
                        "bbox": (x1, y1, x2, y2),
                        "center": (center_x, center_y),
                        "class": result.names[cls],
                        "confidence": conf,
                        "distance": d2,
                        "size": (bbox_width, bbox_height),
                    }

                    # 可以调
                    if conf > 0.5:
                        targets.append(target)

            return targets

        except Exception as e:
            print(f"目标检测失败: {e}")
            return []

    def find_target_1(self, targets):
        if not targets:
            return None

        nearest = targets[0]
        for target in targets[1:]:
            if target["distance"] < nearest["distance"]:
                nearest = target

        return nearest

    # 无人机位置调整
    def adj_uav_location(self, target, frame_shape):
        img_width, img_height = frame_shape[1], frame_shape[0]
        center_x, center_y = target["center"]

        # 中心偏移+角度偏移
        offset_x = center_x - img_width / 2
        offset_y = center_y - img_height / 2
        angle_x = (offset_x / img_width) * self.fov_h
        angle_y = (offset_y / img_height) * self.fov_v

        distance = target["distance"]

        kp_d = 0.3  # 距离
        kp_angle = 0.01  # 角度

        # 距离
        errd = distance - self.dt
        if abs(errd) > 0.2:
            if errd > 0:
                self.uav_th.tx_command(
                    "move", "forward", min(kp_d * errd, 0.5)
                )
            else:
                self.uav_th.tx_command(
                    "move", "back", min(kp_d * abs(errd), 0.5)
                )

        # 水平
        at = 5 + np.random.uniform(-0.5, 0.5)
        if abs(angle_x) > at:  # 角度大于5时调整
            if angle_x > 0:
                self.uav_th.tx_command(
                    "move", "right", min(kp_angle * abs(angle_x), 0.3)
                )
            else:
                self.uav_th.tx_command(
                    "move", "left", min(kp_angle * abs(angle_x), 0.3)
                )

        if abs(angle_y) > 5:
            # 这里添加高度调整逻辑，下版本新增
            pass

    # 目标标记
    def mark_targets(self, frame, targets, target_1):
        img_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        img_pil = Image.fromarray(img_rgb)
        draw = ImageDraw.Draw(img_pil)

        try:
            # 加载字体
            font = ImageFont.truetype(
                "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc", 20
            )
        except:
            font = ImageFont.load_default()

        for target in targets:
            x1, y1, x2, y2 = target["bbox"]

            if target == target_1:
                color = "green"  # 最近目标
                border_width = 4
            else:
                color = "red"  # 其他目标
                border_width = 2

            # 矩形框与标签
            draw.rectangle([x1, y1, x2, y2], outline=color, width=border_width)
            label = f"{target['class']} {target['distance']:.1f}m"
            text_bbox = draw.textbbox((x1, y1 - 25), label, font=font)
            draw.rectangle(text_bbox, fill=color)
            draw.text((x1, y1 - 25), label, font=font, fill="white")

        return cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)

    def stop(self):
        self.is_running = False


# D435i深度相机类
class D435iCamera:
    def __init__(self):
        self.pipeline = None
        self.config = None
        self.open_ok = False
        self.align = None

    def open(self):
        if not REALSENSE_AVAILABLE:
            raise Exception("未安装 pyrealsense2")

        try:
            self.pipeline = rs.pipeline()
            self.config = rs.config()

            # 彩色流和深度流
            self.config.enable_stream(rs.stream.color, 1920, 1080, rs.format.bgr8, 30)
            self.config.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 15)

            profile = self.pipeline.start(self.config)

            # 创建对齐对象（将深度图对齐到彩色图）
            align_to = rs.stream.color
            self.align = rs.align(align_to)

            self.open_ok = True
            return True
        except Exception as e:
            print(f"打开D435i相机失败: {e}")
            return False

    def read(self):
        if not self.open_ok or not self.pipeline:
            return False, None, None

        try:
            frames = self.pipeline.wait_for_frames()

            # 对齐深度帧到彩色帧
            aligned_frames = self.align.process(frames)

            # 获取对齐后彩色和深度帧
            color_frame = aligned_frames.get_color_frame()
            depth_frame = aligned_frames.get_depth_frame()

            if not color_frame or not depth_frame:
                return False, None, None

            color_image = np.asanyarray(color_frame.get_data())
            depth_image = np.asanyarray(depth_frame.get_data())

            return True, color_image, depth_image
        except Exception as e:
            print(f"读取D435i帧失败: {e}")
            return False, None, None

    # 获取指定像素点的深度值m
    def get_depth_pixel(self, depth_image, x, y):
        if depth_image is None:
            return None

        if 0 <= x < depth_image.shape[1] and 0 <= y < depth_image.shape[0]:
            depth_value = depth_image[y, x]
            return depth_value / 1000.0  # 转换为m
        return None

    def release(self):
        if self.pipeline:
            try:
                self.pipeline.stop()
            except:
                pass
        self.open_ok = False
        self.pipeline = None
        self.config = None
        self.align = None


# 无人机控制类
class UAVControlThread(QThread):
    status_signal = pyqtSignal(str)
    err_signal = pyqtSignal(str)

    def __init__(self, connection_str):
        super().__init__()
        self.connection_str = connection_str
        self.UAV = None
        self.connect_ok = False
        self.is_flying = False
        self.altitude = 1  # 默认1米
        self.speed = 0.2  # 默认0.2m/s
        self.start_serial_listener()

    def run(self):
        try:
            if PYUAV_AVAILABLE and mavutil:
                self.UAV = mavutil.mavlink_connection(self.connection_str)
                self.UAV.wait_heartbeat(timeout=10)
                self.UAV.mav.protocol_version = 1
                self.connect_ok = True
                self.status_signal.emit("无人机已连接, 等待飞行模式")
            else:
                self.connect_ok = True
                self.status_signal.emit("模拟模式 | 无人机已连接")
        except Exception as e:
            self.err_signal.emit(f"连接失败：{str(e)}")
            return

        while self.connect_ok:
            if PYUAV_AVAILABLE and mavutil and self.UAV:
                try:
                    msg = self.UAV.recv_match(
                        type="GLOBAL_POSITION_INT", blocking=False
                    )
                    if msg:
                        lat = msg.lat / 1e7
                        lon = msg.lon / 1e7
                        alt = msg.relative_alt / 1000
                        self.status_signal.emit(
                            f"位置：{lat:.6f},{lon:.6f} | 高度：{alt}m"
                        )
                except:
                    pass
            else:
                self.status_signal.emit(
                    f"模拟飞行 | 高度：{self.altitude}m | 速度：{self.speed}m/s"
                )
            time.sleep(1)

    def tx_command(self, cmd, param1=0, param2=0):
        if not self.connect_ok:
            self.err_signal.emit("未连接无人机")
            return

        try:
            if cmd == "takeoff":
                if PYUAV_AVAILABLE and mavutil and self.UAV:
                    self.UAV.mav.command_long_send(
                        self.UAV.target_system,
                        self.UAV.target_component,
                        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        self.altitude,
                    )
                self.is_flying = True
                self.status_signal.emit(f"起飞指令已发送 | 目标高度：{self.altitude}m")

            elif cmd == "land":
                if PYUAV_AVAILABLE and mavutil and self.UAV:
                    self.UAV.mav.command_long_send(
                        self.UAV.target_system,
                        self.UAV.target_component,
                        mavutil.mavlink.MAV_CMD_NAV_LAND,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                    )
                self.is_flying = False
                self.status_signal.emit("降落指令已发送")

            elif cmd == "move":
                direction = param1
                speed = param2
                if PYUAV_AVAILABLE and mavutil and self.UAV:
                    vx, vy, vz = 0, 0, 0
                    if direction == "forward":
                        vx = speed
                    elif direction == "back":
                        vx = -speed
                    elif direction == "left":
                        vy = speed
                    elif direction == "right":
                        vy = -speed
                    self.UAV.mav.set_position_target_local_ned_send(
                        0,
                        self.UAV.target_system,
                        self.UAV.target_component,
                        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                        0b0000111111000111,
                        0,
                        0,
                        0,
                        vx,
                        vy,
                        vz,
                        0,
                        0,
                        0,
                        0,
                        0,
                    )
                self.status_signal.emit(f"移动指令：{direction} | 速度：{speed}m/s")

            elif cmd == "set_alt":
                self.altitude = param1
                if self.is_flying and PYUAV_AVAILABLE and mavutil and self.UAV:
                    self.UAV.mav.command_long_send(
                        self.UAV.target_system,
                        self.UAV.target_component,
                        mavutil.mavlink.MAV_CMD_DO_CHANGE_ALTITUDE,
                        0,
                        1,
                        self.altitude,
                        0,
                        0,
                        0,
                        0,
                        0,
                    )
                self.status_signal.emit(f"高度已设置：{self.altitude}m")

            elif cmd == "stop":
                # 停止
                if PYUAV_AVAILABLE and mavutil and self.UAV:
                    self.UAV.mav.set_position_target_local_ned_send(
                        0,
                        self.UAV.target_system,
                        self.UAV.target_component,
                        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                        0b0000111111000111,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                        0,
                    )
                self.status_signal.emit("停止运动")

        except Exception as e:
            self.err_signal.emit(f"指令发送失败：{str(e)}")

    def disconnect(self):
        self.connect_ok = False
        self.is_flying = False
        if self.UAV:
            self.UAV.close()
        self.status_signal.emit("无人机已断开连接")

class SerialListenerThread(QThread):
    cmd_signal = pyqtSignal(int)
    status_signal = pyqtSignal(str)

    def __init__(self, port="/dev/ttyUSB0", baud=115200):
        super().__init__()
        self.port = port
        self.baud = baud
        self.ser = None
        self.running = False

    def start_serial_listener(self):
        self.serial_thread = SerialListenerThread("/dev/ttyUSB0", 115200)
        self.serial_thread.cmd_signal.connect(self.handle_serial_cmd)
        self.serial_thread.status_signal.connect(self.update_UAV_status)
        self.serial_thread.start()

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=1)
            self.running = True
            self.status_signal.emit(f"串口打开{self.port}")

            while self.running:
                if self.ser.in_waiting:
                    data = self.ser.read(1)  # 读1字节

                    if data:
                        cmd = int.from_bytes(data, byteorder='big')
                        self.cmd_signal.emit(cmd)

        except Exception as e:
            self.status_signal.emit(f"串口错误: {str(e)}")

    def stop(self):
        self.running = False
        if self.ser:
            self.ser.close()

    def handle_serial_cmd(self, cmd):
        if cmd == 0x01:
            self.status_text.append("[串口] 收到 0x01 → 启动自动任务")

            QMessageBox.information(self, "提示", "ESP32触发：启动自动任务")

            if not self.is_auto_mission_running:
                self.start_auto_mission()

        elif cmd == 0x02:
            self.status_text.append("[串口] 收到 0x02 → 停止自动任务")

            QMessageBox.information(self, "提示", "ESP32触发：停止自动任务")

            if self.is_auto_mission_running:
                self.stop_auto_mission()


class DetectionWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("无人机目标检测综合控制平台 - 浙江师范大学")
        self.setGeometry(100, 100, 1920, 1080)
        self.setMinimumSize(1600, 900)
        self.cap = None
        self.d435ca = None
        self.camera_type = None  # 'normal', 'UAV', 'd435i'
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_frame)
        self.original_img = None
        self.detected_img = None
        self.display_mode = "detect"
        self.model = None  # 1
        self.model_path = ""  # 2
        self.font = None
        self._load_chinese_font()
        self.serial_thread = None
        self.uav_th = None
        self.UAV_connected = False
        self.auto_thread = None
        self.is_auto_mission_running = False
        self.logo_pixmap = None
        self._load_logo()
        self._setup_ui()
        self._setup_styles()

    # logo部分
    def _load_logo(self):
        try:
            possible_paths = [
                LOGO_PATH,
                "logo.png",
                "../logo.png",
                os.path.join(os.path.dirname(__file__), "logo.png"),
            ]

            logo_loaded = False
            for logo_path in possible_paths:
                if os.path.exists(logo_path):
                    self.logo_pixmap = QPixmap(logo_path)
                    if not self.logo_pixmap.isNull():
                        logo_loaded = True
                        print(f"成功加载logo: {logo_path}")
                        break

            if not logo_loaded:
                print("未找到logo文件，将使用默认文本")
                self.logo_pixmap = self._create_text_logo()

        except Exception as e:
            print(f"加载logo失败: {e}")
            self.logo_pixmap = self._create_text_logo()

    # logo
    def _create_text_logo(self):
        from PyQt5.QtGui import QPainter, QBrush, QPen
        from PyQt5.QtCore import QRect

        pixmap = QPixmap(120, 40)
        pixmap.fill(Qt.white)

        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.Antialiasing)

        # Background
        painter.setBrush(QBrush(QColor(52, 152, 219)))
        painter.setPen(Qt.NoPen)
        painter.drawRoundedRect(0, 0, 120, 40, 8, 8)

        painter.setPen(QPen(Qt.white))
        font = QFont("Arial", 10, QFont.Bold)
        painter.setFont(font)
        painter.drawText(QRect(0, 0, 120, 40), Qt.AlignCenter, "ZJNU-TECH")

        painter.end()
        return pixmap

    # 字体修复
    def _load_chinese_font(self):
        try:
            font_paths = [
                "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",  # 01
                "/usr/share/fonts/truetype/arphic/uming.ttc",  # 02
                "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",  # 03
                "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",  # 04
            ]

            for font_path in font_paths:
                try:
                    self.font = ImageFont.truetype(font_path, 20)
                    break
                except:
                    continue

            if self.font is None:
                self.font = ImageFont.load_default()

        except Exception as e:
            print(f"加载字体失败: {e}")
            self.font = ImageFont.load_default()

    def _setup_styles(self):
        font = QFont("WenQuanYi Micro Hei", 10)
        QApplication.setFont(font)

        palette = self.palette()
        palette.setColor(QPalette.Window, QColor(245, 245, 247))
        self.setPalette(palette)

        app_style = """
            QMainWindow {
                background-color: #f5f5f7;
            }
            QPushButton {
                font-size: 11px;
                padding: 6px 10px;
                min-height: 28px;
            }
            QLabel {
                font-size: 11px;
            }
            QLineEdit, QComboBox, QTextEdit {
                font-size: 11px;
                padding: 5px;
            }
            QGroupBox {
                font-weight: bold;
                font-size: 12px;
            }
        """
        self.setStyleSheet(app_style)

    def _setup_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)

        # 使用主垂直布局
        main_layout = QVBoxLayout(central_widget)
        main_layout.setSpacing(10)
        main_layout.setContentsMargins(15, 15, 15, 15)

        # ====================== 顶部标题栏=======================
        title_widget = QWidget()
        title_widget.setStyleSheet(
            """
            QWidget {
                background-color: white;
                border-radius: 10px;
            }
        """
        )

        shadow_title = QGraphicsDropShadowEffect()
        shadow_title.setBlurRadius(15)
        shadow_title.setXOffset(0)
        shadow_title.setYOffset(2)
        shadow_title.setColor(QColor(0, 0, 0, 60))
        title_widget.setGraphicsEffect(shadow_title)

        title_layout = QHBoxLayout(title_widget)
        title_layout.setContentsMargins(20, 15, 20, 15)

        # 左logo
        if self.logo_pixmap:
            logo_label = QLabel()
            logo_label.setPixmap(
                self.logo_pixmap.scaled(
                    200, 60, Qt.KeepAspectRatio, Qt.SmoothTransformation
                )
            )
            logo_label.setStyleSheet("border: none;")
            title_layout.addWidget(logo_label)

        title_label = QLabel("无人机目标检测综合控制平台")
        title_label.setStyleSheet(
            """
            QLabel {
                font-size: 22px;
                font-weight: bold;
                color: #2c3e50;
                padding: 10px;
            }
        """
        )
        title_layout.addWidget(title_label, 1, Qt.AlignCenter)
        main_layout.addWidget(title_widget)

        # ==================== 主体内容区域 ====================
        content_widget = QWidget()
        content_layout = QHBoxLayout(content_widget)
        content_layout.setSpacing(15)
        content_layout.setContentsMargins(0, 0, 0, 0)

        # 左面板
        left_scroll = QScrollArea()
        left_scroll.setWidgetResizable(1)
        left_scroll.setFixedWidth(460)
        left_scroll.setStyleSheet(
            """
            QScrollArea {
                border: none;
                background-color: transparent;
            }
            QScrollArea > QWidget > QWidget {
                background-color: white;
                border-radius: 10px;
            }
        """
        )

        left_container = QWidget()
        left_scroll.setWidget(left_container)

        shadow_left = QGraphicsDropShadowEffect()
        shadow_left.setBlurRadius(25)
        shadow_left.setXOffset(0)
        shadow_left.setYOffset(3)
        shadow_left.setColor(QColor(0, 0, 0, 80))
        left_container.setGraphicsEffect(shadow_left)

        left_layout = QVBoxLayout(left_container)
        left_layout.setSpacing(15)
        left_layout.setContentsMargins(20, 20, 20, 20)

        # 目标检测
        detect_group = self._create_detection_group()
        left_layout.addWidget(detect_group)

        UAV_group = self._create_UAV_control_group()
        left_layout.addWidget(UAV_group)

        auto_group = self._create_auto_mission_group()
        left_layout.addWidget(auto_group)

        status_group = self._create_status_group()
        left_layout.addWidget(status_group)
        left_layout.addStretch()

        # ==================== 右侧图像显示区 ====================
        right_widget = QWidget()
        right_widget.setStyleSheet(
            """
            QWidget {
                background-color: white;
                border-radius: 10px;
            }
        """
        )
        shadow_right = QGraphicsDropShadowEffect()
        shadow_right.setBlurRadius(25)
        shadow_right.setXOffset(0)
        shadow_right.setYOffset(3)
        shadow_right.setColor(QColor(0, 0, 0, 80))
        right_widget.setGraphicsEffect(shadow_right)

        right_layout = QVBoxLayout(right_widget)
        right_layout.setContentsMargins(25, 25, 25, 25)
        right_layout.setSpacing(15)

        display_title = QLabel("无人机画面 & 目标检测结果")
        display_title.setStyleSheet(
            """
            QLabel {
                font-size: 16px;
                font-weight: bold;
                color: #2c3e50;
            }
        """
        )

        mode_info = QLabel("模式: 实时检测")
        mode_info.setStyleSheet(
            """
            QLabel {
                font-size: 12px;
                color: #7f8c8d;
                padding: 5px 10px;
                background-color: #ecf0f1;
                border-radius: 12px;
            }
        """
        )

        # 图像显示区域
        self.image_label = QLabel()
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setStyleSheet(
            """
            QLabel {
                border: 3px solid #dcdcdc;
                border-radius: 10px;
                background-color: #000000;
                min-height: 550px;
            }
        """
        )
        self.image_label.setText("请连接无人机或选择本地媒体文件")
        self.image_label.setMinimumSize(900, 550)
        right_layout.addWidget(self.image_label, stretch=1)

        # 状态提示栏
        info_widget = QWidget()
        info_layout = QHBoxLayout(info_widget)
        info_layout.setContentsMargins(0, 0, 0, 0)

        info_label = QLabel("提示：连接无人机后，系统将自动开始目标检测和跟踪任务")
        info_label.setStyleSheet(
            """
            QLabel {
                font-size: 11px;
                color: #7f8c8d;
                padding: 8px;
                background-color: #f8f9fa;
                border-radius: 6px;
                border-left: 4px solid #3498db;
            }
        """
        )
        info_layout.addWidget(info_label, 1)

        ver_label = QLabel("V1.0")
        ver_label.setStyleSheet(
            """
            QLabel {
                font-size: 11px;
                color: #95a5a6;
                padding: 8px;
                background-color: #f8f9fa;
                border-radius: 6px;
            }
        """
        )
        info_layout.addWidget(ver_label)

        right_layout.addWidget(info_widget)

        # 组合主布局
        content_layout.addWidget(left_scroll)
        content_layout.addWidget(right_widget, stretch=1)

        main_layout.addWidget(content_widget, 1)

        # ==================== 底部状态栏 ====================
        bottom_widget = QWidget()
        bottom_widget.setStyleSheet(
            """
            QWidget {
                background-color: white;
                border-radius: 8px;
                padding: 10px;
            }
        """
        )

        shadow_bottom = QGraphicsDropShadowEffect()
        shadow_bottom.setBlurRadius(15)
        shadow_bottom.setXOffset(0)
        shadow_bottom.setYOffset(3)
        shadow_bottom.setColor(QColor(0, 0, 0, 60))
        bottom_widget.setGraphicsEffect(shadow_bottom)

        bottom_layout = QHBoxLayout(bottom_widget)

        copyright_label = QLabel("2026 浙江师范大学")
        copyright_label.setStyleSheet("font-size: 10px; color: #7f8c8d;")
        bottom_layout.addWidget(copyright_label)

        tech_label = QLabel("当前版本V1.0")
        tech_label.setStyleSheet("font-size: 10px; color: #7f8c8d;")
        bottom_layout.addWidget(tech_label, 0, Qt.AlignRight)

        main_layout.addWidget(bottom_widget)

    def _create_detection_group(self):
        group = QGroupBox("目标检测功能")
        group.setStyleSheet(self._get_group_style())

        layout = QVBoxLayout(group)
        layout.setSpacing(10)
        layout.setContentsMargins(12, 15, 12, 12)

        # 模型选择部分
        model_frame = QFrame()
        model_frame.setStyleSheet(
            "background-color: #f8f9fa; border-radius: 6px; padding: 10px;"
        )
        model_layout = QVBoxLayout(model_frame)
        model_layout.setSpacing(8)

        # 模型路径选择
        model_path_layout = QHBoxLayout()
        model_path_layout.addWidget(QLabel("模型路径："))

        self.model_path_edit = QLineEdit("yolo11n_custom.pt")
        self.model_path_edit.setPlaceholderText("请选择YOLO模型文件 (.pt)")
        self.model_path_edit.setMinimumWidth(150)
        model_path_layout.addWidget(self.model_path_edit, stretch=1)

        self.btn_browse_model = QPushButton("浏览")
        self.btn_browse_model.setStyleSheet(self._get_button_style("#3498db"))
        self.btn_browse_model.clicked.connect(self.browse_model_file)
        self.btn_browse_model.setMinimumWidth(60)
        self.btn_browse_model.setMinimumHeight(35)
        model_path_layout.addWidget(self.btn_browse_model)

        model_layout.addLayout(model_path_layout)

        self.btn_load_model = QPushButton("加载YOLO模型")
        self.btn_load_model.setStyleSheet(self._get_button_style("#2ecc71"))
        self.btn_load_model.clicked.connect(self.load_yolo_model)
        self.btn_load_model.setMinimumHeight(35)
        model_layout.addWidget(self.btn_load_model)

        self.model_status_label = QLabel("模型未加载")
        self.model_status_label.setStyleSheet(
            "font-size: 10px; color: #e74c3c; padding: 5px;"
        )
        model_layout.addWidget(self.model_status_label)

        layout.addWidget(model_frame)
        btn_style = self._get_button_style("#3498db")

        buttons = [
            ("选择图片", self.load_image, "选择图片文件进行检测"),
            ("选择视频", self.load_video, "选择视频文件进行检测"),
            ("无人机摄像头", self.open_UAV_camera, "打开无人机摄像头"),
            (
                "D435i深度摄像头",
                self.open_d435ca,
                "打开Intel RealSense D435i深度摄像头",
            ),
            ("停止检测", self.stop_detection, "停止当前检测任务"),
        ]

        for text, callback, tooltip in buttons:
            btn = QPushButton(text)
            btn.setStyleSheet(btn_style)
            btn.clicked.connect(callback)
            btn.setToolTip(tooltip)
            btn.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            btn.setMinimumHeight(35)

            # 1
            if text == "D435i深度摄像头" and not REALSENSE_AVAILABLE:
                btn.setEnabled(False)
                btn.setToolTip("请先安装 pyrealsense2: pip install pyrealsense2")

            # 2
            if text == "停止检测":
                self.btn_stop = btn
                self.btn_stop.setEnabled(False)

            layout.addWidget(btn)

        # 显示模式切换
        mode_frame = QFrame()
        mode_frame.setStyleSheet(
            "background-color: #f8f9fa; border-radius: 6px; padding: 8px;"
        )
        mode_layout = QHBoxLayout(mode_frame)
        mode_layout.setSpacing(10)

        mode_layout.addWidget(QLabel("显示模式："))
        self.radio_original = QRadioButton("原图")
        self.radio_detect = QRadioButton("检测图")
        self.radio_detect.setChecked(True)
        self.radio_group = QButtonGroup()
        self.radio_group.addButton(self.radio_original)
        self.radio_group.addButton(self.radio_detect)
        self.radio_original.clicked.connect(
            lambda: self.switch_display_mode("original")
        )
        self.radio_detect.clicked.connect(lambda: self.switch_display_mode("detect"))

        mode_layout.addWidget(self.radio_original)
        mode_layout.addWidget(self.radio_detect)
        mode_layout.addStretch()

        layout.addWidget(mode_frame)

        return group

    def _create_UAV_control_group(self):
        group = QGroupBox("✈️ 无人机控制")
        group.setStyleSheet(self._get_group_style())

        layout = QVBoxLayout(group)
        layout.setSpacing(10)
        layout.setContentsMargins(12, 15, 12, 12)

        # 连接设置
        conn_frame = QFrame()
        conn_frame.setStyleSheet(
            "background-color: #f8f9fa; border-radius: 6px; padding: 10px;"
        )
        conn_layout = QHBoxLayout(conn_frame)
        conn_layout.setSpacing(8)

        conn_layout.addWidget(QLabel("连接地址："))
        self.UAV_conn_edit = QLineEdit("/dev/ttyCH341USB1")
        self.UAV_conn_edit.setMinimumWidth(150)
        conn_layout.addWidget(self.UAV_conn_edit, stretch=1)

        self.btn_connect = QPushButton("连接无人机")
        self.btn_connect.setStyleSheet(self._get_button_style("#2ecc71"))
        self.btn_connect.clicked.connect(self.connect_UAV)
        self.btn_connect.setMinimumWidth(90)
        self.btn_connect.setMinimumHeight(35)
        conn_layout.addWidget(self.btn_connect)

        layout.addWidget(conn_frame)

        # 飞行控制按钮
        flight_frame = QFrame()
        flight_layout = QGridLayout(flight_frame)
        flight_layout.setSpacing(8)
        flight_layout.setContentsMargins(0, 0, 0, 0)

        # 起飞、降落、自动任务
        self.btn_takeoff = QPushButton("起飞")
        self.btn_takeoff.setStyleSheet(self._get_button_style("#e67e22"))
        self.btn_takeoff.clicked.connect(lambda: self.send_UAV_cmd("takeoff"))
        self.btn_takeoff.setEnabled(False)
        self.btn_takeoff.setMinimumHeight(35)

        self.btn_land = QPushButton("降落")
        self.btn_land.setStyleSheet(self._get_button_style("#e74c3c"))
        self.btn_land.clicked.connect(lambda: self.send_UAV_cmd("land"))
        self.btn_land.setEnabled(False)
        self.btn_land.setMinimumHeight(35)

        self.btn_auto_mission = QPushButton("🤖 自动任务")
        self.btn_auto_mission.setStyleSheet(self._get_button_style("#9b59b6"))
        self.btn_auto_mission.clicked.connect(self.toggle_auto_mission)
        self.btn_auto_mission.setEnabled(False)
        self.btn_auto_mission.setMinimumHeight(35)

        flight_layout.addWidget(self.btn_takeoff, 0, 0)
        flight_layout.addWidget(self.btn_land, 0, 1)
        flight_layout.addWidget(self.btn_auto_mission, 0, 2)

        # 高度
        alt_frame = QFrame()
        alt_frame.setStyleSheet(
            "background-color: #f8f9fa; border-radius: 6px; padding: 8px;"
        )
        alt_layout = QHBoxLayout(alt_frame)
        alt_layout.setSpacing(8)

        alt_layout.addWidget(QLabel("飞行高度(m)："))
        self.alt_edit = QLineEdit("1.0")
        self.alt_edit.setFixedWidth(70)
        self.btn_set_alt = QPushButton("设置高度")
        self.btn_set_alt.setStyleSheet(self._get_button_style("#3498db"))
        self.btn_set_alt.clicked.connect(
            lambda: self.send_UAV_cmd("set_alt", float(self.alt_edit.text()))
        )
        self.btn_set_alt.setEnabled(False)
        self.btn_set_alt.setMinimumHeight(35)
        alt_layout.addWidget(self.alt_edit)
        alt_layout.addWidget(self.btn_set_alt)
        alt_layout.addStretch()

        flight_layout.addWidget(alt_frame, 1, 0, 1, 3)

        layout.addWidget(flight_frame)

        dir_frame = QFrame()
        dir_frame.setStyleSheet(
            "background-color: #f8f9fa; border-radius: 10px; padding: 12px;"
        )
        dir_layout = QGridLayout(dir_frame)
        dir_layout.setSpacing(8)
        dir_layout.setContentsMargins(15, 8, 15, 8)
        dir_buttons = [
            ("↑ 前进", 0, 1, "forward", "#27ae60"),
            ("↓ 后退", 2, 1, "back", "#c0392b"),
            ("← 左移", 1, 0, "left", "#3498db"),
            ("→ 右移", 1, 2, "right", "#3498db"),
            ("停止", 1, 1, "stop", "#7f8c8d"),
        ]

        self.direction_buttons = {}
        for text, row, col, direction, color in dir_buttons:
            btn = QPushButton(text)
            btn.setStyleSheet(self._get_button_style(color))
            btn.clicked.connect(
                lambda checked, d=direction: self.send_UAV_cmd("move", d, 0.2)
            )
            btn.setEnabled(False)
            btn.setMinimumHeight(35)
            dir_layout.addWidget(btn, row, col)
            self.direction_buttons[direction] = btn

        layout.addWidget(dir_frame)

        return group

    def _create_auto_mission_group(self):
        group = QGroupBox("🤖 自动任务设置")
        group.setStyleSheet(self._get_group_style())

        layout = QGridLayout(group)
        layout.setSpacing(10)
        layout.setContentsMargins(12, 15, 12, 12)

        # 任务参数
        params = [
            ("保持距离(m)：", "target_dist_edit", "1.0", 0),
            ("飞行高度(m)：", "mission_alt_edit", "1.0", 1),
            ("检测频率(Hz)：", "detect_freq_combo", ["5", "10", "15", "30"], 2),
            ("前进速度(m/s)：", "speed_combo", ["0.1", "0.2", "0.3", "0.5"], 3),
        ]

        for label_text, control_name, default_value, row in params:
            layout.addWidget(QLabel(label_text), row, 0)

            if isinstance(default_value, list):  # 下拉框
                combo = QComboBox()
                combo.addItems(default_value)
                combo.setCurrentIndex(1)  # 默认第二个
                combo.setMinimumWidth(110)
                setattr(self, control_name, combo)
                layout.addWidget(combo, row, 1)
            else:  # 文本
                edit = QLineEdit(default_value)
                edit.setFixedWidth(110)
                setattr(self, control_name, edit)
                layout.addWidget(edit, row, 1)

        # 任务说明
        info_label = QLabel(
            "自动任务流程：\n1. 起飞到设定高度\n2. 缓慢向前飞行\n3. 使用D435i检测目标\n4. 自动飞向最近目标\n5. 保持安全距离跟踪"
        )
        info_label.setWordWrap(True)
        info_label.setStyleSheet("font-size: 10px; padding: 5px;")
        layout.addWidget(info_label, 4, 0, 1, 2)

        return group

    def _create_status_group(self):
        group = QGroupBox("📊 系统状态")
        group.setStyleSheet(self._get_group_style())

        layout = QVBoxLayout(group)
        layout.setSpacing(8)
        layout.setContentsMargins(12, 15, 12, 12)

        self.status_text = QTextEdit()
        self.status_text.setReadOnly(True)
        self.status_text.setMinimumHeight(150)
        self.status_text.setMaximumHeight(200)
        self.status_text.setStyleSheet("font-size: 10px;")
        layout.addWidget(self.status_text)

        # 清空按钮
        clear_btn = QPushButton("清空状态信息")
        clear_btn.setStyleSheet(self._get_button_style("#95a5a6"))
        clear_btn.clicked.connect(self.status_text.clear)
        clear_btn.setMinimumHeight(35)
        layout.addWidget(clear_btn)

        return group

    def _get_group_style(self):
        return """
            QGroupBox {
                font-weight: bold;
                font-size: 13px;
                color: #2c3e50;
                background-color: white;
                border: 2px solid #ecf0f1;
                border-radius: 10px;
                margin-top: 10px;
                padding-top: 12px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 12px;
                padding: 0 8px 0 8px;
                background-color: white;
                font-size: 12px;
            }
        """

    def _get_button_style(self, color):
        darker_color = self._darken_color(color)
        return f"""
            QPushButton {{
                background-color: {color};
                color: white;
                border: none;
                border-radius: 6px;
                padding: 8px 12px;
                font-size: 11px;
                font-weight: bold;
                min-height: 35px;
            }}
            QPushButton:hover {{
                background-color: {darker_color};
            }}
            QPushButton:pressed {{
                background-color: {self._darken_color(color, 0.3)};
                padding: 9px 11px 7px 13px;
            }}
            QPushButton:disabled {{
                background-color: #bdc3c7;
                color: #7f8c8d;
            }}
        """

    def _darken_color(self, color, factor=0.2):
        import re

        match = re.match(r"#([0-9a-f]{2})([0-9a-f]{2})([0-9a-f]{2})", color.lower())
        if match:
            r, g, b = [int(x, 16) for x in match.groups()]
            r = max(0, int(r * (1 - factor)))
            g = max(0, int(g * (1 - factor)))
            b = max(0, int(b * (1 - factor)))
            return f"#{r:02x}{g:02x}{b:02x}"
        return color

    # 以下yolo部分
    def browse_model_file(self):
        """浏览并选择YOLO模型文件"""
        file_path, _ = QFileDialog.getOpenFileName(
            self, "选择YOLO模型文件", "", "模型文件 (*.pt)"
        )
        if file_path:
            self.model_path_edit.setText(file_path)

    # 导入yolo模型文件
    def load_yolo_model(self):
        model_path = self.model_path_edit.text().strip()

        if not model_path:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 错误：请先选择模型文件"
            )
            self.model_status_label.setText("错误：请先选择模型文件")
            self.model_status_label.setStyleSheet(
                "font-size: 10px; color: #e74c3c; padding: 5px;"
            )
            return

        try:
            if not os.path.exists(model_path):
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 错误：模型文件不存在: {model_path}"
                )
                self.model_status_label.setText(f"错误：模型文件不存在")
                self.model_status_label.setStyleSheet(
                    "font-size: 10px; color: #e74c3c; padding: 5px;"
                )
                return

            # 加载+验证
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 正在加载YOLO模型: {model_path}"
            )
            self.model = YOLO(model_path)

            if self.model:
                self.model_path = model_path
                self.model_status_label.setText(
                    f"模型已加载: {os.path.basename(model_path)}"
                )
                self.model_status_label.setStyleSheet(
                    "font-size: 10px; color: #27ae60; padding: 5px;"
                )
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] YOLO模型加载成功"
                )

                # 获取模型信息
                model_info = f"模型: {os.path.basename(model_path)}"
                self.status_text.append(f"[{time.strftime('%H:%M:%S')}] {model_info}")

            else:
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 错误：模型加载失败"
                )
                self.model_status_label.setText("错误：模型加载失败")
                self.model_status_label.setStyleSheet(
                    "font-size: 10px; color: #e74c3c; padding: 5px;"
                )

        except Exception as e:
            error_msg = f"加载YOLO模型失败: {str(e)}"
            self.status_text.append(f"[{time.strftime('%H:%M:%S')}] {error_msg}")
            self.model_status_label.setText(f"错误：加载失败")
            self.model_status_label.setStyleSheet(
                "font-size: 10px; color: #e74c3c; padding: 5px;"
            )

    # 自动任务-以下主要功能
    def toggle_auto_mission(self):
        if self.is_auto_mission_running:
            self.stop_auto_mission()
        else:
            self.start_auto_mission()

    # uav连接部分
    def connect_UAV(self):
        if self.UAV_connected:
            # 断开连接
            if self.uav_th:
                self.uav_th.disconnect()
                self.uav_th.quit()
                self.uav_th.wait()
            self.UAV_connected = False
            self.btn_connect.setText("连接无人机")
            self.btn_connect.setStyleSheet(self._get_button_style("#2ecc71"))
            self._set_UAV_btn_enabled(False)
            self.btn_auto_mission.setEnabled(False)
            self.status_text.append(f"[{time.strftime('%H:%M:%S')}] 已断开无人机连接")
            return

        conn_str = self.UAV_conn_edit.text()

        # 检查ttl权限
        if conn_str.startswith("/dev/"):
            try:
                if not os.path.exists(conn_str):
                    self.status_text.append(
                        f"[{time.strftime('%H:%M:%S')}] 错误：设备 {conn_str} 不存在"
                    )
                    self.status_text.append(
                        "请检查无人机是否连接，或运行 'ls /dev/tty*' 查看可用设备"
                    )
                    return

                if not os.access(conn_str, os.R_OK | os.W_OK):
                    self.status_text.append(
                        f"[{time.strftime('%H:%M:%S')}] 警告：没有 {conn_str} 的读写权限"
                    )
                    self.status_text.append("可执行以下命令修复权限：")
                    self.status_text.append("1. sudo chmod 666 /dev/ttyCH341USB0")
                    self.status_text.append("2. sudo usermod -a -G dialout $USER")
                    self.status_text.append("现在将使用模拟模式...")
                    conn_str = "模拟模式"
            except Exception as e:
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 设备检查失败: {str(e)}"
                )

        self.uav_th = UAVControlThread(conn_str)
        self.uav_th.status_signal.connect(self.update_UAV_status)
        self.uav_th.err_signal.connect(self.show_UAV_error)
        self.uav_th.start()

        QTimer.singleShot(1000, self._ch_uav)

    def _ch_uav(self):
        if self.uav_th and self.uav_th.connect_ok:
            self.UAV_connected = True
            self.btn_connect.setText("断开连接")
            self.btn_connect.setStyleSheet(self._get_button_style("#e74c3c"))
            self._set_UAV_btn_enabled(True)
            self.btn_auto_mission.setEnabled(True)
            self.status_text.append(f"[{time.strftime('%H:%M:%S')}] 无人机连接成功！")

            if not self.model:
                reply = QMessageBox.question(
                    self,
                    "模型未加载",
                    "检测到YOLO模型尚未加载，是否现在加载？\n\n自动任务需要使用YOLO模型进行目标检测。",
                    QMessageBox.Yes | QMessageBox.No,
                    QMessageBox.Yes,
                )
                if reply == QMessageBox.Yes:
                    self.load_yolo_model()
                    if not self.model:
                        QMessageBox.warning(
                            self,
                            "模型加载失败",
                            "YOLO模型加载失败，自动任务将无法启动。\n请先手动加载模型。",
                        )
                        return

            reply = QMessageBox.question(
                self,
                "自动检测任务",
                "无人机已连接成功！\n是否开始自动检测任务？\n\n任务流程：\n1. 起飞到1米高度\n2. 缓慢向前飞行\n3. 使用D435i检测目标\n4. 飞向最近目标并保持距离",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No,
            )

            if reply == QMessageBox.Yes:
                self.start_auto_mission()
        else:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 无人机连接失败，请检查地址！"
            )

    def _set_UAV_btn_enabled(self, enabled):
        self.btn_takeoff.setEnabled(enabled)
        self.btn_land.setEnabled(enabled)
        self.btn_set_alt.setEnabled(enabled)
        self.btn_auto_mission.setEnabled(enabled)
        for btn in self.direction_buttons.values():
            btn.setEnabled(enabled)

    def send_UAV_cmd(self, cmd, param1=0, param2=0):
        if not self.uav_th:
            self.status_text.append(f"[{time.strftime('%H:%M:%S')}] 错误：未连接无人机")
            return
        self.uav_th.tx_command(cmd, param1, param2)

    def update_UAV_status(self, status):
        self.status_text.append(f"[{time.strftime('%H:%M:%S')}] {status}")
        self.status_text.verticalScrollBar().setValue(
            self.status_text.verticalScrollBar().maximum()
        )

    def show_UAV_error(self, error):
        self.status_text.append(f"[{time.strftime('%H:%M:%S')}]  错误：{error}")

    def start_auto_mission(self):
        if not self.UAV_connected:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 错误：请先连接无人机"
            )
            return

        if self.is_auto_mission_running:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 自动任务已经在运行中"
            )
            return

        if not self.d435ca or not self.d435ca.open_ok:
            self.open_d435ca()
            if not self.d435ca or not self.d435ca.open_ok:
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 错误：请先打开D435i相机"
                )
                return

        if not self.model:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 错误：请先加载YOLO模型"
            )
            QMessageBox.warning(
                self,
                "模型未加载",
                "请先加载YOLO模型后再启动自动任务。\n\n点击'加载YOLO模型'按钮选择模型文件。",
            )
            return

        dt = float(self.target_dist_edit.text())
        mission_altitude = float(self.mission_alt_edit.text())

        reply = QMessageBox.question(
            self,
            "确认任务参数",
            f"自动检测任务参数：\n飞行高度：{mission_altitude}米\n保持距离：{dt}米\n\n确认开始任务？",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.Yes,
        )

        if reply == QMessageBox.Yes:
            self.uav_th.altitude = mission_altitude

            self.auto_thread = AutoMissionThread(
                self.uav_th, self.d435ca, self.model_path
            )
            self.auto_thread.dt = dt
            self.auto_thread.status_signal.connect(self.update_UAV_status)
            self.auto_thread.err_signal.connect(self.show_UAV_error)
            self.auto_thread.frame_signal.connect(self.show_auto_frame)
            self.auto_thread.start()

            self.is_auto_mission_running = True
            self.btn_auto_mission.setText("🛑 停止任务")
            self.btn_auto_mission.setStyleSheet(self._get_button_style("#e74c3c"))

            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 开始自动检测任务 - 飞行高度: {mission_altitude}m, 保持距离: {dt}m"
            )

    def stop_auto_mission(self):
        if self.auto_thread:
            self.auto_thread.stop()
            self.auto_thread.wait()
            self.auto_thread = None

        self.is_auto_mission_running = False
        self.btn_auto_mission.setText("🤖 自动任务")
        self.btn_auto_mission.setStyleSheet(self._get_button_style("#9b59b6"))

        if self.uav_th:
            self.uav_th.tx_command("stop")

        self.status_text.append(f"[{time.strftime('%H:%M:%S')}] 自动检测任务已停止")

    # 帧率显示
    def show_auto_frame(self, frame):
        self.detected_img = frame
        self.show_image(frame)

    def switch_display_mode(self, mode):
        self.display_mode = mode
        if self.original_img is not None:
            if mode == "original":
                self.show_image(self.original_img)
            else:
                self.show_image(self.detected_img)

    # 图片检测部分
    def load_image(self):
        self.stop_detection()

        # 检查模型是否加载
        if not self.model:
            reply = QMessageBox.question(
                self,
                "模型未加载",
                "YOLO模型尚未加载，是否现在加载？",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.Yes,
            )
            if reply == QMessageBox.Yes:
                self.load_yolo_model()
            if not self.model:
                QMessageBox.warning(
                    self, "无法进行检测", "请先加载YOLO模型后再进行目标检测。"
                )
                return

        file_path, _ = QFileDialog.getOpenFileName(
            self, "选择图片", "", "图片文件 (*.jpg *.jpeg *.png *.bmp *.tiff)"
        )
        if not file_path:
            return

        try:
            img_array = np.fromfile(file_path, dtype=np.uint8)
            self.original_img = cv2.imdecode(img_array, cv2.IMREAD_COLOR)

            if self.original_img is None:
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 错误：无法读取图片文件"
                )
                return

            # 使用当前加载的模型进行检测
            self.detected_img = self.detect_with_yolo(self.original_img.copy())
            self.show_image(
                self.detected_img
                if self.display_mode == "detect"
                else self.original_img
            )

            try:
                filename = os.path.basename(file_path)
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 已加载图片: {filename}"
                )
            except:
                self.status_text.append(f"[{time.strftime('%H:%M:%S')}] 已加载图片")
        except Exception as e:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 加载图片失败: {str(e)}"
            )

    # 视频检测部分
    def load_video(self):
        self.stop_detection()
        if not self.model:
            reply = QMessageBox.question(
                self,
                "模型未加载",
                "YOLO模型尚未加载，是否现在加载？",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.Yes,
            )
            if reply == QMessageBox.Yes:
                self.load_yolo_model()
            if not self.model:
                QMessageBox.warning(
                    self, "无法进行检测", "请先加载YOLO模型后再进行目标检测。"
                )
                return

        file_path, _ = QFileDialog.getOpenFileName(
            self, "选择视频", "", "视频文件 (*.mp4 *.avi *.mov *.mkv *.flv)"
        )
        if not file_path:
            return

        try:
            self.cap = cv2.VideoCapture(file_path)

            if not self.cap.isOpened():
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 错误：无法打开视频文件"
                )
                return

            self.camera_type = "normal"
            self.timer.start(30)
            self.btn_stop.setEnabled(True)

            try:
                filename = os.path.basename(file_path)
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 已加载视频: {filename}"
                )
            except:
                self.status_text.append(f"[{time.strftime('%H:%M:%S')}] 已加载视频")
        except Exception as e:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 加载视频失败: {str(e)}"
            )

    # 无人机摄像头部分
    def open_UAV_camera(self):
        self.stop_detection()

        if not self.model:
            reply = QMessageBox.question(
                self,
                "模型未加载",
                "YOLO模型尚未加载，是否现在加载？",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.Yes,
            )
            if reply == QMessageBox.Yes:
                self.load_yolo_model()
            if not self.model:
                QMessageBox.warning(
                    self, "无法进行检测", "请先加载YOLO模型后再进行目标检测。"
                )
                return

        if self.UAV_connected:
            try:
                self.cap = cv2.VideoCapture(0)
                if not self.cap.isOpened():
                    self.cap = cv2.VideoCapture(1)

                if self.cap.isOpened():
                    self.camera_type = "UAV"
                    self.timer.start(30)
                    self.btn_stop.setEnabled(True)
                    self.status_text.append(
                        f"[{time.strftime('%H:%M:%S')}] 已打开无人机摄像头"
                    )
                else:
                    self.status_text.append(
                        f"[{time.strftime('%H:%M:%S')}] 无法打开摄像头，请检查连接"
                    )
            except Exception as e:
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 打开摄像头失败: {str(e)}"
                )
        else:
            self.status_text.append(f"[{time.strftime('%H:%M:%S')}] 请先连接无人机！")

    # 深度相机部分（D435i）
    def open_d435ca(self):
        self.stop_detection()

        if not REALSENSE_AVAILABLE:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 错误：未安装 pyrealsense2"
            )
            self.status_text.append("请运行: pip install pyrealsense2")
            return

        try:
            self.d435ca = D435iCamera()
            if self.d435ca.open():
                self.camera_type = "d435i"
                self.timer.start(30)
                self.btn_stop.setEnabled(True)
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 已打开D435i深度相机"
                )
            else:
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 无法打开D435i深度相机"
                )
        except Exception as e:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 打开D435i深度相机失败: {str(e)}"
            )

    # 停止所有检测任务
    def stop_detection(self):
        self.timer.stop()

        if self.is_auto_mission_running:
            self.stop_auto_mission()

        if self.cap:
            self.cap.release()
            self.cap = None

        if self.d435ca:
            self.d435ca.release()
            self.d435ca = None

        self.camera_type = None
        self.btn_stop.setEnabled(False)

        self.image_label.setText("请连接无人机或选择本地媒体文件")
        self.image_label.setPixmap(QPixmap())

    # 使用当前加载之YOLO模型进行目标检测
    def detect_with_yolo(self, frame):
        try:
            if not self.model:
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 错误：YOLO模型未加载"
                )
                return frame

            if not frame.flags["C_CONTIGUOUS"]:
                frame = np.ascontiguousarray(frame)

            results = self.model(frame)

            if results and len(results) > 0:
                result = results[0]
                boxes = result.boxes

                if len(boxes) > 0:
                    img_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                    img_pil = Image.fromarray(img_rgb)
                    draw = ImageDraw.Draw(img_pil)

                    detection_count = 0
                    for box in boxes:
                        x1, y1, x2, y2 = box.xyxy[0].cpu().numpy().astype(int)
                        cls = int(box.cls[0])
                        conf = box.conf[0].cpu().numpy()
                        label = f"{result.names[cls]} {conf:.2f}"

                        draw.rectangle([x1, y1, x2, y2], outline="red", width=3)
                        text_bbox = draw.textbbox((x1, y1 - 30), label, font=self.font)
                        draw.rectangle(text_bbox, fill="red")
                        draw.text((x1, y1 - 30), label, font=self.font, fill="white")

                        detection_count += 1

                    result_img = cv2.cvtColor(np.array(img_pil), cv2.COLOR_RGB2BGR)

                    if detection_count > 0:
                        self.status_text.append(
                            f"[{time.strftime('%H:%M:%S')}] 检测到 {detection_count} 个目标"
                        )

                    return result_img
                else:
                    self.status_text.append(
                        f"[{time.strftime('%H:%M:%S')}] 警告：未检测到目标"
                    )
                    return frame
            else:
                self.status_text.append(
                    f"[{time.strftime('%H:%M:%S')}] 警告：YOLO检测无结果"
                )
                return frame

        except Exception as e:
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 目标检测失败: {str(e)}"
            )
            return frame

    # 更新帧并检测
    def update_frame(self):
        if self.is_auto_mission_running:
            return

        if self.camera_type == "d435i" and self.d435ca:
            ret, frame, depth = self.d435ca.read()
        elif self.cap:
            ret, frame = self.cap.read()
        else:
            return

        if not ret:
            self.stop_detection()
            self.status_text.append(
                f"[{time.strftime('%H:%M:%S')}] 视频流结束或摄像头断开"
            )
            return

        self.original_img = frame.copy()
        self.detected_img = self.detect_with_yolo(frame)
        self.show_image(
            self.detected_img if self.display_mode == "detect" else self.original_img
        )

    def show_image(self, img):
        try:
            if img is None or img.size == 0:
                return

            h, w, ch = img.shape
            bytes_per_line = ch * w

            if not img.flags["C_CONTIGUOUS"]:
                img = np.ascontiguousarray(img)

            q_img = QImage(img.data, w, h, bytes_per_line, QImage.Format_BGR888)
            pixmap = QPixmap.fromImage(q_img).scaled(
                self.image_label.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            self.image_label.setPixmap(pixmap)
        except Exception as e:
            print(f"显示图像失败: {e}")

    def closeEvent(self, event):
        self.stop_detection()

        if self.auto_thread and self.auto_thread.is_running:
            self.auto_thread.stop()
            self.auto_thread.wait()

        if self.uav_th and self.UAV_connected:
            self.uav_th.disconnect()
            self.uav_th.quit()
            self.uav_th.wait()

        event.accept()


def main():
    import locale

    try:
        locale.setlocale(locale.LC_ALL, "zh_CN.UTF-8")
    except:
        pass

    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    # 显示依赖检查信息
    if not PYUAV_AVAILABLE:
        print("提示:未安装pymavlink，将使用模拟无人机模式")
        print("如需连接无人机，请运行:pip install pymavlink pyserial")

    if not REALSENSE_AVAILABLE:
        print("提示:未安装pyrealsense2，D435i深度相机不可用")
        print("如需使用D435i深度相机，请运行: pip install pyrealsense2或查询官方文档")

    window = DetectionWindow()
    window.show()
    sys.exit(app.exec_())


main()

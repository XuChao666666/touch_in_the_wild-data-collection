#!/usr/bin/env python3
"""ROS 2 publishers for left and right tactile sensors (Binary Protocol Version)."""

import time
import threading
from typing import List

import numpy as np
import serial
from scipy.ndimage import gaussian_filter

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rummy_tactile_msgs.msg import TactileInput

# =========================
# 常量配置 (与硬件协议对齐)
# =========================
THRESHOLD   = 30      # 触觉压力阈值
NOISE_SCALE = 40      # 噪声归一化系数
BAUD        = 2_000_000 
MAGIC       = b"\xAA\x55" # 帧头
ROWS, COLS  = 16, 32      # 传感器阵列尺寸
FRAME_BYTES = ROWS * COLS # 512 字节

def _temporal_filter(new: np.ndarray, prev: np.ndarray, alpha: float = 0.2) -> np.ndarray:
    """指数平滑滤波"""
    return alpha * new + (1 - alpha) * prev

# class BaseTactileNode(Node):
#     """基类：封装通用的二进制读取逻辑"""
#     def __init__(self, node_name: str, topic_name: str, param_name: str, default_dev: str):
#         super().__init__(node_name)
#         self._pub = self.create_publisher(TactileInput, topic_name, 10)
#         self.declare_parameter(param_name, default_dev)
#         dev = self.get_parameter(param_name).value
        
#         self.get_logger().info(f"[{node_name}] Opening /dev/{dev} at {BAUD}")
#         try:
#             self.ser = serial.Serial(f"/dev/{dev}", BAUD, timeout=0.1)
#             self.ser.reset_input_buffer()
#         except serial.SerialException as err:
#             self.get_logger().error(f"[{node_name}] Serial Error: {err}")
#             raise

#         self._prev = np.zeros((ROWS, COLS))
#         self._median: np.ndarray | None = None
#         self._ring = bytearray() # 字节缓冲区
        
#         # 启动读取线程
#         threading.Thread(target=self._reader, daemon=True).start()

#     def _reader(self) -> None:
#         samples: List[np.ndarray] = []
        
#         # -------------------------
#         # 1) 校准阶段 (Calibration)
#         # -------------------------
#         self.get_logger().info(f"[{self.get_name()}] Starting calibration...")
#         while len(samples) < 30:
#             frame = self._get_one_frame()
#             if frame is not None:
#                 samples.append(frame)
        
#         self._median = np.median(np.stack(samples), axis=0)
#         self.get_logger().info(f"[{self.get_name()}] Calibration complete.")

#         # -------------------------
#         # 2) 正式发布阶段 (Streaming)
#         # -------------------------
#         while rclpy.ok():
#             frame_raw = self._get_one_frame()
#             if frame_raw is not None:
#                 # 减去基准、阈值过滤并限幅
#                 frame = np.clip(frame_raw - self._median - THRESHOLD, 0, 100)
                
#                 # 归一化处理
#                 max_val = np.max(frame)
#                 if max_val < THRESHOLD:
#                     norm = frame / NOISE_SCALE
#                 else:
#                     norm = frame / (max_val + 1e-6)
                
#                 # 时间滤波
#                 filt = _temporal_filter(norm, self._prev, alpha=0.2)
#                 self._prev = filt

#                 # ========================================================
#                 # 新增变换逻辑：不管左右，统一执行
#                 # 1. 左右翻转 (fliplr) + 上下翻转 (flipud) = 旋转 180 度
#                 # 这会将原本右下角的数据移至左上角
#                 # ========================================================
#                 transformed = np.flipud(np.fliplr(filt))

#                 # 构建并发布消息
#                 msg = TactileInput()
#                 msg.header.stamp = self.get_clock().now().to_msg()
#                 msg.local_time = str(time.time())
#                 # 保持你原来的逻辑：取第4行以后的数据并展平
#                 msg.data = transformed[4:].flatten().astype(float).tolist()
#                 self._pub.publish(msg)

#     def _get_one_frame(self) -> np.ndarray | None:
#         """从二进制流中解析出一个完整的 16x32 帧"""
#         while True:
#             # 读取数据并存入缓冲区
#             chunk = self.ser.read(1024)
#             if not chunk:
#                 return None
#             self._ring.extend(chunk)

#             # 限制缓冲区大小，防止内存溢出
#             if len(self._ring) > 10000:
#                 self._ring = self._ring[-10000:]

#             # 寻找帧头
#             idx = self._ring.find(MAGIC)
#             if idx < 0:
#                 # 没找到帧头，保留最后一个字节以防 MAGIC 被切割
#                 if len(self._ring) > 1:
#                     del self._ring[:-1]
#                 return None

#             # 检查缓冲区长度是否足够 (帧头2字节 + 数据512字节)
#             if len(self._ring) < len(MAGIC) + FRAME_BYTES:
#                 return None # 等待更多数据

#             # 提取数据
#             start = idx + len(MAGIC)
#             end = start + FRAME_BYTES
#             frame_data = self._ring[start:end]
            
#             # 从缓冲区中移除已处理的数据
#             del self._ring[:end]

#             # 将字节转换为 numpy 矩阵
#             return np.frombuffer(frame_data, dtype=np.uint8).reshape((ROWS, COLS)).astype(np.float32)



class BaseTactileNode(Node):
    """基类：封装通用的二进制读取、基础滤波和统一的空间旋转"""
    def __init__(self, node_name: str, topic_name: str, param_name: str, default_dev: str):
        super().__init__(node_name)
        self._pub = self.create_publisher(TactileInput, topic_name, 10)
        self.declare_parameter(param_name, default_dev)
        dev = self.get_parameter(param_name).value
        
        self.get_logger().info(f"[{node_name}] Opening /dev/{dev} at {BAUD}")
        try:
            self.ser = serial.Serial(f"/dev/{dev}", BAUD, timeout=0.1)
            self.ser.reset_input_buffer()
        except serial.SerialException as err:
            self.get_logger().error(f"[{node_name}] Serial Error: {err}")
            raise

        self._prev = np.zeros((ROWS, COLS))
        self._median: np.ndarray | None = None
        self._ring = bytearray()
        
        threading.Thread(target=self._reader, daemon=True).start()

    # 交给子类去实现的裁剪接口
    def crop_frame(self, data: np.ndarray) -> np.ndarray:
        raise NotImplementedError("Subclasses must implement crop_frame()")

    def _reader(self) -> None:
        samples: List[np.ndarray] = []
        
        # 1) 校准阶段
        self.get_logger().info(f"[{self.get_name()}] Starting calibration...")
        while len(samples) < 30:
            frame = self._get_one_frame()
            if frame is not None:
                samples.append(frame)
        
        self._median = np.median(np.stack(samples), axis=0)
        self.get_logger().info(f"[{self.get_name()}] Calibration complete.")

        # 2) 正式发布阶段
        while rclpy.ok():
            frame_raw = self._get_one_frame()
            if frame_raw is not None:
                frame = np.clip(frame_raw - self._median - THRESHOLD, 0, 100)
                
                max_val = np.max(frame)
                if max_val < THRESHOLD:
                    norm = frame / NOISE_SCALE
                else:
                    norm = frame / (max_val + 1e-6)
                
                filt = _temporal_filter(norm, self._prev, alpha=0.2)
                self._prev = filt

                # ========================================================
                # 统一操作：不管左右，都先执行 180 度旋转 (右下角变左上角)
                # ========================================================
                transformed = np.flipud(np.fliplr(filt))

                # ========================================================
                # 差异化操作：调用各个子类特有的裁剪逻辑
                # ========================================================
                cropped = self.crop_frame(transformed)

                msg = TactileInput()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.local_time = str(time.time())
                
                # 展平并发布
                msg.data = cropped.flatten().astype(float).tolist()
                self._pub.publish(msg)

    # ... (_get_one_frame 方法保持上一版不变) ...
    def _get_one_frame(self) -> np.ndarray | None:
        while True:
            chunk = self.ser.read(1024)
            if not chunk:
                return None
            self._ring.extend(chunk)

            if len(self._ring) > 10000:
                self._ring = self._ring[-10000:]

            idx = self._ring.find(MAGIC)
            if idx < 0:
                if len(self._ring) > 1:
                    del self._ring[:-1]
                return None

            if len(self._ring) < len(MAGIC) + FRAME_BYTES:
                return None 

            start = idx + len(MAGIC)
            end = start + FRAME_BYTES
            frame_data = self._ring[start:end]
            del self._ring[:end]

            return np.frombuffer(frame_data, dtype=np.uint8).reshape((ROWS, COLS)).astype(np.float32)




# =========================
# 具体节点实现 (继承自基类)
# =========================

# class TactileSensorNodeLeft(BaseTactileNode):
#     def __init__(self):
#         super().__init__(
#             node_name="tactile_sensor_node_left",
#             topic_name="tactile_input_left",
#             param_name="tactile_sensor_name_left",
#             default_dev="left_finger_real"
#         )

# class TactileSensorNodeRight(BaseTactileNode):
#     def __init__(self):
#         super().__init__(
#             node_name="tactile_sensor_node_right",
#             topic_name="tactile_input_right",
#             param_name="tactile_sensor_name_right",
#             default_dev="right_finger"
#         )


class TactileSensorNodeLeft(BaseTactileNode):
    def __init__(self):
        super().__init__(
            node_name="tactile_sensor_node_left",
            topic_name="tactile_input_left",
            param_name="tactile_sensor_name_left",
            default_dev="left_finger_real"
        )

    def crop_frame(self, data: np.ndarray) -> np.ndarray:
        # 左侧要求：去掉上面 2 行 (0,1)，去掉下面 2 行 (14,15)，保留中间 12 行
        return data[2:14]


class TactileSensorNodeRight(BaseTactileNode):
    def __init__(self):
        super().__init__(
            node_name="tactile_sensor_node_right",
            topic_name="tactile_input_right",
            param_name="tactile_sensor_name_right",
            default_dev="right_finger"
        )
        
    def crop_frame(self, data: np.ndarray) -> np.ndarray:
        # 右侧要求：保留靠上的 12 行，去掉最下面的 4 行
        return data[4:]




def main(args=None) -> None:
    rclpy.init(args=args)
    # 使用多线程执行器处理两个节点
    executor = MultiThreadedExecutor(num_threads=2)
    
    left_node = TactileSensorNodeLeft()
    right_node = TactileSensorNodeRight()
    
    executor.add_node(left_node)
    executor.add_node(right_node)
    
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        left_node.destroy_node()
        right_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
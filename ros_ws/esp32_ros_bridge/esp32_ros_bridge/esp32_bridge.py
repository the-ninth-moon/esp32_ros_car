import rclpy
from rclpy.node import Node
import asyncio
import json
import math
from typing import Optional, Set, Dict, List, Tuple
import threading
import tf_transformations 
from collections import deque
import time
import websockets
from websockets.server import WebSocketServerProtocol

from sensor_msgs.msg import Imu, LaserScan
from geometry_msgs.msg import Twist, Quaternion, Pose, Point
from nav_msgs.msg import Odometry

# --- 全局变量和设备管理 ---

# 确保文件顶部有这个导入
from websockets.connection import State

class DeviceRegistry:
    """线程安全的设备WebSocket连接管理"""
    def __init__(self, node_logger):
        self.node_logger = node_logger
        self.control_board_ws: Optional[WebSocketServerProtocol] = None
        self.lidar_board_ws: Optional[WebSocketServerProtocol] = None
        self.lock = threading.Lock()
    
    def register_client(self, websocket: WebSocketServerProtocol, device_id: str):
        with self.lock:
            if device_id == "ESP32_CONTROL":
                # 检查旧连接是否存在且为 OPEN 状态
                if self.control_board_ws and self.control_board_ws.state == State.OPEN: # <<< 修正
                    self.node_logger.warn("A new control board is connecting, the old connection will be replaced.")
                self.control_board_ws = websocket
                self.node_logger.info(f"Control board registered: {websocket.remote_address}")
            elif device_id == "ESP32_LIDAR":
                # 检查旧连接是否存在且为 OPEN 状态
                if self.lidar_board_ws and self.lidar_board_ws.state == State.OPEN: # <<< 修正
                     self.node_logger.warn("A new lidar board is connecting, the old connection will be replaced.")
                self.lidar_board_ws = websocket
                self.node_logger.info(f"Lidar board registered: {websocket.remote_address}")

    def unregister_client(self, websocket: WebSocketServerProtocol):
        with self.lock:
            if websocket == self.control_board_ws:
                self.control_board_ws = None
                self.node_logger.warn(f"Control board unregistered: {websocket.remote_address}")
            elif websocket == self.lidar_board_ws:
                self.lidar_board_ws = None
                self.node_logger.warn(f"Lidar board unregistered: {websocket.remote_address}")
    
    def get_control_board(self) -> Optional[WebSocketServerProtocol]:
        with self.lock:
            # 检查连接是否存在且为 OPEN 状态
            if self.control_board_ws and self.control_board_ws.state == State.OPEN: # <<< 修正
                return self.control_board_ws
            return None
    
    def get_lidar_board(self) -> Optional[WebSocketServerProtocol]:
        with self.lock:
            # 检查连接是否存在且为 OPEN 状态
            if self.lidar_board_ws and self.lidar_board_ws.state == State.OPEN: # <<< 修正
                return self.lidar_board_ws
            return None
    
    def get_all_clients(self) -> Set[WebSocketServerProtocol]:
        with self.lock:
            clients = set()
            # 检查连接是否存在且为 OPEN 状态
            if self.control_board_ws and self.control_board_ws.state == State.OPEN: # <<< 修正
                clients.add(self.control_board_ws)
            # 检查连接是否存在且为 OPEN 状态
            if self.lidar_board_ws and self.lidar_board_ws.state == State.OPEN: # <<< 修正
                clients.add(self.lidar_board_ws)
            return clients
# 全局变量 (在Node初始化时实例化)
device_registry: Optional[DeviceRegistry] = None
lidar_reassembler_cache: Dict[int, Dict] = {}
lidar_cache_lock = threading.Lock()
last_scan_cleanup_time = 0.0


# --- WebSocket Handler ---
async def websocket_handler(websocket: WebSocketServerProtocol, bridge_node: 'ESP32WebSocketBridge'):
    """
    处理每个WebSocket连接，为每个连接创建一个独立的任务。
    """
    global device_registry
    
    try:
        # 循环处理来自客户端的消息
        async for message_str in websocket:
            try:
                message_json = json.loads(message_str)

                device_id = message_json.get("id")
                msg_type = message_json.get("type")

                # 如果是新设备或设备重连，进行注册
                # print(websocket, device_id, device_registry.get_control_board(), device_registry.get_lidar_board())
                if device_id and (websocket != device_registry.get_control_board() and websocket != device_registry.get_lidar_board()):
                    device_registry.register_client(websocket, device_id)

                # 处理控制板消息
                if device_id == "ESP32_CONTROL":
                    if msg_type == "sensor_data":
                        bridge_node.enqueue_sensor_data(message_json.get("data", {}))
                    elif msg_type == "identification": # ESP32连接成功后会发送身份信息
                        bridge_node.get_logger().info(f"Received identification from {device_id}")
                    continue

                # 处理雷达板消息
                if device_id == "ESP32_LIDAR":
                    if msg_type == "lidar_scan_chunk":
                        chunk_idx = message_json.get("chunk_idx")
                        try:
                            ack_message = json.dumps({
                                "op": "lidar_ack",
                                "scan_id": message_json.get("scan_id"),
                                "chunk_idx": chunk_idx
                            })
                            await websocket.send(ack_message)
                        except Exception as e:
                            bridge_node.get_logger().warn(f"Failed to send lidar ack: {e}")
                        
                        scan_id = message_json.get("scan_id")
                        total_chunks = message_json.get("total_chunks")
                        points_flat_list = message_json.get("data", [])
                        
                        if None in [scan_id, chunk_idx, total_chunks]:
                            bridge_node.get_logger().warn(f"Received incomplete lidar chunk metadata from {websocket.remote_address}.")
                            continue

                        points_data = []
                        if len(points_flat_list) % 2 == 0:
                            for i in range(0, len(points_flat_list), 2):
                                points_data.append((points_flat_list[i], points_flat_list[i+1]))
                        else:
                            bridge_node.get_logger().warn(f"Lidar chunk data has odd number of elements from {websocket.remote_address}.")
                            continue
                        
                        handle_lidar_chunk(bridge_node, scan_id, chunk_idx, total_chunks, points_data)
                    continue

            except (UnicodeDecodeError, json.JSONDecodeError):
                bridge_node.get_logger().warn(
                    f"Received a non-JSON or malformed packet from {websocket.remote_address}. Packet: {message_str[:100]}. Ignoring.",
                    throttle_duration_sec=10.0
                )
            except Exception as e:
                bridge_node.get_logger().error(f"An unexpected error occurred during message processing from {websocket.remote_address}: {e}")

    except websockets.exceptions.ConnectionClosed as e:
        bridge_node.get_logger().info(f"Connection closed by client {websocket.remote_address}: {e.code} {e.reason}")
    except Exception as e:
        bridge_node.get_logger().error(f"Handler error for {websocket.remote_address}: {e}")
    finally:
        # 客户端断开连接后，取消注册
        device_registry.unregister_client(websocket)


def handle_lidar_chunk(bridge_node: 'ESP32WebSocketBridge', scan_id: int, 
                       chunk_idx: int, total_chunks: int, 
                       points_data: List[Tuple[float, float]]):
    global lidar_reassembler_cache, lidar_cache_lock, last_scan_cleanup_time
    
    # 记录第一个chunk到达的时间作为扫描时间戳
    with bridge_node.lidar_time_lock:
        if scan_id not in bridge_node.lidar_scan_start_time:
            bridge_node.lidar_scan_start_time[scan_id] = bridge_node.get_clock().now()
    
    with lidar_cache_lock:
        if scan_id not in lidar_reassembler_cache:
            lidar_reassembler_cache[scan_id] = {
                "total": total_chunks, 
                "chunks": {},
                "timestamp": time.time()
            }

        cache_entry = lidar_reassembler_cache[scan_id]
        if cache_entry["total"] != total_chunks:
            bridge_node.get_logger().warn(
                f"Inconsistent total_chunks for scan_id {scan_id}. "
                f"Was {cache_entry['total']}, now {total_chunks}. Resetting."
            )
            lidar_reassembler_cache[scan_id] = {
                "total": total_chunks, 
                "chunks": {},
                "timestamp": time.time()
            }
            cache_entry = lidar_reassembler_cache[scan_id]

        if chunk_idx not in cache_entry["chunks"]:
            cache_entry["chunks"][chunk_idx] = points_data
        
        # 当所有chunk到齐时发布
        if len(cache_entry["chunks"]) == cache_entry["total"]:
            bridge_node.get_logger().debug(
                f"Scan ID {scan_id} fully reassembled from {cache_entry['total']} chunks."
            )
            
            reassembled_points = []
            for i in range(cache_entry["total"]):
                if i in cache_entry["chunks"]:
                    reassembled_points.extend(cache_entry["chunks"][i])
                else:
                    bridge_node.get_logger().warn(
                        f"Scan ID {scan_id} is missing chunk {i}. "
                        f"Publishing incomplete scan."
                    )

            # 使用第一个chunk到达的时间戳
            with bridge_node.lidar_time_lock:
                scan_timestamp = bridge_node.lidar_scan_start_time.get(scan_id)
                if scan_timestamp:
                    del bridge_node.lidar_scan_start_time[scan_id]
            
            bridge_node.publish_lidar_data(reassembled_points, scan_timestamp)
            del lidar_reassembler_cache[scan_id]
        
        # 清理过期缓存
        current_time = time.time()
        if current_time - last_scan_cleanup_time > 10.0:
            keys_to_delete = [
                sid for sid, entry in lidar_reassembler_cache.items() 
                if (current_time - entry.get('timestamp', current_time)) > 10.0
            ]
            for key in keys_to_delete:
                if key in lidar_reassembler_cache:
                    del lidar_reassembler_cache[key]
                    bridge_node.get_logger().warn(
                        f"Cleaned up stale lidar scan cache for ID {key}."
                    )
            
            # 同时清理时间戳缓存
            with bridge_node.lidar_time_lock:
                old_scan_ids = [
                    sid for sid in bridge_node.lidar_scan_start_time.keys()
                    if sid not in lidar_reassembler_cache
                ]
                for sid in old_scan_ids:
                    del bridge_node.lidar_scan_start_time[sid]
            
            last_scan_cleanup_time = current_time

class ESP32WebSocketBridge(Node):
    def __init__(self):
        super().__init__('esp32_websocket_ros_bridge') # <<< FIXED NODE NAME
        self.get_logger().info("ESP32 WebSocket ROS Bridge node starting...")
        
        global device_registry
        device_registry = DeviceRegistry(self.get_logger())

        # --- 发布者和订阅者 ---
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 50)
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 50)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 100)
        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # --- 数据队列（解耦WebSocket接收和ROS数据处理）---
        self.sensor_data_queue = deque(maxlen=100)
        self.queue_lock = threading.Lock()
        
        # --- 里程计状态变量 ---
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0

        # --- 里程计计算所需的状态和参数 ---
        self.last_time = self.get_clock().now()
        self.last_encoder_counts = {'lf': 0, 'lb': 0, 'rf': 0, 'rb': 0}
        self.is_first_odom_message = True

        # --- 关键参数 ---
        self.PULSES_PER_REVOLUTION = 288.0  
        self.WHEEL_DIAMETER = 0.060        
        self.WHEEL_TRACK = 0.198           
        self.WHEEL_BASE = 0.145            
        self.linear_scale_correction = 1.0  
        self.angular_scale_correction = 1.15 
        wheel_circumference = self.WHEEL_DIAMETER * math.pi
        self.distance_per_pulse = wheel_circumference / self.PULSES_PER_REVOLUTION

        # ====================== 多层滤波系统 ======================
        self.MAX_REASONABLE_LINEAR_SPEED = 2.5
        self.MAX_REASONABLE_ANGULAR_SPEED = 3.0
        self.MAX_LINEAR_ACCELERATION = 2.5
        self.MAX_ANGULAR_ACCELERATION = 2.0
        self.CMD_VEL_TIMEOUT = 0.5
        self.CMD_VEL_CONSISTENCY_WEIGHT = 0.3
        self.MA_WINDOW_SIZE = 3
        self.vx_history = deque(maxlen=self.MA_WINDOW_SIZE)
        self.vy_history = deque(maxlen=self.MA_WINDOW_SIZE)
        self.vth_history = deque(maxlen=self.MA_WINDOW_SIZE)
        self.LPF_ALPHA = 0.7
        self.last_filtered_vx = 0.0
        self.last_filtered_vy = 0.0
        self.last_filtered_vth = 0.0
        self.last_cmd_vel = Twist()
        self.last_cmd_vel_time = self.get_clock().now()
        
        # ====================== IMU滤波系统 ======================
        self.IMU_LPF_ALPHA = 0.2
        self.IMU_GYRO_LPF_ALPHA = 0.3
        self.last_imu_accel = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        self.last_imu_gyro = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        self.imu_initialized = False
        
        # --- 数据处理定时器 ---
        self.data_processor_timer = self.create_timer(0.01, self.process_sensor_data_queue)

        # --- WebSocket 服务器参数 ---
        self.host = '0.0.0.0'
        self.port = 8888
        self.get_logger().info(f"WebSocket server will listen on {self.host}:{self.port}")
        self.loop = None # 用于存储asyncio事件循环

        # 激光扫描时间戳记录
        self.lidar_scan_start_time = {}  # {scan_id: timestamp}
        self.lidar_time_lock = threading.Lock()

    def schedule_send(self, coro):
        """安全地从同步的ROS回调中调度一个异步任务"""
        if self.loop and self.loop.is_running():
            asyncio.run_coroutine_threadsafe(coro, self.loop)
        else:
            self.get_logger().error("Asyncio event loop is not available to schedule send.")

    def cmd_vel_callback(self, msg: Twist):
        """处理来自ROS的/cmd_vel消息"""
        MIN_LINEAR_SPEED = 0.130
        MIN_ANGULAR_SPEED = 1.0
        ZERO_VELOCITY_THRESHOLD = 1e-3
        
        vx_orig = msg.linear.x
        vy_orig = msg.linear.y
        vz_orig = msg.angular.z

        current_linear_speed = math.sqrt(vx_orig**2 + vy_orig**2)
        vx_final = vx_orig
        vy_final = vy_orig

        if ZERO_VELOCITY_THRESHOLD < current_linear_speed < MIN_LINEAR_SPEED:
            scale_factor = MIN_LINEAR_SPEED / current_linear_speed
            vx_final = vx_orig * scale_factor
            vy_final = vy_orig * scale_factor

        vz_final = vz_orig
        if ZERO_VELOCITY_THRESHOLD < abs(vz_orig) < MIN_ANGULAR_SPEED:
            vz_final = math.copysign(MIN_ANGULAR_SPEED, vz_orig)
        
        self.last_cmd_vel = msg
        self.last_cmd_vel_time = self.get_clock().now()

        global device_registry
        control_board_ws = device_registry.get_control_board()
        
        if control_board_ws is None:
            self.get_logger().warn(
                "Cannot send cmd_vel: Control board is not connected.",
                throttle_duration_sec=5.0
            )
            return

        cmd_data = {
            "op": "cmd_vel",
            "linear": {"x": vx_final, "y": vy_final},
            "angular": {"z": vz_final}
        }
        
        self.schedule_send(self.send_message(control_board_ws, json.dumps(cmd_data)))
        
    async def send_message(self, websocket: WebSocketServerProtocol, message: str):
        """异步发送消息的核心协程"""
        try:
            await websocket.send(message)
        except websockets.exceptions.ConnectionClosed:
            self.get_logger().warn(f"Failed to send message: connection to {websocket.remote_address} is closed.")
        except Exception as e:
            self.get_logger().error(f"Error sending message to {websocket.remote_address}: {e}")

    def enqueue_sensor_data(self, data):
        """快速将传感器数据放入队列"""
        with self.queue_lock:
            self.sensor_data_queue.append(data)

    def process_sensor_data_queue(self):
        """定时处理队列中的所有传感器数据"""
        processed_data = []
        with self.queue_lock:
            while self.sensor_data_queue:
                processed_data.append(self.sensor_data_queue.popleft())
        
        for data in processed_data:
            self.publish_control_board_data(data)

    def apply_velocity_filter(self, vx_raw, vy_raw, vth_raw, dt):
        """多层滤波系统处理里程计速度"""
        current_time = self.get_clock().now()
        
        # === 层1: 异常值检测 ===
        linear_speed = math.sqrt(vx_raw**2 + vy_raw**2)
        if linear_speed > self.MAX_REASONABLE_LINEAR_SPEED:
            self.get_logger().warn(f"Abnormal linear speed detected: {linear_speed:.2f} m/s. Clamping.", throttle_duration_sec=1.0)
            scale = self.MAX_REASONABLE_LINEAR_SPEED / linear_speed
            vx_raw *= scale
            vy_raw *= scale
        if abs(vth_raw) > self.MAX_REASONABLE_ANGULAR_SPEED:
            self.get_logger().warn(f"Abnormal angular speed detected: {vth_raw:.2f} rad/s. Clamping.", throttle_duration_sec=1.0)
            vth_raw = math.copysign(self.MAX_REASONABLE_ANGULAR_SPEED, vth_raw)
        
        # === 层2: 加速度限制 (斜坡滤波) ===
        max_linear_delta = self.MAX_LINEAR_ACCELERATION * dt
        max_angular_delta = self.MAX_ANGULAR_ACCELERATION * dt
        dvx = vx_raw - self.last_filtered_vx
        dvy = vy_raw - self.last_filtered_vy
        dv_linear = math.sqrt(dvx**2 + dvy**2)
        if dv_linear > max_linear_delta:
            scale = max_linear_delta / dv_linear
            vx_raw = self.last_filtered_vx + dvx * scale
            vy_raw = self.last_filtered_vy + dvy * scale
        dvth = vth_raw - self.last_filtered_vth
        if abs(dvth) > max_angular_delta:
            vth_raw = self.last_filtered_vth + math.copysign(max_angular_delta, dvth)
        
        # === 层3: 与指令速度融合 ===
        time_since_cmd = (current_time - self.last_cmd_vel_time).nanoseconds / 1e9
        if time_since_cmd < self.CMD_VEL_TIMEOUT:
            cmd_vx, cmd_vy, cmd_vth = self.last_cmd_vel.linear.x, self.last_cmd_vel.linear.y, self.last_cmd_vel.angular.z
            w = self.CMD_VEL_CONSISTENCY_WEIGHT
            vx_fused, vy_fused, vth_fused = (1 - w) * vx_raw + w * cmd_vx, (1 - w) * vy_raw + w * cmd_vy, (1 - w) * vth_raw + w * cmd_vth
        else:
            vx_fused, vy_fused, vth_fused = vx_raw, vy_raw, vth_raw
        
        # === 层4: 移动平均滤波 ===
        self.vx_history.append(vx_fused)
        self.vy_history.append(vy_fused)
        self.vth_history.append(vth_fused)
        vx_ma, vy_ma, vth_ma = sum(self.vx_history) / len(self.vx_history), sum(self.vy_history) / len(self.vy_history), sum(self.vth_history) / len(self.vth_history)
        
        # === 层5: 低通滤波 (IIR) ===
        alpha = self.LPF_ALPHA
        vx_filtered = alpha * vx_ma + (1 - alpha) * self.last_filtered_vx
        vy_filtered = alpha * vy_ma + (1 - alpha) * self.last_filtered_vy
        vth_filtered = alpha * vth_ma + (1 - alpha) * self.last_filtered_vth
        
        self.last_filtered_vx, self.last_filtered_vy, self.last_filtered_vth = vx_filtered, vy_filtered, vth_filtered
        return vx_filtered, vy_filtered, vth_filtered

    def apply_imu_filter(self, accel_raw, gyro_raw):
        """IMU低通滤波器"""
        if not self.imu_initialized:
            self.last_imu_accel, self.last_imu_gyro = accel_raw.copy(), gyro_raw.copy()
            self.imu_initialized = True
            return accel_raw, gyro_raw
        
        alpha_accel, alpha_gyro = self.IMU_LPF_ALPHA, self.IMU_GYRO_LPF_ALPHA
        accel_filtered = {k: alpha_accel * accel_raw[k] + (1 - alpha_accel) * self.last_imu_accel[k] for k in accel_raw}
        gyro_filtered = {k: alpha_gyro * gyro_raw[k] + (1 - alpha_gyro) * self.last_imu_gyro[k] for k in gyro_raw}
        
        self.last_imu_accel, self.last_imu_gyro = accel_filtered, gyro_filtered
        return accel_filtered, gyro_filtered

    def publish_control_board_data(self, data):
        """处理来自控制板的数据并发布为ROS消息"""
        # ====================== IMU数据处理 ======================
        if 'imu' in data:
            imu_data = data['imu']
            g_to_ms2, deg_to_rad = 9.80665, math.pi / 180.0
            accel_raw = {'x': imu_data.get('ay', 0) * g_to_ms2, 'y': -imu_data.get('ax', 0) * g_to_ms2, 'z': imu_data.get('az', 0) * g_to_ms2}
            gyro_raw = {'x': imu_data.get('gy', 0) * deg_to_rad, 'y': -imu_data.get('gx', 0) * deg_to_rad, 'z': imu_data.get('gz', 0) * deg_to_rad}
            
            accel_filtered, gyro_filtered = self.apply_imu_filter(accel_raw, gyro_raw)
            
            imu_msg = Imu()
            imu_msg.header.stamp = self.get_clock().now().to_msg()
            imu_msg.header.frame_id = "imu_link_cartographer"
            imu_msg.linear_acceleration.x, imu_msg.linear_acceleration.y, imu_msg.linear_acceleration.z = accel_filtered['x'], accel_filtered['y'], accel_filtered['z']
            imu_msg.angular_velocity.x, imu_msg.angular_velocity.y, imu_msg.angular_velocity.z = gyro_filtered['x'], gyro_filtered['y'], gyro_filtered['z']
            imu_msg.orientation_covariance[0] = -1.0
            self.imu_pub.publish(imu_msg)

        # ====================== 里程计数据处理 ======================
        if 'encoders' in data:
            current_time = self.get_clock().now()
            if self.is_first_odom_message:
                self.last_encoder_counts, self.last_time, self.is_first_odom_message = data['encoders'], current_time, False
                return

            dt = (current_time - self.last_time).nanoseconds / 1e9
            if dt <= 1e-4: return

            current_counts = data['encoders']
            current_counts['lb'] = int(current_counts['lb'] * 0.9359)
            current_counts['rb'] = int(current_counts['rb'] * 1.0786031)
            
            delta_counts = {k: current_counts[k] - self.last_encoder_counts[k] for k in current_counts}
            v_wheels = {k: (delta_counts[k] * self.distance_per_pulse) / dt for k in delta_counts}

            vy_car = (v_wheels['lf'] + v_wheels['rf'] + v_wheels['lb'] + v_wheels['rb']) / 4.0
            vx_car = (-v_wheels['lf'] + v_wheels['rf'] + v_wheels['lb'] - v_wheels['rb']) / 4.0
            vth_car = (-v_wheels['lf'] + v_wheels['rf'] - v_wheels['lb'] + v_wheels['rb']) / (2.0 * (self.WHEEL_TRACK + self.WHEEL_BASE))
            
            vx_ros_raw = vy_car * self.linear_scale_correction
            vy_ros_raw = -vx_car * self.linear_scale_correction
            vth_ros_raw = vth_car * self.angular_scale_correction

            vx_filtered, vy_filtered, vth_filtered = self.apply_velocity_filter(vx_ros_raw, vy_ros_raw, vth_ros_raw, dt)

            delta_x = (vx_filtered * math.cos(self.th) - vy_filtered * math.sin(self.th)) * dt
            delta_y = (vx_filtered * math.sin(self.th) + vy_filtered * math.cos(self.th)) * dt
            delta_th = vth_filtered * dt
            self.x += delta_x
            self.y += delta_y
            self.th += delta_th
            
            odom_quat = tf_transformations.quaternion_from_euler(0, 0, self.th)
            odom_msg = Odometry()
            odom_msg.header.stamp = current_time.to_msg()
            odom_msg.header.frame_id = "odom"
            odom_msg.child_frame_id = "base_link"
            odom_msg.pose.pose.position.x, odom_msg.pose.pose.position.y = self.x, self.y
            odom_msg.pose.pose.orientation.x, odom_msg.pose.pose.orientation.y, odom_msg.pose.pose.orientation.z, odom_msg.pose.pose.orientation.w = odom_quat
            odom_msg.twist.twist.linear.x, odom_msg.twist.twist.linear.y, odom_msg.twist.twist.angular.z = vx_filtered, vy_filtered, vth_filtered
            self.odom_pub.publish(odom_msg)
            
            self.last_time, self.last_encoder_counts = current_time, current_counts

    def _apply_lidar_correction(self, raw_points):
        corrected_points = []
        OFFSET_X, OFFSET_Y, Y_CORRECTION_FACTOR = 5.9, -20.14, 0.11923
        for angle_deg_raw, dist_mm_raw in raw_points:
            if dist_mm_raw <= 0: continue
            x_calc = dist_mm_raw + OFFSET_X
            y_calc = dist_mm_raw * Y_CORRECTION_FACTOR + OFFSET_Y
            corrected_dist_mm = math.sqrt(x_calc**2 + y_calc**2)
            angle_shift_deg = math.degrees(math.atan2(y_calc, x_calc))
            corrected_angle_deg = (angle_deg_raw - angle_shift_deg) % 360.0
            corrected_points.append((corrected_angle_deg, corrected_dist_mm))
        return corrected_points

    def _filter_lidar_data(self, points):
        if not points: return []
        points.sort(key=lambda p: p[0])
        clusters, current_cluster = [], [points[0]]
        MAX_ANGLE_GAP_DEG, MAX_DIST_JUMP_RATIO = 5.0, 0.25
        for i in range(1, len(points)):
            prev_angle, prev_dist = points[i-1]
            curr_angle, curr_dist = points[i]
            angle_diff = curr_angle - prev_angle + (360 if curr_angle - prev_angle < -180 else 0)
            if angle_diff > MAX_ANGLE_GAP_DEG or abs(curr_dist - prev_dist) > (max(prev_dist, 1) * MAX_DIST_JUMP_RATIO):
                clusters.append(current_cluster)
                current_cluster = [points[i]]
            else:
                current_cluster.append(points[i])
        clusters.append(current_cluster)
        return [p for cluster in clusters if len(cluster) >= 2 for p in cluster]

    def publish_lidar_data(self, raw_points: list, scan_timestamp=None):
        """发布激光扫描数据,使用传入的时间戳"""
        if not raw_points:
            return
        
        corrected_points = self._apply_lidar_correction(raw_points)
        filtered_points = self._filter_lidar_data(corrected_points)
        
        scan_msg = LaserScan()
        
        # ===== 关键修改:使用传入的时间戳,如果没有才用当前时间 =====
        if scan_timestamp is not None:
            scan_msg.header.stamp = scan_timestamp.to_msg()
        else:
            scan_msg.header.stamp = self.get_clock().now().to_msg()
        
        scan_msg.header.frame_id = "laser_frame"
        
        num_readings = 400
        scan_msg.angle_increment = (2 * math.pi) / num_readings
        scan_msg.angle_min = 0.0
        scan_msg.angle_max = (2 * math.pi) - scan_msg.angle_increment
        scan_msg.scan_time = 1.0 / 6.0
        scan_msg.time_increment = (1.0 / 6.0) / num_readings
        scan_msg.range_min = 0.12
        scan_msg.range_max = 8.0
        scan_msg.ranges = [float('inf')] * num_readings

        for angle_deg, dist_mm in filtered_points:
            dist_m = dist_mm / 1000.0
            if not (scan_msg.range_min < dist_m < scan_msg.range_max):
                continue
            index = int(round(math.radians(angle_deg) / scan_msg.angle_increment))
            if 0 <= index < num_readings:
                if scan_msg.ranges[index] > dist_m:
                    scan_msg.ranges[index] = dist_m
        
        valid_points = sum(1 for r in scan_msg.ranges if r != float('inf'))
        if valid_points < 10:
            self.get_logger().warn(
                f"Filtered scan has too few points ({valid_points}). Skipping publication.",
                throttle_duration_sec=2.0
            )
            return
        
        self.scan_pub.publish(scan_msg)

    async def start_server_async(self):
        self.loop = asyncio.get_running_loop()
        handler_with_node = lambda ws: websocket_handler(ws, self)
        
        async with websockets.serve(handler_with_node, self.host, self.port, ping_interval=20, ping_timeout=20):
            self.get_logger().info(f"WebSocket server started on ws://{self.host}:{self.port}")
            await asyncio.Future() # run forever

def main(args=None):
    rclpy.init(args=args)
    bridge_node = ESP32WebSocketBridge()
    executor_thread = None
    try:
        executor = rclpy.executors.MultiThreadedExecutor()
        executor.add_node(bridge_node)
        executor_thread = threading.Thread(target=executor.spin, daemon=True)
        executor_thread.start()
        
        bridge_node.get_logger().info("Starting asyncio event loop for WebSocket server...")
        asyncio.run(bridge_node.start_server_async())
        
    except KeyboardInterrupt:
        bridge_node.get_logger().info("KeyboardInterrupt received, shutting down.")
    except Exception as e:
        bridge_node.get_logger().fatal(f"An unhandled exception occurred in main: {e}", )
    finally:
        if rclpy.ok():
            bridge_node.destroy_node()
            rclpy.shutdown()
        if executor_thread and executor_thread.is_alive():
            executor_thread.join()

if __name__ == '__main__':
    main()
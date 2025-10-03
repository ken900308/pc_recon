#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 作用：
#   1) 監聽 /mast3r/pointcloud（sensor_msgs/PointCloud2）
#   2) 取第一筆訊息的 header.stamp 作為 t0
#   3) 在 t0 查 TF:   map → <camera_frame>    （預設 camera_color_optical_frame）
#   4) 發布 /tf_static:  map → mast3r_map      （= 第 3 步查到的 transform）
# 說明：
#   - 我們選擇「map 為 parent、mast3r_map 為 child」，這樣不用做矩陣反轉（直接用查到的 map→camera 當 map→mast3r_map，因為 t0 時 camera 與 mast3r_map 原點重合）。
#   - 若你的 MASt3R 第一幀不是把 camera 放在 mast3r_map 原點，請把 `ASSUME_CAMERA_IS_MAST3R_ORIGIN` 設為 False，並提供/計算 T(mast3r_map→camera) 再做鏈結。

import math
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import TransformStamped
import tf2_ros

ASSUME_CAMERA_IS_MAST3R_ORIGIN = True  # 常見設定：MASt3R 以第一幀相機為地圖原點

def quat_normalize(x, y, z, w):
    n = math.sqrt(x*x + y*y + z*z + w*w)
    if n == 0.0:
        return (0.0, 0.0, 0.0, 1.0)
    return (x/n, y/n, z/n, w/n)

class AutoAnchor(Node):
    def __init__(self):
        super().__init__('auto_anchor_from_pointcloud')

        # 參數（可在 CLI 或 YAML 覆寫）
        self.declare_parameter('world_frame', 'map')                         # Stretch 世界
        self.declare_parameter('camera_frame', 'camera_color_optical_frame') # D435i 彩色光學座標
        self.declare_parameter('mast3r_frame', 'mast3r_map')                 # MASt3R 地圖座標
        self.declare_parameter('wait_timeout_sec', 1.0)                      # lookup_transform 等待時間
        self.declare_parameter('fallback_to_latest', True)                   # 若 t0 查不到，是否退回 latest
        self.declare_parameter('latched_republish', True)                    # 啟動時自動重送 /tf_static（有訂閱就收到）

        self.world = self.get_parameter('world_frame').get_parameter_value().string_value
        self.camera = self.get_parameter('camera_frame').get_parameter_value().string_value
        self.mast3r = self.get_parameter('mast3r_frame').get_parameter_value().string_value
        self.wait_timeout = float(self.get_parameter('wait_timeout_sec').value)
        self.fallback_latest = bool(self.get_parameter('fallback_to_latest').value)
        self.latched_republish = bool(self.get_parameter('latched_republish').value)

        # TF buffer/listener + static broadcaster
        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster(self)

        # 訂閱點雲（BestEffort 比較寬鬆）
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.pc_sub = self.create_subscription(PointCloud2, '/mast3r/pointcloud',
                                               self.on_cloud, qos)

        self.anchored = False
        self.get_logger().info(f'[AutoAnchor] Waiting first cloud on /mast3r/pointcloud '
                               f'→ lookup {self.world} → {self.camera} @ stamp → '
                               f'publish {self.world} → {self.mast3r} on /tf_static')

        # 可選：節點啟動時重新送一次已知的 static（如果之前已經送過）
        if self.latched_republish:
            self.create_timer(1.0, self.repub_if_ready)

    def repub_if_ready(self):
        # 這個計時器只做「如果已經錨過就重送一次」，避免新訂閱者收不到
        if self.anchored and hasattr(self, 'last_tf'):
            self.static_broadcaster.sendTransform(self.last_tf)

    def on_cloud(self, msg: PointCloud2):
        if self.anchored:
            return
        stamp = rclpy.time.Time(seconds=msg.header.stamp.sec,
                                nanoseconds=msg.header.stamp.nanosec)
        self.get_logger().info(f'[AutoAnchor] First cloud stamp = {stamp.nanoseconds/1e9:.9f}s '
                               f'({msg.header.stamp.sec}+{msg.header.stamp.nanosec}ns)')

        # 先嘗試在 t0 查 world→camera
        try:
            tr = self.tf_buffer.lookup_transform(
                self.world,           # target frame
                self.camera,          # source frame
                stamp,                # t0（與點雲同時）
                timeout=Duration(seconds=self.wait_timeout)
            )
            self.get_logger().info('[AutoAnchor] lookup @t0 OK')
        except Exception as e:
            self.get_logger().warn(f'[AutoAnchor] lookup @t0 failed: {repr(e)}')
            if not self.fallback_latest:
                return
            # 退回「最新」：TIME_ZERO
            try:
                tr = self.tf_buffer.lookup_transform(
                    self.world,
                    self.camera,
                    rclpy.time.Time(),  # latest available
                    timeout=Duration(seconds=self.wait_timeout)
                )
                self.get_logger().info('[AutoAnchor] fallback to latest OK '
                                       '(錨點非嚴格第一幀，但可先跑通)')
            except Exception as e2:
                self.get_logger().error(f'[AutoAnchor] fallback latest failed: {repr(e2)}')
                return

        # 依「第一幀相機 = mast3r_map 原點」的常見假設，直接用 world→camera 當 world→mast3r_map
        if ASSUME_CAMERA_IS_MAST3R_ORIGIN:
            map_to_mast3r = tr
            map_to_mast3r.child_frame_id = self.mast3r
            map_to_mast3r.header.frame_id = self.world
        else:
            # 若不是此假設，這裡應加上 (world→camera) * (camera→mast3r_map) 反解
            self.get_logger().error('ASSUME_CAMERA_IS_MAST3R_ORIGIN=False 尚未實作，請提供外參')
            return

        # 正規化四元數（避免驅動偶爾給出未歸一的情況）
        q = map_to_mast3r.transform.rotation
        qx, qy, qz, qw = quat_normalize(q.x, q.y, q.z, q.w)
        map_to_mast3r.transform.rotation.x = qx
        map_to_mast3r.transform.rotation.y = qy
        map_to_mast3r.transform.rotation.z = qz
        map_to_mast3r.transform.rotation.w = qw

        # 發 /tf_static（帶 stamp 無所謂，static 會被 latched）
        self.static_broadcaster.sendTransform(map_to_mast3r)
        self.last_tf = map_to_mast3r
        self.anchored = True

        t = map_to_mast3r.transform.translation
        self.get_logger().info(
            f'[AutoAnchor] PUBLISHED static TF  {self.world} → {self.mast3r}  '
            f't=({t.x:.3f},{t.y:.3f},{t.z:.3f}) '
            f'q=({qx:.5f},{qy:.5f},{qz:.5f},{qw:.5f})'
        )

def main():
    rclpy.init()
    node = AutoAnchor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

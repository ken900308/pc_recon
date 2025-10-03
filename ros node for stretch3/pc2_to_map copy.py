import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.duration import Duration
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener
import numpy as np

# 先嘗試使用官方的 do_transform_cloud；失敗就走 fallback
USE_TF2_SENSOR = True
try:
    from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud
except Exception:
    USE_TF2_SENSOR = False
    from sensor_msgs_py import point_cloud2 as pc2

def transform_from_tf(T):
    t = T.transform.translation
    q = T.transform.rotation
    # 四元數 -> 旋轉矩陣
    x,y,z,w = q.x, q.y, q.z, q.w
    R = np.array([
        [1-2*(y*y+z*z), 2*(x*y - z*w),  2*(x*z + y*w)],
        [2*(x*y + z*w),  1-2*(x*x+z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),  2*(y*z + x*w), 1-2*(x*x+y*y)]
    ], dtype=np.float32)
    tvec = np.array([t.x, t.y, t.z], dtype=np.float32)
    return R, tvec

def do_transform_cloud_fallback(msg_in, T):
    """
    僅支援包含 x,y,z,(rgb) 的 PointCloud2，將點雲用 T 轉到新座標。
    - 會保留 header.stamp（caller 再把 frame_id 改成目標）
    - rgb 以 UINT32 寫回（保持原始 4 bytes，不失真）
    """
    import struct
    import numpy as np
    from sensor_msgs_py import point_cloud2 as pc2
    from sensor_msgs.msg import PointCloud2, PointField

    # 取得旋轉/平移
    R, t = transform_from_tf(T)        # R: (3,3), t: (1,3) or (3,)

    # 解析欄位
    fields_dict = {f.name: f for f in msg_in.fields}
    has_rgb = 'rgb' in fields_dict

    # 讀取點資料
    gen = pc2.read_points(
        msg_in,
        field_names=('x', 'y', 'z', 'rgb') if has_rgb else ('x', 'y', 'z'),
        skip_nans=True
    )
    pts, colors = [], []
    for p in gen:
        if has_rgb:
            x, y, z, rgb = p
            colors.append(rgb)   # 可能是 float32（packed）或 uint32
        else:
            x, y, z = p
        pts.append((x, y, z))

    # 空雲：直接回傳空的（沿用 header）
    if not pts:
        out_empty = PointCloud2()
        out_empty.header = msg_in.header
        return out_empty

    # 幾何轉換
    P = np.asarray(pts, dtype=np.float32)     # (N,3)
    P_out = (P @ R.T) + t                     # 右乘 R^T 等價左乘 R

    # 準備輸出 fields（rgb 一定用 UINT32）
    out_fields = [
        PointField(name='x', offset=0,  datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4,  datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8,  datatype=PointField.FLOAT32, count=1),
    ]
    data = []

    if has_rgb:
        out_fields.append(PointField(name='rgb', offset=12, datatype=PointField.UINT32, count=1))

        # 依輸入 endianness 決定 pack/unpack 方向（預設 ROS 多為 little-endian）
        fmt_f = '<f' if not msg_in.is_bigendian else '>f'
        fmt_I = '<I' if not msg_in.is_bigendian else '>I'

        for i in range(P_out.shape[0]):
            rgb_val = colors[i]
            # 如果 read_points 回來是 float（常見：packed RGB 存成 float32）
            if isinstance(rgb_val, (float, np.floating)):
                rgb_bytes = struct.pack(fmt_f, float(rgb_val))  # 保留原 4 bytes
                rgb_uint  = struct.unpack(fmt_I, rgb_bytes)[0]
            else:
                # 已是 int/np.uint32，就取低 32 位
                rgb_uint = int(rgb_val) & 0xFFFFFFFF

            data.append((
                float(P_out[i, 0]), float(P_out[i, 1]), float(P_out[i, 2]), rgb_uint
            ))
    else:
        # 無 rgb
        for i in range(P_out.shape[0]):
            data.append((
                float(P_out[i, 0]), float(P_out[i, 1]), float(P_out[i, 2])
            ))

    # 建立輸出雲（沿用 stamp，caller 外部再把 frame_id 改目標）
    header = msg_in.header
    out_msg = pc2.create_cloud(header, out_fields, data)
    # create_cloud 會以 little-endian 建立；若你真的需要 big-endian，可自行改 out_msg.is_bigendian
    out_msg.is_bigendian = False

    # 點步長/列步長由 fields 自動計算（x,y,z,rgb → 16 bytes）
    return out_msg


class Pc2ToMap(Node):
    def __init__(self):
        super().__init__('pc2_to_map')
        self.declare_parameter('input_topic', '/mast3r/pointcloud')
        self.declare_parameter('output_topic', '/mast3r/pointcloud_in_map')
        self.declare_parameter('cloud_frame', 'mast3r_map')
        self.declare_parameter('world_frame', 'map')
        self.declare_parameter('lookup_timeout_sec', 0.5)
        self.declare_parameter('qos_best_effort', True)
        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.cloud_frame = self.get_parameter('cloud_frame').value
        self.world_frame = self.get_parameter('world_frame').value
        self.lookup_timeout = float(self.get_parameter('lookup_timeout_sec').value)
        best_effort = bool(self.get_parameter('qos_best_effort').value)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT if best_effort else ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST, depth=10
        )
        self.sub = self.create_subscription(PointCloud2, self.input_topic, self.on_cloud, qos)
        self.pub = self.create_publisher(PointCloud2, self.output_topic, qos)
        self.get_logger().info(f'[Pc2ToMap] {self.input_topic}({self.cloud_frame}) → '
                               f'{self.output_topic}({self.world_frame}); '
                               f'backend={"tf2_sensor_msgs" if USE_TF2_SENSOR else "python-fallback"}')

    def on_cloud(self, msg):
        src = msg.header.frame_id or self.cloud_frame
        stamp = rclpy.time.Time(seconds=msg.header.stamp.sec, nanoseconds=msg.header.stamp.nanosec)
        try:
            T = self.tf_buffer.lookup_transform(self.world_frame, src, stamp,
                                                timeout=Duration(seconds=self.lookup_timeout))
        except Exception as e:
            # 退回最新，避免因為 t0 過期而全部丟掉
            try:
                T = self.tf_buffer.lookup_transform(self.world_frame, src, rclpy.time.Time(),
                                                    timeout=Duration(seconds=self.lookup_timeout))
                self.get_logger().warn(f'[Pc2ToMap] lookup @t failed, use latest. reason={repr(e)}')
            except Exception as e2:
                self.get_logger().error(f'[Pc2ToMap] transform failed: {repr(e2)}')
                return

        if USE_TF2_SENSOR:
            out = do_transform_cloud(msg, T)
        else:
            out = do_transform_cloud_fallback(msg, T)

        out.header.frame_id = self.world_frame
        self.pub.publish(out)

def main():
    rclpy.init()
    node = Pc2ToMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

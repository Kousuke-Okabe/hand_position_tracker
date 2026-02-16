#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math


class EndEffectorPositionListener(Node):
    def __init__(self):
        super().__init__('ee_position_listener')
        
        # TF2のバッファとリスナーを初期化
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 0.1秒ごとに位置を取得(10Hz)
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        self.get_logger().info('End Effector Position Listener started')
        
    def timer_callback(self):
        # 基準フレームとターゲットフレーム
        from_frame = 'world'  # または 'link_base'
        to_frame = 'link_eef'
        
        try:
            # 最新の変換を取得
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform(
                from_frame,
                to_frame,
                now,
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            
            # 位置を取得
            x = trans.transform.translation.x
            y = trans.transform.translation.y
            z = trans.transform.translation.z
            
            # 姿勢(クォータニオン)を取得
            qx = trans.transform.rotation.x
            qy = trans.transform.rotation.y
            qz = trans.transform.rotation.z
            qw = trans.transform.rotation.w
            
            # オイラー角に変換(オプション)
            roll, pitch, yaw = self.quaternion_to_euler(qx, qy, qz, qw)
            
            # ログ出力
            self.get_logger().info(
                f'Position: x={x:.3f}, y={y:.3f}, z={z:.3f} | '
                f'Orientation(Quaternion): x={qx:.3f}, y={qy:.3f}, z={qz:.3f}, w={qw:.3f} | '
                f'Orientation(RPY): roll={math.degrees(roll):.1f}°, '
                f'pitch={math.degrees(pitch):.1f}°, yaw={math.degrees(yaw):.1f}°'
            )
            
        except TransformException as ex:
            self.get_logger().warn(
                f'Could not transform {from_frame} to {to_frame}: {ex}'
            )
            
    def quaternion_to_euler(self, x, y, z, w):
        """クォータニオンをオイラー角(roll, pitch, yaw)に変換"""
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        
        # Pitch (y-axis rotation)
        sinp = 2 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)
        
        # Yaw (z-axis rotation)
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw


def main(args=None):
    rclpy.init(args=args)
    node = EndEffectorPositionListener()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
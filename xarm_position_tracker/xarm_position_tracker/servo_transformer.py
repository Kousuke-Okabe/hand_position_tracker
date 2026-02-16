
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from geometry_msgs.msg import TwistStamped
from geometry_msgs.msg import Pose
import numpy as np
import math


class ServoTransformerNode(Node):
    def __init__(self):
        super().__init__('servo_transformer')
        
        # --- ROS2パラメータ: 動作範囲の境界 ---!
        self.declare_parameter('x_min', 0.2)
        self.declare_parameter('x_max', 0.8)
        self.declare_parameter('y_min', -0.35)
        self.declare_parameter('y_max', 0.35)
        self.declare_parameter('z_min', 0.28)
        self.declare_parameter('z_max', 0.7)

        # パラメータ値を取得
        self.x_min = self.get_parameter('x_min').value
        self.x_max = self.get_parameter('x_max').value
        self.y_min = self.get_parameter('y_min').value
        self.y_max = self.get_parameter('y_max').value
        self.z_min = self.get_parameter('z_min').value
        self.z_max = self.get_parameter('z_max').value
        # !
        
        # TF2のバッファとリスナーを初期化
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.subscription = self.create_subscription(Pose, 'target_pose', self.pose_callback, 10)
        self.twist_pub = self.create_publisher(TwistStamped, '/servo_server/delta_twist_cmds', 10)

        # 制御モードフラグ (True: 位置のみ, False: 位置+姿勢)
        # 姿勢を垂直に保つため、内部では常に姿勢制御を行う
        self.control_position_only = False  # 姿勢制御を有効化
        
        # エンドエフェクタを地面に対して垂直(下向き)に保つための目標姿勢
        # この値はロボットの座標系に応じて調整が必要
        # 以下は一般的なZ軸下向きの姿勢 (180度X軸回転)
        self.fixed_orientation = self.euler_to_quaternion(math.pi, 0, 0)  # Roll=180°, Pitch=0°, Yaw=0°
        
        self.get_logger().info('Servo Transformer started')
        self.get_logger().info(f'Fixed orientation (quaternion): w={self.fixed_orientation[0]:.3f}, '
                                f'x={self.fixed_orientation[1]:.3f}, y={self.fixed_orientation[2]:.3f}, '
                                f'z={self.fixed_orientation[3]:.3f}')

    def euler_to_quaternion(self, roll, pitch, yaw):
        """
        オイラー角(roll, pitch, yaw)をクォータニオン[w, x, y, z]に変換
        """
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        w = cr * cp * cy + sr * sp * sy
        x = sr * cp * cy - cr * sp * sy
        y = cr * sp * cy + sr * cp * sy
        z = cr * cp * sy - sr * sp * cy

        return np.array([w, x, y, z])

    def pose_callback(self, msg):
        target_pose_input = msg
        self.get_logger().info(f'Received target_pose: x={target_pose_input.position.x:.3f}, '
                                f'y={target_pose_input.position.y:.3f}, z={target_pose_input.position.z:.3f}')
        
        # 目標姿勢を作成: 位置は入力値、姿勢は固定値
        target_pose = Pose()
        target_pose.position = target_pose_input.position
        target_pose.orientation.w = self.fixed_orientation[0]
        target_pose.orientation.x = self.fixed_orientation[1]
        target_pose.orientation.y = self.fixed_orientation[2]
        target_pose.orientation.z = self.fixed_orientation[3]
        
        eef_pose = self.get_eef_pose()
        if eef_pose is None:
            self.get_logger().warn('Could not get EEF pose')
            return
        else:
            self.get_logger().info(f'Current EEF position: x={eef_pose.position.x:.3f}, '
                                    f'y={eef_pose.position.y:.3f}, z={eef_pose.position.z:.3f}')

        cmd_vel = self.calc_cmd_vel(target_pose, eef_pose)
        self.get_logger().info(f'Calculated cmd_vel - linear: [{cmd_vel.twist.linear.x:.3f}, '
                                f'{cmd_vel.twist.linear.y:.3f}, {cmd_vel.twist.linear.z:.3f}], '
                                f'angular: [{cmd_vel.twist.angular.x:.3f}, {cmd_vel.twist.angular.y:.3f}, '
                                f'{cmd_vel.twist.angular.z:.3f}]')

        self.twist_pub.publish(cmd_vel)
        self.get_logger().info(f'Published cmd_vel!')

    def get_eef_pose(self):
        # 基準フレームとターゲットフレーム
        from_frame = 'link_base'
        to_frame = 'link_eef'
        eef_pose = Pose()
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

            eef_pose.position.x = x
            eef_pose.position.y = y
            eef_pose.position.z = z
            eef_pose.orientation.x = qx
            eef_pose.orientation.y = qy
            eef_pose.orientation.z = qz
            eef_pose.orientation.w = qw

            return eef_pose
        
        except TransformException as ex:
            self.get_logger().warn(
                f'Could not transform {from_frame} to {to_frame}: {ex}'
            )
            return None
        
    def calc_cmd_vel(self, target_pose, eef_pose):
        """
        比例制御ベースで速度指令を計算
        
        Args:
            target_pose: 目標姿勢 (geometry_msgs.msg.Pose) - 位置と固定姿勢を含む
            eef_pose: 現在のエンドエフェクタ姿勢 (geometry_msgs.msg.Pose)
        
        Returns:
            cmd_vel: 速度指令 (geometry_msgs.msg.TwistStamped)
        """
        
        # --- パラメータ設定 ---
        K_linear = 3.0          # 並進速度の比例ゲイン
        K_angular = 3.0         # 角速度の比例ゲイン (姿勢保持のため増加)
        max_linear_vel = 3.0   # 最大並進速度 [m/s]
        max_angular_vel = 1.5   # 最大角速度 [rad/s] (姿勢保持のため増加)
        position_tolerance = 0.0025  # 位置到達判定閾値 [m] (2.5mm)
        orientation_tolerance = 0.05  # 姿勢到達判定閾値 [rad] (約3度)
        
        # --- 位置誤差の計算 ---
        position_error = np.array([
            target_pose.position.x - eef_pose.position.x,
            target_pose.position.y - eef_pose.position.y,
            target_pose.position.z - eef_pose.position.z
        ])
        
        position_distance = np.linalg.norm(position_error)
        
        # --- 姿勢誤差の計算 (常に実行して垂直姿勢を維持) ---
        # 現在の姿勢クォータニオン
        q_current = np.array([
            eef_pose.orientation.w,
            eef_pose.orientation.x,
            eef_pose.orientation.y,
            eef_pose.orientation.z
        ])
        
        # 目標姿勢クォータニオン (固定された垂直姿勢)
        q_target = np.array([
            target_pose.orientation.w,
            target_pose.orientation.x,
            target_pose.orientation.y,
            target_pose.orientation.z
        ])
        
        # クォータニオンの差分を計算 (q_error = q_target * q_current^-1)
        q_error = self.quaternion_multiply(
            q_target,
            self.quaternion_conjugate(q_current)
        )
        
        # クォータニオン差分から角度軸表現に変換
        orientation_error = self.quaternion_to_axis_angle(q_error)
        orientation_magnitude = np.linalg.norm(orientation_error)
        
        # 角速度を計算
        angular_velocity = K_angular * orientation_error
        
        # 角速度の制限
        angular_speed = np.linalg.norm(angular_velocity)
        if angular_speed > max_angular_vel:
            angular_velocity = angular_velocity / angular_speed * max_angular_vel
        
        # --- 到達判定 ---
        position_reached = position_distance < position_tolerance
        orientation_reached = orientation_magnitude < orientation_tolerance
        
        if position_reached and orientation_reached:
            self.get_logger().info('Target reached!', throttle_duration_sec=1.0)
            cmd_vel = TwistStamped()
            cmd_vel.header.stamp = self.get_clock().now().to_msg()
            cmd_vel.header.frame_id = 'link_base'
            return cmd_vel
        
        # --- 比例制御で並進速度計算 ---
        linear_velocity = K_linear * position_error
        
        # --- 速度制限 ---
        # 並進速度の制限
        linear_speed = np.linalg.norm(linear_velocity)
        if linear_speed > max_linear_vel:
            linear_velocity = linear_velocity / linear_speed * max_linear_vel
        
        
        
        # --- ハードリミット: 境界外への速度成分をカット ---!
        current_pos = np.array([eef_pose.position.x, eef_pose.position.y, eef_pose.position.z])

        # X軸の境界チェック
        if current_pos[0] <= self.x_min and linear_velocity[0] < 0:
            linear_velocity[0] = 0.0
        if current_pos[0] >= self.x_max and linear_velocity[0] > 0:
            linear_velocity[0] = 0.0

        # Y軸の境界チェック
        if current_pos[1] <= self.y_min and linear_velocity[1] < 0:
            linear_velocity[1] = 0.0
        if current_pos[1] >= self.y_max and linear_velocity[1] > 0:
            linear_velocity[1] = 0.0

        # Z軸の境界チェック
        if current_pos[2] <= self.z_min and linear_velocity[2] < 0:
            linear_velocity[2] = 0.0
        if current_pos[2] >= self.z_max and linear_velocity[2] > 0:
            linear_velocity[2] = 0.0
        # !
        
        # --- TwistStampedメッセージの作成 ---
        cmd_vel = TwistStamped()
        cmd_vel.header.stamp = self.get_clock().now().to_msg()
        cmd_vel.header.frame_id = 'link_base'
        
        # 並進速度
        cmd_vel.twist.linear.x = float(linear_velocity[0])
        cmd_vel.twist.linear.y = float(linear_velocity[1])
        cmd_vel.twist.linear.z = float(linear_velocity[2])
        
        # 角速度 (常に姿勢を固定姿勢に制御)
        cmd_vel.twist.angular.x = float(angular_velocity[0])
        cmd_vel.twist.angular.y = float(angular_velocity[1])
        cmd_vel.twist.angular.z = float(angular_velocity[2])
        
        return cmd_vel


    def quaternion_multiply(self, q1, q2):
        """
        2つのクォータニオンを乗算
        q = [w, x, y, z]形式
        """
        w1, x1, y1, z1 = q1
        w2, x2, y2, z2 = q2
        
        return np.array([
            w1*w2 - x1*x2 - y1*y2 - z1*z2,
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2
        ])


    def quaternion_conjugate(self, q):
        """
        クォータニオンの共役 (逆回転)
        q = [w, x, y, z]形式
        """
        return np.array([q[0], -q[1], -q[2], -q[3]])


    def quaternion_to_axis_angle(self, q):
        """
        クォータニオンを角度軸表現(axis-angle)に変換
        戻り値: 回転軸 × 回転角度 のベクトル [rad]
        """
        w, x, y, z = q
        
        # 回転角度を計算
        angle = 2 * np.arccos(np.clip(w, -1.0, 1.0))
        
        # 回転軸を計算
        sin_half_angle = np.sqrt(1 - w*w)
        
        if sin_half_angle < 1e-6:
            # 回転がほぼゼロの場合
            return np.array([0.0, 0.0, 0.0])
        
        axis = np.array([x, y, z]) / sin_half_angle
        
        # 角度軸表現 (回転軸 × 回転角度)
        return axis * angle


def main(args=None):
    rclpy.init(args=args)
    node = ServoTransformerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

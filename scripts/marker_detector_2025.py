#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor  # 멀티 스레드 실행을 위해 추가
from std_msgs.msg import Int64
from geometry_msgs.msg import PoseStamped, Point
from ros2_aruco_interfaces.msg import ArucoMarkers
from icuas25_msgs.msg import TargetInfo
import numpy as np
from tf_transformations import quaternion_matrix
import os


class ArucoTracker(Node):
    def __init__(self, drone_name):
        super().__init__(f'{drone_name}_tracker')  # 각 드론에 대한 개별 노드 이름 설정
        
        self.drone_name = drone_name
        self.marker_positions = {}
        self.drone_pose = None

        # 타겟 정보 퍼블리셔 추가
        self.target_publisher = self.create_publisher(TargetInfo, 'target_found', 10)

        # 각 드론의 pose 및 aruco_markers 토픽 구독 설정
        self.create_subscription(PoseStamped, f'/{drone_name}/pose', self.pose_callback, 10)
        self.create_subscription(ArucoMarkers, f'/{drone_name}/aruco_markers', self.aruco_callback, 10)

    def pose_callback(self, msg):
        self.drone_pose = msg

    def aruco_callback(self, msg):
        if not msg.marker_ids or self.drone_pose is None:
            return

        # 현재 드론의 위치 및 방향 정보
        pose = self.drone_pose
        drone_position = np.array([
            pose.pose.position.x,
            pose.pose.position.y,
            pose.pose.position.z
        ])

        quaternion = (
            pose.pose.orientation.x,
            pose.pose.orientation.y,
            pose.pose.orientation.z,
            pose.pose.orientation.w
        )
        rot_matrix = quaternion_matrix(quaternion)[:3, :3]

        for marker_id, pose in zip(msg.marker_ids, msg.poses):
            marker_relative = np.array([
                pose.position.z,  # 카메라 좌표계를 드론 좌표계로 변환
                -pose.position.x,
                -pose.position.y
            ])
            marker_absolute = drone_position + np.dot(rot_matrix, marker_relative)

            # 이동 평균 필터 적용 (노이즈 감소)
            alpha = 0.9
            if marker_id in self.marker_positions:
                prev_pos = self.marker_positions[marker_id]
                marker_absolute = alpha * marker_absolute + (1 - alpha) * prev_pos

            self.marker_positions[marker_id] = marker_absolute

            print(
                f"[{self.drone_name}] Marker ID: {marker_id}, Location: x={marker_absolute[0]:.2f}, "
                f"y={marker_absolute[1]:.2f}, z={marker_absolute[2]:.2f}"
            )

            # 마커 위치를 퍼블리시
            target_msg = TargetInfo()
            id_msg = Int64()
            id_msg.data = marker_id  # Int64 메시지 객체를 생성하고 data 값 설정
            target_msg.id = id_msg.data   # 수정된 부분
            target_msg.location = Point(x=marker_absolute[0], y=marker_absolute[1], z=marker_absolute[2])
            self.target_publisher.publish(target_msg)


def main():
    rclpy.init()

    # 여러 노드를 멀티 스레드로 실행하기 위한 executor 생성
    executor = MultiThreadedExecutor()
    
    # 각 드론의 노드 생성
    num_of_drones = int(os.getenv("NUM_ROBOTS", 5))
    drone_names = []
    for i in range(num_of_drones):
        instance = f"cf_{i+1}"
        drone_names.append(instance)


    nodes = [ArucoTracker(name) for name in drone_names]

    # 각 노드를 executor에 추가
    for node in nodes:
        executor.add_node(node)

    try:
        executor.spin()  # 모든 노드를 동시에 실행
    except KeyboardInterrupt:
        pass
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
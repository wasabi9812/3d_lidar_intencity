from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='sick_reflector_detector',
            executable='detector_node.py',
            name='reflector_detector',
            output='screen',
            parameters=[{
                # 입력 토픽 (SICK XD의 unstructured fullframe)
                'topic': '/lidar1/cloud_unstructured_fullframe',

                # ① 하이 인텐시티 후보 필터
                #   멀리 있는 반사테이프면 180~220부터 시작해서 환경에 맞춰 조정
                'intensity_thresh': 150.0,
                'z_min': -1.0,
                'z_max':  1.0,

                # ② 목표 판 크기 + 허용오차(초기 넉넉)
                'length_target': 0.50,
                'width_target':  0.05,
                'length_tol':    0.20,   # 0.10~0.90 허용
                'width_tol':     0.02,   # 0.00~0.10 허용

                # ③ RANSAC 바닥값(적응형이 이 값 이상으로 자동 상향)
                'inlier_thresh': 0.02,   # base eps (m)
                'min_inliers':   30,     # base minN

                # ④ 최대로 찾을 세그먼트 수
                'max_segments': 3,
            }]
        )
    ])

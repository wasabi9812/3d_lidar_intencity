cmake_minimum_required(VERSION 3.8)
project(sick_reflector_detector)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# 실행 스크립트 설치
install(PROGRAMS
  ${PROJECT_NAME}/detector_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch resource
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

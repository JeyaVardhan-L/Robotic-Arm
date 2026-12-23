cmake_minimum_required(VERSION 3.22)
project(arm_description NONE)

find_package(ament_cmake REQUIRED)

# The model and meshes are generated from robot/arm.yaml; install those, not copies.
set(GENERATED ${CMAKE_CURRENT_SOURCE_DIR}/../../../robot/generated)

install(DIRECTORY launch rviz urdf DESTINATION share/${PROJECT_NAME})
install(FILES ${GENERATED}/arm_ros.urdf ${GENERATED}/model.json DESTINATION share/${PROJECT_NAME}/urdf)
install(DIRECTORY ${GENERATED}/meshes/ DESTINATION share/${PROJECT_NAME}/meshes)

ament_package()

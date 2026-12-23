cmake_minimum_required(VERSION 3.22)
project(arm_app NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../../..)

ament_python_install_package(${PROJECT_NAME})
# The kinematics library and the model it reads, laid out as in the repository.
install(DIRECTORY ${REPO}/armkit DESTINATION ${PYTHON_INSTALL_DIR} PATTERN "__pycache__" EXCLUDE)
install(FILES ${REPO}/robot/generated/model.json
  DESTINATION ${PYTHON_INSTALL_DIR}/robot/generated)

install(PROGRAMS scripts/pick_and_place DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()

cmake_minimum_required(VERSION 3.8)
project(rascl_wp3_ss26_group2)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(rascl_wp3_ss26_group2)

install(
  DIRECTORY launch config data docs
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/wp3_tsk1
  scripts/wp3_tsk2
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

cmake_minimum_required(VERSION 3.8)
project(slam_mr)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# Install directories to share/${PROJECT_NAME}
install(
  DIRECTORY launch urdf worlds config
  DESTINATION share/${PROJECT_NAME}
)

# Install scripts as executables to lib/${PROJECT_NAME}
install(
  PROGRAMS
    scripts/autonomous_navigator.py
    scripts/bubble_band_controller.py
    scripts/apf_controller.py
    scripts/scan_frame_fixer.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

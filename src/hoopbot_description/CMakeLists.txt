cmake_minimum_required(VERSION 3.8)

project(hoopbot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        launch
        urdf
        meshes
        config
        rviz
        worlds
        models
    DESTINATION
        share/${PROJECT_NAME}/
)

# Para que Gazebo encuentre las mallas (package://) y los modelos de la cancha
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()

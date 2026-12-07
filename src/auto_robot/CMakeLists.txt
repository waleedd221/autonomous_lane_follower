cmake_minimum_required(VERSION 3.8)
project(auto_robot)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf meshes worlds launch config scripts reference
        DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()

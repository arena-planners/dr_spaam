cmake_minimum_required(VERSION 3.12)
project(arena_detectors_dr_spaam NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_venv REQUIRED)
find_package(ament_cmake_venv_uv REQUIRED)

uv_venv(PROJECTFILE pyproject.toml)

install(FILES detector_node.py detector.yaml DESTINATION share/${PROJECT_NAME})

ament_package()

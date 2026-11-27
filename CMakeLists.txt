cmake_minimum_required(VERSION 3.16)
project(HRP4CChoreonoid LANGUAGES CXX)

# In the IRSL container, source /choreonoid_ws/install/setup.bash first.
# From this directory, run cmake -S . -B .build -DCMAKE_BUILD_TYPE=Release
# followed by cmake --build .build --parallel 2.
set(CHOREONOID_SKIP_QT_CONFIG ON)
find_package(Choreonoid REQUIRED)

choreonoid_add_simple_controller(HRP4CTrajectoryController HRP4CTrajectoryController.cpp)
set_property(TARGET HRP4CTrajectoryController PROPERTY CXX_STANDARD ${CHOREONOID_CXX_STANDARD})
set_property(TARGET HRP4CTrajectoryController PROPERTY LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}")

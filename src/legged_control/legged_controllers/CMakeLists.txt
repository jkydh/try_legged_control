cmake_minimum_required(VERSION 3.10)
project(legged_controllers)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

## Find catkin macros and libraries
find_package(catkin REQUIRED
        COMPONENTS
        roscpp
        legged_common
        legged_interface
        legged_wbc
        legged_estimation
        controller_interface
        ocs2_legged_robot_ros
        ocs2_self_collision_visualization
        angles
        std_msgs
        std_srvs
        sensor_msgs
        realtime_tools
        )

find_package(PkgConfig REQUIRED)
pkg_check_modules(pinocchio REQUIRED pinocchio)

catkin_package(
        INCLUDE_DIRS
        include
        LIBRARIES
        ${PROJECT_NAME}
        CATKIN_DEPENDS
        roscpp
        legged_common
        legged_interface
        legged_wbc
        legged_estimation
        controller_interface
        ocs2_legged_robot_ros
        ocs2_self_collision_visualization
        angles
        std_msgs
        std_srvs
        sensor_msgs
        realtime_tools
)

###########
## Build ##
###########

include_directories(
        include
        ${catkin_INCLUDE_DIRS}
        ${pinocchio_INCLUDE_DIRS}
)

link_directories(
        ${pinocchio_LIBRARY_DIRS}
)

## Declare a cpp library
add_library(${PROJECT_NAME}
        src/LeggedController.cpp
        src/RaibertSwing.cpp
        )

target_link_libraries(${PROJECT_NAME}
        ${catkin_LIBRARIES}
        ${pinocchio_LIBRARIES}
        )

target_compile_options(${PROJECT_NAME} PUBLIC ${OCS2_CXX_FLAGS})

add_executable(prepare_colt_models src/PrepareColtModels.cpp)
target_link_libraries(prepare_colt_models ${catkin_LIBRARIES} ${pinocchio_LIBRARIES})
target_compile_options(prepare_colt_models PRIVATE ${OCS2_CXX_FLAGS})

if(CATKIN_ENABLE_TESTING)
    catkin_add_gtest(raibert_swing_test test/RaibertSwingTest.cpp)
    if(TARGET raibert_swing_test)
        target_link_libraries(raibert_swing_test ${PROJECT_NAME} ${catkin_LIBRARIES} gtest_main)
        target_compile_features(raibert_swing_test PRIVATE cxx_std_14)
        target_compile_definitions(raibert_swing_test PRIVATE FINAL_RC_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../../final_rc/urdf/final_rc.urdf")
    endif()
    catkin_add_gtest(raibert_math_test test/RaibertMathTest.cpp)
    if(TARGET raibert_math_test)
        target_link_libraries(raibert_math_test ${catkin_LIBRARIES} gtest_main)
        target_compile_features(raibert_math_test PRIVATE cxx_std_14)
    endif()
    catkin_add_gtest(phase_joint_gains_test test/PhaseJointGainsTest.cpp)
    if(TARGET phase_joint_gains_test)
        target_link_libraries(phase_joint_gains_test ${catkin_LIBRARIES} gtest_main)
        target_compile_features(phase_joint_gains_test PRIVATE cxx_std_14)
    endif()
    catkin_add_gtest(topic_imu_test test/TopicImuTest.cpp)
    if(TARGET topic_imu_test)
        target_link_libraries(topic_imu_test ${catkin_LIBRARIES} gtest_main)
        target_compile_features(topic_imu_test PRIVATE cxx_std_14)
    endif()
endif()


# Target trajectories publish node
add_executable(legged_target_trajectories_publisher
        src/TargetTrajectoriesPublisher.cpp
        )
add_dependencies(legged_target_trajectories_publisher
        ${PROJECT_NAME}
        ${catkin_EXPORTED_TARGETS}
        )
target_link_libraries(legged_target_trajectories_publisher
        ${PROJECT_NAME}
        ${catkin_LIBRARIES}
        )
target_compile_options(legged_target_trajectories_publisher PRIVATE ${OCS2_CXX_FLAGS})

add_executable(legged_gait_command src/GaitCommand.cpp)
add_dependencies(legged_gait_command ${catkin_EXPORTED_TARGETS})
target_link_libraries(legged_gait_command ${catkin_LIBRARIES})
target_compile_options(legged_gait_command PRIVATE ${OCS2_CXX_FLAGS})

#########################
###   CLANG TOOLING   ###
#########################
find_package(cmake_clang_tools QUIET)
if (cmake_clang_tools_FOUND)
    message(STATUS "Run clang tooling for target " ${PROJECT_NAME})
    add_clang_tooling(
            TARGETS ${PROJECT_NAME} legged_target_trajectories_publisher legged_gait_command
            SOURCE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/src ${CMAKE_CURRENT_SOURCE_DIR}/include
            CT_HEADER_DIRS ${CMAKE_CURRENT_SOURCE_DIR}/include
            CF_WERROR
    )
endif (cmake_clang_tools_FOUND)

#############
## Install ##
#############

# Mark executables and/or libraries for installation
install(TARGETS ${PROJECT_NAME}
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
        )

# Mark cpp header files for installation
install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.h"
        )

# Install plugins
install(DIRECTORY config launch
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(TARGETS legged_target_trajectories_publisher legged_gait_command
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES legged_controllers_plugins.xml
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
        )

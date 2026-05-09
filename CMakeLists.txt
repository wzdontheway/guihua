cmake_minimum_required(VERSION 3.7.2)
project(KARGO_WS)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED true)

# 查找 OpenCV
find_package(OpenCV 4 REQUIRED)
if(OpenCV_FOUND)
    message(STATUS "OpenCV found: ${OpenCV_VERSION}")
    message(STATUS "OpenCV include: ${OpenCV_INCLUDE_DIRS}")
    include_directories(${OpenCV_INCLUDE_DIRS})
else()
    message(FATAL_ERROR "OpenCV not found!")
endif()

# 查找 Eigen3
find_package(Eigen3 REQUIRED)

message(${CMAKE_SOURCE_DIR})

add_executable(demo main.cpp)
add_executable(getdata getdata.cpp)
add_executable(ljh cargo.cpp)
add_executable(test_fk src/test_fk.cpp)
add_executable(test1 src/test1.cpp)
add_executable(vision_grasp vision_grasp.cpp)
add_executable(ik_target_probe ik_target_probe.cpp)
add_executable(ik_single_target_replay ik_single_target_replay.cpp)
# add_executable(coordinated_demo coordinated_demo.cpp
#     src/trajectory_generator.cpp
#     src/collision_checker.cpp
#     src/whole_body_kinematics.cpp
#     src/coordinated_control.cpp)

target_include_directories(demo PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_include_directories(getdata PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_include_directories(ljh PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_include_directories(test_fk PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_include_directories(test1 PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_include_directories(vision_grasp PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_include_directories(ik_target_probe PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_include_directories(ik_single_target_replay PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_include_directories(vision_grasp PUBLIC ${CMAKE_SOURCE_DIR}/src/)
target_include_directories(vision_grasp PUBLIC ${CMAKE_SOURCE_DIR}/src/vision/)
target_include_directories(vision_grasp PUBLIC ${CMAKE_SOURCE_DIR}/src/planning/)
target_include_directories(vision_grasp PUBLIC ${CMAKE_SOURCE_DIR}/src/control/)
target_include_directories(vision_grasp PUBLIC ${CMAKE_SOURCE_DIR}/src/utils/)
# target_include_directories(coordinated_demo PUBLIC ${CMAKE_SOURCE_DIR}/include/)
# target_include_directories(coordinated_demo PUBLIC ${CMAKE_SOURCE_DIR}/src/)

target_compile_definitions(getdata PRIVATE GETDATA_OUTPUT_DIR="${CMAKE_SOURCE_DIR}")
target_compile_definitions(ljh PRIVATE GETDATA_OUTPUT_DIR="${CMAKE_SOURCE_DIR}")

add_executable(test_qp_ik src/test_qp_ik.cpp)
target_include_directories(test_qp_ik PUBLIC ${CMAKE_SOURCE_DIR}/include/ ${EIGEN3_INCLUDE_DIR})
target_link_libraries(test_qp_ik ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

add_executable(test_qp_ik_path src/test_qp_ik_path.cpp)
target_include_directories(test_qp_ik_path PUBLIC ${CMAKE_SOURCE_DIR}/include/ ${EIGEN3_INCLUDE_DIR})
target_link_libraries(test_qp_ik_path ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

add_executable(execute_ik_path src/execute_ik_path.cpp)
target_include_directories(execute_ik_path PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_link_libraries(execute_ik_path ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

add_executable(sdk_baseline_path src/sdk_baseline_path.cpp)
target_include_directories(sdk_baseline_path PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_link_libraries(sdk_baseline_path ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

add_executable(joint_interp_baseline src/joint_interp_baseline.cpp)
target_include_directories(joint_interp_baseline PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_link_libraries(joint_interp_baseline ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

add_executable(collect_dual_ik_candidates src/collect_dual_ik_candidates.cpp)
target_include_directories(collect_dual_ik_candidates PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_link_libraries(collect_dual_ik_candidates ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

add_executable(debug_edg_feedback src/debug_edg_feedback.cpp)
target_include_directories(debug_edg_feedback PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_link_libraries(debug_edg_feedback ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

add_executable(read_current_fk_pose src/read_current_fk_pose.cpp)
target_include_directories(read_current_fk_pose PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_link_libraries(read_current_fk_pose ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

add_executable(execute_dual_selected_sequence src/execute_dual_selected_sequence.cpp)
target_include_directories(execute_dual_selected_sequence PUBLIC ${CMAKE_SOURCE_DIR}/include/)
target_link_libraries(execute_dual_selected_sequence ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

target_link_libraries(demo ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)
target_link_libraries(getdata ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)
target_link_libraries(ljh ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)
target_link_libraries(test_fk ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)
target_link_libraries(test1 ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)
target_link_libraries(vision_grasp ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread ${OpenCV_LIBS})
target_link_libraries(ik_target_probe ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)
target_link_libraries(ik_single_target_replay ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)
# target_link_libraries(coordinated_demo ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so pthread)

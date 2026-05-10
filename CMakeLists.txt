cmake_minimum_required(VERSION 3.10)
project(KARGO_Bimanual_Paper_WS)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 QUIET)

set(JAKA_LIB ${CMAKE_SOURCE_DIR}/lib/libjakaAPI_2_3_0_DUAL_9.so)
set(COMMON_INCLUDES ${CMAKE_SOURCE_DIR}/include)

function(add_jaka_tool target source)
    add_executable(${target} ${source})
    target_include_directories(${target} PRIVATE ${COMMON_INCLUDES})
    if(Eigen3_FOUND)
        target_include_directories(${target} PRIVATE ${EIGEN3_INCLUDE_DIR})
    endif()
    target_link_libraries(${target} ${JAKA_LIB} pthread)
endfunction()

add_jaka_tool(collect_dual_ik_candidates src/collect_dual_ik_candidates.cpp)
add_jaka_tool(execute_dual_selected_sequence src/execute_dual_selected_sequence.cpp)
add_jaka_tool(read_current_fk_pose src/read_current_fk_pose.cpp)
add_jaka_tool(debug_edg_feedback src/debug_edg_feedback.cpp)

add_jaka_tool(execute_ik_path src/execute_ik_path.cpp)
add_jaka_tool(sdk_baseline_path src/sdk_baseline_path.cpp)
add_jaka_tool(joint_interp_baseline src/joint_interp_baseline.cpp)
add_jaka_tool(test_qp_ik_path src/test_qp_ik_path.cpp)

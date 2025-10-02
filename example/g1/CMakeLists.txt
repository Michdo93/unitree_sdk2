
add_executable(g1_loco_client high_level/g1_loco_client_example.cpp)
target_link_libraries(g1_loco_client unitree_sdk2)

add_executable(g1_arm5_sdk_dds_example high_level/g1_arm5_sdk_dds_example.cpp)
target_link_libraries(g1_arm5_sdk_dds_example unitree_sdk2)

add_executable(g1_fight_pose_arm_sdk_example high_level/g1_fight_pose_arm_sdk_example.cpp)
target_link_libraries(g1_fight_pose_arm_sdk_example unitree_sdk2)

add_executable(g1_fight_pose_arm_sdk_tunable high_level/g1_fight_pose_arm_sdk_tunable.cpp)
target_link_libraries(g1_fight_pose_arm_sdk_tunable unitree_sdk2)

add_executable(g1_arm_pose_tuner high_level/g1_arm_pose_tuner.cpp)
target_link_libraries(g1_arm_pose_tuner unitree_sdk2)

add_executable(g1_arm7_sdk_dds_example high_level/g1_arm7_sdk_dds_example.cpp)
target_link_libraries(g1_arm7_sdk_dds_example unitree_sdk2)

add_executable(g1_arm_action_example high_level/g1_arm_action_example.cpp)
target_link_libraries(g1_arm_action_example unitree_sdk2)

add_executable(g1_damping_mode high_level/g1_damping_mode.cpp)
target_link_libraries(g1_damping_mode unitree_sdk2)

add_executable(g1_locked_standing high_level/g1_locked_standing.cpp)
target_link_libraries(g1_locked_standing unitree_sdk2)

add_executable(g1_operation_control high_level/g1_operation_control.cpp)
target_link_libraries(g1_operation_control unitree_sdk2)

add_executable(g1_status_check high_level/g1_status_check.cpp)
target_link_libraries(g1_status_check unitree_sdk2)

add_executable(g1_ankle_swing_example low_level/g1_ankle_swing_example.cpp)
target_link_libraries(g1_ankle_swing_example unitree_sdk2)

add_executable(g1_audio_client_example audio/g1_audio_client_example.cpp)
target_link_libraries(g1_audio_client_example unitree_sdk2)

add_executable(g1_dex3_example dex3/g1_dex3_example.cpp)
target_link_libraries(g1_dex3_example unitree_sdk2)


find_package(yaml-cpp QUIET)
if(yaml-cpp_FOUND)
    if (${yaml-cpp_VERSION} VERSION_GREATER_EQUAL "0.6")
        message(STATUS "Found yaml-cpp version ${yaml-cpp_VERSION}")
        add_executable(g1_dual_arm_example low_level/g1_dual_arm_example.cpp)
        target_link_libraries(g1_dual_arm_example PRIVATE unitree_sdk2 yaml-cpp)
        target_compile_definitions(g1_dual_arm_example PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
        
        add_executable(g1_fight_pose_example low_level/g1_fight_pose_example.cpp)
        target_link_libraries(g1_fight_pose_example PRIVATE unitree_sdk2 yaml-cpp)
        target_compile_definitions(g1_fight_pose_example PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
        
        add_executable(g1_fight_pose_interactive low_level/g1_fight_pose_interactive.cpp)
        target_link_libraries(g1_fight_pose_interactive PRIVATE unitree_sdk2 yaml-cpp)
        target_compile_definitions(g1_fight_pose_interactive PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
        
        add_executable(g1_pose_editor low_level/g1_pose_editor.cpp)
        target_link_libraries(g1_pose_editor PRIVATE unitree_sdk2 yaml-cpp)
        target_compile_definitions(g1_pose_editor PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
        
        add_executable(g1_fight_pose_balanced low_level/g1_fight_pose_balanced.cpp)
        target_link_libraries(g1_fight_pose_balanced PRIVATE unitree_sdk2 yaml-cpp)
        target_compile_definitions(g1_fight_pose_balanced PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
	add_executable(g1_waist_movement_example low_level/g1_waist_movement_example.cpp)
	target_link_libraries(g1_waist_movement_example PRIVATE unitree_sdk2 yaml-cpp)
	target_compile_definitions(g1_waist_movement_example PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
	
	add_executable(look_left low_level/look_left.cpp)
	target_link_libraries(look_left PRIVATE unitree_sdk2 yaml-cpp)
	target_compile_definitions(look_left PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
	
	add_executable(look_right low_level/look_right.cpp)
	target_link_libraries(look_right PRIVATE unitree_sdk2 yaml-cpp)
	target_compile_definitions(look_right PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
	
	add_executable(victory low_level/victory.cpp)
	target_link_libraries(victory PRIVATE unitree_sdk2 yaml-cpp)
	target_compile_definitions(victory PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
	
	add_executable(look_right_point low_level/look_right_point.cpp)
	target_link_libraries(look_right_point PRIVATE unitree_sdk2 yaml-cpp)
	target_compile_definitions(look_right_point PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
	
	add_executable(look_left_point low_level/look_left_point.cpp)
	target_link_libraries(look_left_point PRIVATE unitree_sdk2 yaml-cpp)
	target_compile_definitions(look_left_point PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
	
	add_executable(fight low_level/fight.cpp)
	target_link_libraries(fight PRIVATE unitree_sdk2 yaml-cpp)
	target_compile_definitions(fight PUBLIC BLIB_DIR="${CMAKE_CURRENT_SOURCE_DIR}/low_level/behavior_lib/")
    else()
        message(STATUS "yaml-cpp version ${yaml-cpp_VERSION} is too old, skipping build of g1_dual_arm_example.")
    endif()
endif()

add_executable(g1_simple_pose_test high_level/g1_simple_pose_test.cpp)
target_link_libraries(g1_simple_pose_test unitree_sdk2)

add_executable(g1_simple_pose_test_auto high_level/g1_simple_pose_test_auto.cpp)
target_link_libraries(g1_simple_pose_test_auto unitree_sdk2)

add_executable(g1_simple_pose_test_auto high_level/g1_arm_sdk_punch.cpp)
target_link_libraries(g1_arm_sdk_punch unitree_sdk2)


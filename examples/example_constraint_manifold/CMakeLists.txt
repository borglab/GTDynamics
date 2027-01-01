cmake_minimum_required(VERSION 3.9...3.29)
project(example_constraint_manifold C CXX)

# Build Executable


# Connecte Poses.
set(CONNECTED_POSES ${PROJECT_NAME}_connected_poses)
add_executable(${CONNECTED_POSES} main_connected_poses.cpp)
target_link_libraries(${CONNECTED_POSES} PUBLIC gtdynamics)
target_include_directories(${CONNECTED_POSES} PUBLIC ${CMAKE_PREFIX_PATH}/include)

add_custom_target(
  ${CONNECTED_POSES}.run
  COMMAND ./${CONNECTED_POSES}
  DEPENDS ${CONNECTED_POSES}
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/examples/${PROJECT_NAME})


# Range Constraint.
set(RANGE_CONSTRAINT ${PROJECT_NAME}_range_constraint)
add_executable(${RANGE_CONSTRAINT} main_range_constraint.cpp)
target_link_libraries(${RANGE_CONSTRAINT} PUBLIC gtdynamics)
target_include_directories(${RANGE_CONSTRAINT} PUBLIC ${CMAKE_PREFIX_PATH}/include)

add_custom_target(
  ${RANGE_CONSTRAINT}.run
  COMMAND ./${RANGE_CONSTRAINT}
  DEPENDS ${RANGE_CONSTRAINT}
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/examples/${PROJECT_NAME})


# Arm Planning.
set(ARM ${PROJECT_NAME}_arm)
add_executable(${ARM} main_arm_kinematic_planning.cpp SerialChain.h)
target_link_libraries(${ARM} PUBLIC gtdynamics)
target_include_directories(${ARM} PUBLIC ${CMAKE_PREFIX_PATH}/include)

add_custom_target(
  ${ARM}.run
  COMMAND ./${ARM}
  DEPENDS ${ARM}
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/examples/${PROJECT_NAME})

# Arm Planning.
set(CABLE_ROBOT ${PROJECT_NAME}_cable_robot)
add_executable(${CABLE_ROBOT} main_cablerobot.cpp)
target_link_libraries(${CABLE_ROBOT} PUBLIC gtdynamics)
target_include_directories(${CABLE_ROBOT} PUBLIC ${CMAKE_PREFIX_PATH}/include)

add_custom_target(
  ${CABLE_ROBOT}.run
  COMMAND ./${CABLE_ROBOT}
  DEPENDS ${CABLE_ROBOT}
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/examples/${PROJECT_NAME})

# Cart pole planning.
set(CART_POLE ${PROJECT_NAME}_cart_pole)
add_executable(${CART_POLE} main_cartpole.cpp CartPoleUtils.h CartPoleUtils.cpp)
target_link_libraries(${CART_POLE} PUBLIC gtdynamics)
target_include_directories(${CART_POLE} PUBLIC ${CMAKE_PREFIX_PATH}/include)

add_custom_target(
  ${CART_POLE}.run
  COMMAND ./${CART_POLE}
  DEPENDS ${CART_POLE}
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/examples/${PROJECT_NAME})


# Quadruped planning.
set(QUADRUPED_MP ${PROJECT_NAME}_quadruped_mp)
add_executable(${QUADRUPED_MP} main_quadruped.cpp QuadrupedUtils.h QuadrupedUtils.cpp)
target_link_libraries(${QUADRUPED_MP} PUBLIC gtdynamics)
target_include_directories(${QUADRUPED_MP} PUBLIC ${CMAKE_PREFIX_PATH}/include)

add_custom_target(
  ${QUADRUPED_MP}.run
  COMMAND ./${QUADRUPED_MP}
  DEPENDS ${QUADRUPED_MP}
  WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/examples/${PROJECT_NAME})


# The three-step case checks rounding of 3 * dt. At 31 steps the goal precedes
# the end of the trajectory. In both cases the soft solver must make progress.
if(TARGET check)
  add_dependencies(check ${QUADRUPED_MP})
  add_dependencies(all.tests ${QUADRUPED_MP})
  foreach(steps IN ITEMS 3 31)
    set(test_name quadruped_soft_${steps}_steps)
    add_test(NAME ${test_name} COMMAND ${QUADRUPED_MP}
      --methods soft --num-steps ${steps} --benchmark-id ${test_name})
    set_tests_properties(${test_name} PROPERTIES
      PASS_REGULAR_EXPRESSION "Soft Constraint: .*iters=[1-9]"
      FAIL_REGULAR_EXPRESSION "Error:")
  endforeach()
endif()

# Full cable robot kinodynamics, including the optional winch factors.
if(GTDYNAMICS_BUILD_CABLE_ROBOT)
  set(CABLE_KINODYNAMICS ${PROJECT_NAME}_cable_kinodynamics)
  add_executable(${CABLE_KINODYNAMICS} main_cablerobot_kinodynamics.cpp)
  target_link_libraries(${CABLE_KINODYNAMICS} PRIVATE gtdynamics)
  add_custom_target(${CABLE_KINODYNAMICS}.run
    COMMAND $<TARGET_FILE:${CABLE_KINODYNAMICS}>
    DEPENDS ${CABLE_KINODYNAMICS})
endif()

# Runtime manifold type sharing; all other examples retain automatic discovery.
add_executable(example_shared_ieconstraint_manifold main_shared_ieconstraint_manifold.cpp)
target_link_libraries(example_shared_ieconstraint_manifold PRIVATE gtdynamics)

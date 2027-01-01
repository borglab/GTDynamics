# Loaded by project(gtdynamics) through CMAKE_PROJECT_gtdynamics_INCLUDE; adds our
# driver at the end of the upstream CMakeLists, so it gets the same compile flags.
# (Arguments of a deferred call are expanded late, hence the full path.)
cmake_language(DEFER CALL include "${CMAKE_SOURCE_DIR}/docker/demo/historical_2023/targets.cmake")

cmake_minimum_required(VERSION 3.8)
project(polygon_coverage_solvers)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rmw REQUIRED)
find_package(rosidl_typesupport_interface REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(ament_index_cpp REQUIRED)
ament_auto_find_build_dependencies()
#Used with ament_cmake_auto to automatically generate dependencies

# Add mono to invoke gk_ma.
find_package(PkgConfig REQUIRED)
pkg_check_modules(MONO mono-2 REQUIRED)

find_library(MONO_NATIVE_LIBRARY
  NAMES mono-native
)

if(NOT MONO_NATIVE_LIBRARY)
  message(FATAL_ERROR "Could not locate libmono-native.so")
endif()

# GkMa managed assembly and native runtime files.
set(GKMA_RUNTIME_DIR
  "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/gk_ma"
)
#include_directories(${MONO_INCLUDE_DIRS})

# Download gk_ma
set(GKMA_INCLUDE_DIR ${CMAKE_BINARY_DIR}/gk_ma-prefix/src/gk_ma)
# gk_ma writes GkMa.exe and libnative_helper.so directly here
# during the build step, before normal CMake installation begins.
file(MAKE_DIRECTORY "${CMAKE_INSTALL_PREFIX}")
#message(${CMAKE_BINARY_DIR})
#message(${PROJECT_SOURCE_DIR})
#message(${CMAKE_CURRENT_SOURCE_DIR})
#message(${CMAKE_INSTALL_PREFIX})
include(ExternalProject)
ExternalProject_Add(
  gk_ma
  URL http://www.cs.nott.ac.uk/~pszdk/gtsp_ma_source_codes.zip
  URL https://polybox.ethz.ch/index.php/s/H4NXeaNPWo6VBrf/download
  DOWNLOAD_NAME gtsp_ma_source_codes.zip
  URL_MD5 765fad8e3746fa3dd9b81be0afb34d35
  PATCH_COMMAND
    COMMAND patch GkMa/OurHeuristic/Algorithm.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/Algorithm.patch
    COMMAND patch NativeHelper/ClusterOptimisation.cpp ${CMAKE_CURRENT_SOURCE_DIR}/patches/ClusterOptimisationCpp.patch
    COMMAND patch GkMa/OurHeuristic/Types/Generation.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/Generation.patch
    COMMAND patch GkMa/OurHeuristic/GeneticAlgorithm.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/GeneticAlgorithm.patch
    COMMAND patch GkMa/Helper.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/Helper.patch
    COMMAND patch NativeHelper/ClusterOptimisation.h ${CMAKE_CURRENT_SOURCE_DIR}/patches/ClusterOptimisationH.patch
    COMMAND patch NativeHelper/ImprovementManager.h ${CMAKE_CURRENT_SOURCE_DIR}/patches/ImprovementManagerH.patch
    COMMAND patch NativeHelper/Insert.cpp ${CMAKE_CURRENT_SOURCE_DIR}/patches/InsertCpp.patch
    COMMAND patch NativeHelper/Insert.h ${CMAKE_CURRENT_SOURCE_DIR}/patches/InsertH.patch
    COMMAND patch NativeHelper/NativeHelper.cpp ${CMAKE_CURRENT_SOURCE_DIR}/patches/NativeHelperCpp.patch
    COMMAND patch NativeHelper/Swap.cpp ${CMAKE_CURRENT_SOURCE_DIR}/patches/SwapCpp.patch
    COMMAND patch NativeHelper/NativeHelper.h ${CMAKE_CURRENT_SOURCE_DIR}/patches/NativeHelperH.patch
    COMMAND patch GkMa/OurHeuristic/NativeHelper.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/NativeHelper.patch
    COMMAND patch GkMa/OurSolver.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/OurSolver.patch
    COMMAND patch GkMa/OurHeuristic/Types/Permutation.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/Permutation.patch
    COMMAND patch GkMa/Program.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/Program.patch
    COMMAND patch GkMa/Solver.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/Solver.patch
    COMMAND patch GkMa/Loader/Task.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/Task.patch
    COMMAND patch GkMa/OurHeuristic/Types/Tour.cs ${CMAKE_CURRENT_SOURCE_DIR}/patches/Tour.patch
  UPDATE_COMMAND ""
  CONFIGURE_COMMAND
    ${CMAKE_COMMAND} -E make_directory ${GKMA_RUNTIME_DIR}
    COMMAND cp ${PROJECT_SOURCE_DIR}/patches/MakefileCpp ./MakefileCpp
    COMMAND cp ${PROJECT_SOURCE_DIR}/patches/MakefileCs ./MakefileCs
    COMMAND cp ${PROJECT_SOURCE_DIR}/patches/linux_compat.h ./linux_compat.h
    BUILD_COMMAND
    COMMAND $(MAKE) -f MakefileCs BUILD_PATH=${GKMA_RUNTIME_DIR}
    COMMAND $(MAKE) -f MakefileCpp BUILD_PATH=${GKMA_RUNTIME_DIR}
    INSTALL_COMMAND
    COMMAND ${CMAKE_COMMAND} -E create_symlink /usr/lib/libmono-native.so ${GKMA_RUNTIME_DIR}/System.Native
)

# Download GTSP test instances.
include(ExternalProject)
ExternalProject_Add(
  gtsp_instances
  URL http://www.cs.nott.ac.uk/~dxk/gtsplib/InstancesBinary.zip
  URL https://polybox.ethz.ch/index.php/s/51iqurpOOQ5cVaJ/download
  DOWNLOAD_NAME InstancesBinary.zip
  URL_MD5 255831bd47de71df8419a54741f0a6be
  UPDATE_COMMAND ""
  CONFIGURE_COMMAND ""
  BUILD_COMMAND ""
  INSTALL_COMMAND ""
)

#############
# LIBRARIES #
#############
add_library(${PROJECT_NAME} SHARED
  src/gk_ma.cc
  src/combinatorics.cc
  src/boolean_lattice.cc
)

target_link_libraries(${PROJECT_NAME}
  ${MONO_LIBRARIES}  # 你的库依赖项，根据实际情况替换
  ${ament_index_cpp_LIBRARIES}
  ${rclcpp_LIBRARIES}
  ${rmw_LIBRARIES}
  ${rosidl_typesupport_interface_LIBRARIES}
  ${rcl_interfaces_LIBRARIES}
)

# 添加rclcpp的头文件路径到你的库
target_include_directories(${PROJECT_NAME}
  PUBLIC
    include
    ${rclcpp_INCLUDE_DIRS}
    ${rmw_INCLUDE_DIRS}
    ${rosidl_typesupport_interface_INCLUDE_DIRS}
    ${rcl_interfaces_INCLUDE_DIRS}
    ${ament_index_cpp_INCLUDE_DIRS}  
    ${MONO_INCLUDE_DIRS}
)

#########
# TESTS #
#########
ament_add_gtest(test_combinatorics test/combinatorics-test.cpp)
target_link_libraries(test_combinatorics ${PROJECT_NAME}) 
ament_add_gtest(test_gk_ma test/gk_ma-test.cpp)
target_link_libraries(test_gk_ma ${PROJECT_NAME} )

##########
# EXPORT #
##########
#安装库文件
install(TARGETS ${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

# Mono's managed runtime imports the library using the name
# "System.Native". Install both names into the normal package library path.
install(CODE "
  file(MAKE_DIRECTORY \"${CMAKE_INSTALL_PREFIX}/lib\")

  file(REMOVE
    \"${CMAKE_INSTALL_PREFIX}/lib/System.Native\"
    \"${CMAKE_INSTALL_PREFIX}/lib/libSystem.Native.so\"
  )

  file(CREATE_LINK
    \"${MONO_NATIVE_LIBRARY}\"
    \"${CMAKE_INSTALL_PREFIX}/lib/System.Native\"
    SYMBOLIC
  )

  file(CREATE_LINK
    \"${MONO_NATIVE_LIBRARY}\"
    \"${CMAKE_INSTALL_PREFIX}/lib/libSystem.Native.so\"
    SYMBOLIC
  )
")

#安装头文件
#ament_export_include_directories(${CMAKE_INSTALL_PREFIX})
install(DIRECTORY include/${PROJECT_NAME}/
        DESTINATION include/${PROJECT_NAME}
        FILES_MATCHING PATTERN "*.h"
        )
#导出include
#ament_export_dependencies(${PROJECT_NAME})
#ament_export_targets(${PROJECT_NAME})
ament_export_libraries(${PROJECT_NAME})
ament_export_include_directories(include)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

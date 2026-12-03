cmake_minimum_required(VERSION 3.20)
project(CLUSP_Paper_Native LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_EXTENSIONS ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -g -DNDEBUG")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
add_compile_definitions(HAVE_SQLITE3 HAVE_STDINT_H NS3_ASSERT_ENABLE NS3_BUILD_PROFILE_DEBUG NS3_LOG_ENABLE)
add_compile_definitions(PROJECT_SOURCE_PATH="E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37")
include_directories("E:/Learning/CLUSP_Paper_20261031/dependencies/include" "C:/CLUSP/runtime/msys64/mingw64/include")
add_library(native_libns3_37_antenna_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_antenna_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-antenna-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-antenna-default.dll")
add_library(native_libns3_37_applications_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_applications_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-applications-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-applications-default.dll")
add_library(native_libns3_37_bridge_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_bridge_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-bridge-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-bridge-default.dll")
add_library(native_libns3_37_core_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_core_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-core-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-core-default.dll")
add_library(native_libns3_37_flow_monitor_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_flow_monitor_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-flow-monitor-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-flow-monitor-default.dll")
add_library(native_libns3_37_internet_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_internet_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-internet-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-internet-default.dll")
add_library(native_libns3_37_mobility_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_mobility_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-mobility-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-mobility-default.dll")
add_library(native_libns3_37_network_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_network_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-network-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-network-default.dll")
add_library(native_libns3_37_point_to_point_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_point_to_point_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-point-to-point-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-point-to-point-default.dll")
add_library(native_libns3_37_propagation_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_propagation_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-propagation-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-propagation-default.dll")
add_library(native_libns3_37_spectrum_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_spectrum_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-spectrum-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-spectrum-default.dll")
add_library(native_libns3_37_stats_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_stats_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-stats-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-stats-default.dll")
add_library(native_libns3_37_traffic_control_default_dll SHARED IMPORTED)
set_target_properties(native_libns3_37_traffic_control_default_dll PROPERTIES IMPORTED_IMPLIB "E:/Learning/CLUSP_Paper_20261031/dependencies/imports/libns3.37-traffic-control-default.dll.a" IMPORTED_LOCATION "E:/Learning/CLUSP_Paper_20261029/frozen/lib/libns3.37-traffic-control-default.dll")
add_library(UTCProject SHARED
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/uav-common.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/uav-access.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/uav-flow.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/uav-execution.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/uav-traffic.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/uav-lifecycle.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/uav-reliability.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/reliable-business.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/simulation-runtime.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/resource-scheduler.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/center-scheduling.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/center-security.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/center-traffic.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/center-lifecycle.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/buffer-config.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/unified-frame.cc"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/flow-key-crypto.cc"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/repetition-coding.cc"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/crc-check.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/dynamic-power.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/link-prediction.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/dqn-scheduler.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/ai-interference-detector.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/model/simulation-metrics.cpp"
  "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/helper/UTCProject-helper.cc"
)
set_target_properties(UTCProject PROPERTIES OUTPUT_NAME "ns3.37-UTCProject-default" PREFIX "lib")
target_compile_options(UTCProject PRIVATE -Wall -fno-semantic-interposition)
target_link_libraries(UTCProject PRIVATE native_libns3_37_antenna_default_dll native_libns3_37_applications_default_dll native_libns3_37_bridge_default_dll native_libns3_37_core_default_dll native_libns3_37_flow_monitor_default_dll native_libns3_37_internet_default_dll native_libns3_37_mobility_default_dll native_libns3_37_network_default_dll native_libns3_37_point_to_point_default_dll native_libns3_37_propagation_default_dll native_libns3_37_spectrum_default_dll native_libns3_37_stats_default_dll native_libns3_37_traffic_control_default_dll "C:/CLUSP/runtime/msys64/mingw64/lib/libcrypto.dll.a" "C:/CLUSP/runtime/msys64/mingw64/lib/libsqlite3.dll.a" wsock32 ws2_32)
add_executable(utc-sim "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/scratch/utc-sim.cc")
target_compile_options(utc-sim PRIVATE -Wall -fno-semantic-interposition)
target_link_libraries(utc-sim PRIVATE UTCProject native_libns3_37_antenna_default_dll native_libns3_37_applications_default_dll native_libns3_37_bridge_default_dll native_libns3_37_core_default_dll native_libns3_37_flow_monitor_default_dll native_libns3_37_internet_default_dll native_libns3_37_mobility_default_dll native_libns3_37_network_default_dll native_libns3_37_point_to_point_default_dll native_libns3_37_propagation_default_dll native_libns3_37_spectrum_default_dll native_libns3_37_stats_default_dll native_libns3_37_traffic_control_default_dll "C:/CLUSP/runtime/msys64/mingw64/lib/libcrypto.dll.a" wsock32 ws2_32)
add_executable(reliability-domain-test "E:/Learning/CLUSP_Paper_20261031/source/full/ns-3.37/contrib/UTCProject/test/reliable-business-test.cc")
target_compile_options(reliability-domain-test PRIVATE -Wall -Wextra -Werror)
target_link_libraries(reliability-domain-test PRIVATE UTCProject "C:/CLUSP/runtime/msys64/mingw64/lib/libcrypto.dll.a")

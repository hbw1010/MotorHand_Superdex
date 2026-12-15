cmake_minimum_required(VERSION 3.22)
project(motorhand_wuji_control LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(NLopt CONFIG REQUIRED)
find_package(pinocchio CONFIG REQUIRED)
find_package(tinyxml2 CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(Threads REQUIRED)
find_package(Python COMPONENTS Interpreter REQUIRED)

get_filename_component(CONTROL_ROOT "${CMAKE_CURRENT_SOURCE_DIR}" ABSOLUTE)
get_filename_component(TELEOP_ROOT "${CONTROL_ROOT}/.." ABSOLUTE)
get_filename_component(SUPERDEX_ROOT "${TELEOP_ROOT}/.." ABSOLUTE)

execute_process(COMMAND "${Python_EXECUTABLE}" -c "import pathlib,mujoco; print(pathlib.Path(mujoco.__file__).parent)"
                OUTPUT_VARIABLE MUJOCO_ROOT OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
find_library(MUJOCO_LIBRARY NAMES mujoco libmujoco.so.4.0.0 PATHS "${MUJOCO_ROOT}" NO_DEFAULT_PATH REQUIRED)

# 构建 Sharpa WaveSE (22-DOF) 原生控制程序与回归单测（共用 common/ 控制核与 12/16-DOF 手套驱动）
option(MOTORHAND_SHARPA_HARDWARE "启用Sharpa官方SDK；关闭后仍可构建纯仿真" ON)
set(SHARPA_SDK_ROOT "${TELEOP_ROOT}/.cache/hardware-sdk/sharpa/5.0.11" CACHE PATH "Sharpa SDK 5.0.11")

add_library(sharpa_control_core STATIC
  "${CONTROL_ROOT}/hands/sharpa/adaptive_retarget.cpp"
  "${CONTROL_ROOT}/common/driver_impedance.cpp"
  "${CONTROL_ROOT}/common/force_jacobian.cpp"
  "${CONTROL_ROOT}/common/glove_output.cpp"
  "${CONTROL_ROOT}/common/inverse_retarget.cpp"
  "${CONTROL_ROOT}/common/inverse_worker.cpp"
  "${CONTROL_ROOT}/common/jacobian_worker.cpp"
  "${CONTROL_ROOT}/common/session.cpp"
  "${CONTROL_ROOT}/ve33_model.cpp"
  "${CONTROL_ROOT}/playback_control.cpp"
  "${CONTROL_ROOT}/encos_driver.cpp"
  "${CONTROL_ROOT}/simulation/fake_glove.cpp"
  "${CONTROL_ROOT}/simulation/sharpa_device.cpp"
  "${CONTROL_ROOT}/hands/sharpa/model.cpp"
  "${CONTROL_ROOT}/hands/sharpa/device.cpp"
  "${CONTROL_ROOT}/hands/sharpa/identity.cpp"
  "${CONTROL_ROOT}/hands/sharpa/transport.cpp"
  "${CONTROL_ROOT}/hands/sharpa/feedback.cpp")

target_include_directories(sharpa_control_core PUBLIC
  "${CONTROL_ROOT}"
  "${CONTROL_ROOT}/hands/sharpa"
  "${MUJOCO_ROOT}/include"
  "${SUPERDEX_ROOT}/hardware/encos_g4_gateway_12dof/vendor/include"
  "${SUPERDEX_ROOT}/hardware/encos_g4_gateway_16dof/vendor/include")

target_link_libraries(sharpa_control_core PUBLIC
  Eigen3::Eigen
  NLopt::nlopt
  pinocchio::pinocchio_default
  pinocchio::pinocchio_parsers
  tinyxml2::tinyxml2
  yaml-cpp::yaml-cpp
  nlohmann_json::nlohmann_json
  Threads::Threads
  "${MUJOCO_LIBRARY}")

if(MOTORHAND_SHARPA_HARDWARE)
  if(NOT EXISTS "${SHARPA_SDK_ROOT}/include/SharpaWaveSDK.h" OR NOT EXISTS "${SHARPA_SDK_ROOT}/lib/libsharpa-wave-sdk.so")
    message(FATAL_ERROR "缺少Sharpa SDK 5.0.11；执行sharpa_teleop/tools/install_sharpa_sdk.py，或用-DMOTORHAND_SHARPA_HARDWARE=OFF构建纯仿真")
  endif()
  target_compile_definitions(sharpa_control_core PRIVATE MOTORHAND_WITH_SHARPA_SDK=1)
  target_include_directories(sharpa_control_core PRIVATE "${SHARPA_SDK_ROOT}/include")
  target_link_libraries(sharpa_control_core PUBLIC "${SHARPA_SDK_ROOT}/lib/libsharpa-wave-sdk.so")
endif()

set(SHARPA_RPATH "${MUJOCO_ROOT};${SHARPA_SDK_ROOT}/lib;${TELEOP_ROOT}/.pixi/envs/default/lib")
add_executable(motorhand_sharpa "${CONTROL_ROOT}/hands/sharpa/main.cpp")
target_compile_definitions(motorhand_sharpa PRIVATE MOTORHAND_PROJECT_ROOT="${TELEOP_ROOT}")
target_link_libraries(motorhand_sharpa PRIVATE sharpa_control_core)
set_target_properties(motorhand_sharpa PROPERTIES BUILD_RPATH "${SHARPA_RPATH}" INSTALL_RPATH "${SHARPA_RPATH}")

add_executable(sharpa_retarget_probe "${CONTROL_ROOT}/hands/sharpa/retarget_probe.cpp")
target_compile_definitions(sharpa_retarget_probe PRIVATE MOTORHAND_PROJECT_ROOT="${TELEOP_ROOT}")
target_link_libraries(sharpa_retarget_probe PRIVATE sharpa_control_core)
set_target_properties(sharpa_retarget_probe PROPERTIES BUILD_RPATH "${SHARPA_RPATH}" INSTALL_RPATH "${SHARPA_RPATH}")

# 并列构建 WujiHand2 (20-DOF) 原生控制程序与回归单测（共用 common/ 控制核与 12/16-DOF 手套驱动）
option(MOTORHAND_WUJI_HARDWARE "启用WujiHand2官方C SDK" ON)
set(WUJI_SDK_ROOT "${TELEOP_ROOT}/.cache/hardware-sdk/wuji/2026.8.31" CACHE PATH "Wuji C SDK 2026.8.31")

add_library(wuji_control_core STATIC
  "${CONTROL_ROOT}/common/driver_impedance.cpp"
  "${CONTROL_ROOT}/common/force_jacobian.cpp"
  "${CONTROL_ROOT}/common/glove_output.cpp"
  "${CONTROL_ROOT}/common/inverse_retarget.cpp"
  "${CONTROL_ROOT}/common/inverse_worker.cpp"
  "${CONTROL_ROOT}/common/jacobian_worker.cpp"
  "${CONTROL_ROOT}/common/session.cpp"
  "${CONTROL_ROOT}/ve33_model.cpp"
  "${CONTROL_ROOT}/playback_control.cpp"
  "${CONTROL_ROOT}/encos_driver.cpp"
  "${CONTROL_ROOT}/simulation/fake_glove.cpp"
  "${CONTROL_ROOT}/simulation/wuji_device.cpp"
  "${CONTROL_ROOT}/hands/wuji/wuji_retarget.cpp"
  "${CONTROL_ROOT}/hands/wuji/wuji_device.cpp"
  "${CONTROL_ROOT}/hands/wuji/wuji_identity.cpp"
  "${CONTROL_ROOT}/hands/wuji/feedback.cpp"
  "${CONTROL_ROOT}/hands/wuji/transport/real_hand.cpp"
  "${CONTROL_ROOT}/hands/wuji/transport/sdk_transport.cpp")

target_include_directories(wuji_control_core PUBLIC
  "${CONTROL_ROOT}"
  "${CONTROL_ROOT}/hands/wuji/transport"
  "${MUJOCO_ROOT}/include"
  "${SUPERDEX_ROOT}/hardware/encos_g4_gateway_12dof/vendor/include"
  "${SUPERDEX_ROOT}/hardware/encos_g4_gateway_16dof/vendor/include")

target_link_libraries(wuji_control_core PUBLIC
  Eigen3::Eigen
  NLopt::nlopt
  pinocchio::pinocchio_default
  pinocchio::pinocchio_parsers
  tinyxml2::tinyxml2
  yaml-cpp::yaml-cpp
  nlohmann_json::nlohmann_json
  Threads::Threads
  "${MUJOCO_LIBRARY}")

set(WUJI_RPATH "${MUJOCO_ROOT};${WUJI_SDK_ROOT}/lib;${TELEOP_ROOT}/.pixi/envs/default/lib")
if(MOTORHAND_WUJI_HARDWARE)
  if(NOT EXISTS "${WUJI_SDK_ROOT}/include/wuji_sdk.h" OR NOT EXISTS "${WUJI_SDK_ROOT}/lib/libwuji_sdk_c.so")
    message(FATAL_ERROR "缺少 WujiHand2 C SDK 2026.8.31: ${WUJI_SDK_ROOT}")
  endif()
  find_library(WUJI_UDEV_LIBRARY NAMES udev libudev.so.1
    PATHS "/lib/${CMAKE_HOST_SYSTEM_PROCESSOR}-linux-gnu" "/usr/lib/${CMAKE_HOST_SYSTEM_PROCESSOR}-linux-gnu"
    NO_CMAKE_FIND_ROOT_PATH REQUIRED)
  target_include_directories(wuji_control_core PRIVATE "${WUJI_SDK_ROOT}/include")
  target_link_libraries(wuji_control_core PUBLIC "${WUJI_SDK_ROOT}/lib/libwuji_sdk_c.so" "${WUJI_UDEV_LIBRARY}")
endif()

add_executable(motorhand_wuji "${CONTROL_ROOT}/hands/wuji/main.cpp")
target_compile_definitions(motorhand_wuji PRIVATE MOTORHAND_PROJECT_ROOT="${TELEOP_ROOT}")
target_link_libraries(motorhand_wuji PRIVATE wuji_control_core)
set_target_properties(motorhand_wuji PROPERTIES BUILD_RPATH "${WUJI_RPATH}" INSTALL_RPATH "${WUJI_RPATH}")

add_executable(wuji_retarget_probe "${CONTROL_ROOT}/hands/wuji/retarget_probe.cpp")
target_compile_definitions(wuji_retarget_probe PRIVATE MOTORHAND_PROJECT_ROOT="${TELEOP_ROOT}")
target_link_libraries(wuji_retarget_probe PRIVATE wuji_control_core)
set_target_properties(wuji_retarget_probe PROPERTIES BUILD_RPATH "${WUJI_RPATH}" INSTALL_RPATH "${WUJI_RPATH}")

enable_testing()
foreach(pair IN ITEMS "model" "device" "feedback" "simulation" "entry" "motion" "inverse" "16dof")
  add_executable(sharpa_${pair}_native_test "${TELEOP_ROOT}/tests/test_sharpa_${pair}_native.cpp")
  target_link_libraries(sharpa_${pair}_native_test PRIVATE sharpa_control_core)
  target_compile_options(sharpa_${pair}_native_test PRIVATE -UNDEBUG)
  target_include_directories(sharpa_${pair}_native_test PRIVATE "${CONTROL_ROOT}" "${CONTROL_ROOT}/hands/sharpa")
  set_target_properties(sharpa_${pair}_native_test PROPERTIES BUILD_RPATH "${SHARPA_RPATH}")
  add_test(NAME sharpa_${pair}_native_test COMMAND sharpa_${pair}_native_test)
  set_tests_properties(sharpa_${pair}_native_test PROPERTIES WORKING_DIRECTORY "${TELEOP_ROOT}" TIMEOUT 60)
endforeach()
set_tests_properties(sharpa_inverse_native_test PROPERTIES WORKING_DIRECTORY "${SUPERDEX_ROOT}")

add_executable(wuji_16dof_native_test "${TELEOP_ROOT}/tests/test_wuji_16dof_native.cpp")
target_link_libraries(wuji_16dof_native_test PRIVATE wuji_control_core)
target_compile_options(wuji_16dof_native_test PRIVATE -UNDEBUG)
target_include_directories(wuji_16dof_native_test PRIVATE "${CONTROL_ROOT}")
set_target_properties(wuji_16dof_native_test PROPERTIES BUILD_RPATH "${WUJI_RPATH}")
add_test(NAME wuji_16dof_native_test COMMAND wuji_16dof_native_test)
set_tests_properties(wuji_16dof_native_test PROPERTIES WORKING_DIRECTORY "${TELEOP_ROOT}" TIMEOUT 60)

add_executable(encos_16dof_protocol_test
  "${TELEOP_ROOT}/tests/test_encos_16dof_protocol.cpp"
  "${CONTROL_ROOT}/encos_driver.cpp")
target_compile_definitions(encos_16dof_protocol_test PRIVATE MOTORHAND_ENCOS_OFFLINE_TEST)
target_compile_options(encos_16dof_protocol_test PRIVATE -UNDEBUG)
target_include_directories(encos_16dof_protocol_test PRIVATE
  "${CONTROL_ROOT}"
  "${SUPERDEX_ROOT}/hardware/encos_g4_gateway_12dof/vendor/include"
  "${SUPERDEX_ROOT}/hardware/encos_g4_gateway_16dof/vendor/include")
target_link_libraries(encos_16dof_protocol_test PRIVATE nlohmann_json::nlohmann_json Threads::Threads util)
add_test(NAME encos_16dof_protocol_test COMMAND encos_16dof_protocol_test)
set_tests_properties(encos_16dof_protocol_test PROPERTIES WORKING_DIRECTORY "${TELEOP_ROOT}" TIMEOUT 30)

add_executable(policy_handover_native_test "${TELEOP_ROOT}/tests/test_policy_handover_native.cpp")
target_link_libraries(policy_handover_native_test PRIVATE sharpa_control_core)
target_compile_options(policy_handover_native_test PRIVATE -UNDEBUG)
add_test(NAME policy_handover_native_test COMMAND policy_handover_native_test)

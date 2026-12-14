cmake_minimum_required(VERSION 3.22)

project(icm20948_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()

add_executable(icm20948_tests
    imu_driver_test.cc
    ../User/icm20948.cc
)

target_include_directories(icm20948_tests PRIVATE
    ../User
)

add_test(NAME icm20948_tests COMMAND icm20948_tests)

add_executable(motor_control_tests
    motor_control_test.cc
)

target_include_directories(motor_control_tests PRIVATE
    ../User
)

add_test(NAME motor_control_tests COMMAND motor_control_tests)

add_executable(oled_format_tests
    oled_format_test.cc
)

target_include_directories(oled_format_tests PRIVATE
    ../User
)

add_test(NAME oled_format_tests COMMAND oled_format_tests)

add_executable(mpu6050_tests
    mpu6050_driver_test.cc
    ../User/mpu6050.cc
)

target_include_directories(mpu6050_tests PRIVATE
    ../User
)

add_test(NAME mpu6050_tests COMMAND mpu6050_tests)

add_executable(mecanum_kinematics_tests
    mecanum_kinematics_test.cc
    ../User/mecanum_kinematics.cc
)

target_include_directories(mecanum_kinematics_tests PRIVATE
    ../User
)

add_test(NAME mecanum_kinematics_tests COMMAND mecanum_kinematics_tests)

add_executable(odometry_tests
    odometry_test.cc
    ../User/heading_estimator.cc
    ../User/odometry.cc
)

target_include_directories(odometry_tests PRIVATE
    ../User
)

add_test(NAME odometry_tests COMMAND odometry_tests)

add_executable(serial_protocol_tests
    serial_protocol_test.cc
    ../User/serial_protocol.cc
)

target_include_directories(serial_protocol_tests PRIVATE
    ../User
)

add_test(NAME serial_protocol_tests COMMAND serial_protocol_tests)

add_executable(chassis_safety_tests
    chassis_safety_test.cc
    ../User/chassis_safety.cc
)

target_include_directories(chassis_safety_tests PRIVATE
    ../User
)

add_test(NAME chassis_safety_tests COMMAND chassis_safety_tests)

add_executable(encoder_speed_tests
    encoder_speed_test.cc
)

target_include_directories(encoder_speed_tests PRIVATE
    ../User
)

add_test(NAME encoder_speed_tests COMMAND encoder_speed_tests)

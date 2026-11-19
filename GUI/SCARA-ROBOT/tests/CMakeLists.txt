cmake_minimum_required(VERSION 3.19)
project(ServoSyncTests LANGUAGES CXX)
find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets SerialPort Test
             3DCore 3DRender 3DInput 3DExtras)
qt_standard_project_setup()
set(APP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")
set(CMAKE_AUTOUIC_SEARCH_PATHS "${APP_DIR}")
qt_add_executable(servo_sync_test servo_sync_test.cpp
    "${APP_DIR}/mainwindow.cpp" "${APP_DIR}/mainwindow.h"
    "${APP_DIR}/mainwindow.ui" "${APP_DIR}/robotclient.cpp"
    "${APP_DIR}/robotclient.h" "${APP_DIR}/scaraview.cpp"
    "${APP_DIR}/scaraview.h" "${APP_DIR}/Resources.qrc")
target_include_directories(servo_sync_test PRIVATE "${APP_DIR}")
target_link_libraries(servo_sync_test PRIVATE Qt6::Core Qt6::Widgets
    Qt6::SerialPort Qt6::Test Qt6::3DCore Qt6::3DRender Qt6::3DInput
    Qt6::3DExtras util)
enable_testing()
add_test(NAME servo_sync COMMAND servo_sync_test)
set_tests_properties(servo_sync PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")

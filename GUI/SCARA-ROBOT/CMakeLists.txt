cmake_minimum_required(VERSION 3.19)
project(SCARA-ROBOT LANGUAGES CXX)

find_package(Qt6 6.5 REQUIRED COMPONENTS Core Widgets SerialPort 3DCore 3DRender 3DInput 3DExtras)

qt_standard_project_setup()

qt_add_executable(SCARA-ROBOT
    WIN32 MACOSX_BUNDLE
    main.cpp
    mainwindow.cpp
    mainwindow.h
    mainwindow.ui



    scara_kin.h
    robotclient.h
    robotclient.cpp
    scaraview.h
    scaraview.cpp
    Resources.qrc
    dialog.h dialog.cpp dialog.ui
)
qt_add_resources(SCARA-ROBOT "new"
    PREFIX "/prefix1"
    FILES Logo-HCMUTE.png power-button.png power-on.png down.png up.png left.png right.png right-down.png right-up.png left-down.png left-up.png exchange.png
    FILES ON.png OFF.png unlock.png user.png SCARAROBOT.jpeg home.png logout.png robotic-arm.png monitor.png settings.png start.png stop.png emergency-button.png reset.png
)
target_link_libraries(SCARA-ROBOT
    PRIVATE
        Qt::Core
        Qt::Widgets
        Qt::SerialPort
        Qt::3DCore
        Qt::3DRender
        Qt::3DInput
        Qt::3DExtras
)
target_link_libraries(SCARA-ROBOT
    PRIVATE
        Qt::Core
        Qt::Widgets
)

target_include_directories(SCARA-ROBOT PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

install(TARGETS SCARA-ROBOT
    BUNDLE  DESTINATION .
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
)

qt_generate_deploy_app_script(
    TARGET SCARA-ROBOT
    OUTPUT_SCRIPT deploy_script
    NO_UNSUPPORTED_PLATFORM_ERROR
)
install(SCRIPT ${deploy_script})

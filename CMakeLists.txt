cmake_minimum_required(VERSION 3.22)
project(RoadsideStation VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets Network)
# Optional: embedded RSU management web portal (install qt6-webengine-dev on Ubuntu).
find_package(Qt6 QUIET COMPONENTS WebEngineWidgets)
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio)

set_source_files_properties(Camera/python/inference_server.py PROPERTIES HEADER_FILE_ONLY TRUE)

add_executable(RoadsideStation
    LiDARPerception/src/main.cpp
    App/RoadsideMainWindow.cpp
    App/RoadsideMainWindow.h
    App/CameraAddress.h
    App/LidarDeviceDialog.h
    App/MmWaveDeviceDialog.h
    App/RsuDeviceDialog.h
    App/MmWaveOverviewWidget.h
    App/MmWaveOverviewWidget.cpp
    App/LidarInventory.h
    LiDARPerception/src/FairyMonitorWindow.cpp
    LiDARPerception/include/FairyMonitorWindow.h
    LiDARPerception/include/FairyProtocol.h
    LiDARPerception/include/PointCloudAxisHud.h
    LiDARPerception/include/PointCloudView.h
    LiDARPerception/src/PointCloudView.cpp
    LiDARPerception/include/Helios16Protocol.h
    LiDARPerception/include/Helios16Panel.h
    LiDARPerception/src/Helios16Panel.cpp
    Camera/src/CameraWidget.cpp
    Camera/python/inference_server.py
    Camera/include/CameraWidget.h
)
target_compile_definitions(RoadsideStation PRIVATE ROADSIDESTATION_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(RoadsideStation PRIVATE LiDARPerception/include Camera/include App ${OpenCV_INCLUDE_DIRS})
target_link_libraries(RoadsideStation PRIVATE Qt6::Widgets Qt6::Network ${OpenCV_LIBS})
if(TARGET Qt6::WebEngineWidgets)
    target_link_libraries(RoadsideStation PRIVATE Qt6::WebEngineWidgets)
    target_compile_definitions(RoadsideStation PRIVATE ROADSIDESTATION_HAS_WEBENGINE=1)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(test_fairy_protocol LiDARPerception/tests/test_fairy_protocol.cpp)
    target_include_directories(test_fairy_protocol PRIVATE LiDARPerception/include)
    add_test(NAME fairy_protocol COMMAND test_fairy_protocol)

    add_executable(test_helios16_protocol LiDARPerception/tests/test_helios16_protocol.cpp)
    target_include_directories(test_helios16_protocol PRIVATE LiDARPerception/include)
    add_test(NAME helios16_protocol COMMAND test_helios16_protocol)

    add_executable(test_point_cloud_view
        LiDARPerception/tests/test_point_cloud_view.cpp
        LiDARPerception/src/PointCloudView.cpp
    )
    target_include_directories(test_point_cloud_view PRIVATE LiDARPerception/include)
    target_link_libraries(test_point_cloud_view PRIVATE Qt6::Widgets)
    add_test(NAME point_cloud_view COMMAND test_point_cloud_view)

    add_executable(test_lidar_inventory App/tests/test_lidar_inventory.cpp)
    target_include_directories(test_lidar_inventory PRIVATE App)
    target_link_libraries(test_lidar_inventory PRIVATE Qt6::Core)
    add_test(NAME lidar_inventory COMMAND test_lidar_inventory)

    add_executable(test_mr76_device App/tests/test_mr76_device.cpp)
    target_include_directories(test_mr76_device PRIVATE App)
    target_link_libraries(test_mr76_device PRIVATE Qt6::Widgets)
    add_test(NAME mr76_device COMMAND test_mr76_device)

    add_executable(test_camera_address App/tests/test_camera_address.cpp)
    target_include_directories(test_camera_address PRIVATE App)
    target_link_libraries(test_camera_address PRIVATE Qt6::Core)
    add_test(NAME camera_address COMMAND test_camera_address)
endif()

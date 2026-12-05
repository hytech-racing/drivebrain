cmake_minimum_required(VERSION 3.10)

find_package(spdlog REQUIRED)
find_package(Boost REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(foxglove-websocket REQUIRED)
find_package(Protobuf REQUIRED CONFIG)
find_package(dbcppp REQUIRED)
find_package(cppzmq REQUIRED)
find_package(OusterSDK REQUIRED)
find_package(aravis REQUIRED)
find_package(foxglove-schemas-protobuf REQUIRED)
find_package(OpenCV REQUIRED CONFIG)
find_package(zstd REQUIRED CONFIG)
if(CMAKE_CROSSCOMPILING)
    find_package(GStreamerCross MODULE REQUIRED)
else()
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(GSTREAMER REQUIRED IMPORTED_TARGET gstreamer-app-1.0)
endif()


set(DRIVEBRAIN_COMMS_SRCS
    src/CANComms.cpp
    src/VNComms.cpp
    src/ETHSendComms.cpp
    src/OMSComms.cpp
    src/OusterComms.cpp
    src/BlackflyComms.cpp
    src/ImageCompression.cpp
    src/OusterCompression.cpp
)

if(HOOTL)
    find_package(cppzmq REQUIRED)
    list(APPEND DRIVEBRAIN_COMMS_SRCS
        src/SimComms.cpp
    )
else()
    find_package(phoenix6 MODULE REQUIRED)
    list(APPEND DRIVEBRAIN_COMMS_SRCS
        src/KrakenComms.cpp
    )
endif()

add_library(drivebrain_comms ${DRIVEBRAIN_COMMS_SRCS})

if(NOT HOOTL)
    target_sources(drivebrain_comms PRIVATE src/Detector.cpp)
    target_link_libraries(drivebrain_comms PUBLIC TensorRT)
    target_compile_definitions(drivebrain_comms PUBLIC JETSON_ENABLED)
endif()

target_include_directories(drivebrain_comms PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")

target_link_libraries(drivebrain_comms PUBLIC 
    drivebrain_core
    spdlog::spdlog
    nlohmann_json::nlohmann_json
    boost::boost
    foxglove-websocket::foxglove-websocket 
    foxglove-schemas-protobuf::foxglove-schemas-protobuf
    protobuf::libprotobuf
    ht_proto::hytech_msgs_cpp_lib
    libvncxx
    dbcppp::dbcppp
    OusterSDK::ouster_sensor
    foxglove-schemas-protobuf::foxglove-schemas-protobuf
    aravis::aravis
    opencv_core
    opencv_imgproc
    opencv_imgcodecs
    PkgConfig::GSTREAMER
    zstd::libzstd_static
)

if(NOT HOOTL)
    target_link_libraries(drivebrain_comms PUBLIC TensorRT)
endif()

if(HOOTL)
    target_link_libraries(drivebrain_comms
        PUBLIC
            cppzmq
    )
else()
    target_link_libraries(drivebrain_comms
        PUBLIC
            phoenix6
    )
endif()

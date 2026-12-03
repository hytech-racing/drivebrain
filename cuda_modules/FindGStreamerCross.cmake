set(JETSON_SYSROOT $ENV{JETSON_SYSROOT})
if(NOT JETSON_SYSROOT)
    message(FATAL_ERROR "JETSON_SYSROOT not set - build inside the drivebrain Docker container")
endif()

# Extracted from Ubuntu ports arm64 .debs in Dockerfile so x86_64 hosts don't pull host pkg-config paths
set(GST_SYSROOT_LIB_DIR ${JETSON_SYSROOT}/usr/lib/aarch64-linux-gnu)

find_path(GST_INCLUDE_DIR gst/gst.h
    PATHS ${JETSON_SYSROOT}/usr/include/gstreamer-1.0
    NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
find_library(GST_LIBRARY gstreamer-1.0
    PATHS ${GST_SYSROOT_LIB_DIR}
    NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
find_library(GST_BASE_LIBRARY gstbase-1.0
    PATHS ${GST_SYSROOT_LIB_DIR}
    NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)
find_library(GST_APP_LIBRARY gstapp-1.0
    PATHS ${GST_SYSROOT_LIB_DIR}
    NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(GStreamerCross
    REQUIRED_VARS GST_INCLUDE_DIR GST_LIBRARY GST_BASE_LIBRARY GST_APP_LIBRARY)

if(GStreamerCross_FOUND AND NOT TARGET PkgConfig::GSTREAMER)
    add_library(PkgConfig::GSTREAMER INTERFACE IMPORTED)
    target_include_directories(PkgConfig::GSTREAMER SYSTEM INTERFACE ${GST_INCLUDE_DIR})
    target_link_libraries(PkgConfig::GSTREAMER INTERFACE ${GST_APP_LIBRARY} ${GST_BASE_LIBRARY} ${GST_LIBRARY})
    target_link_options(PkgConfig::GSTREAMER INTERFACE
        -Wl,-rpath-link,${GST_SYSROOT_LIB_DIR}
        -Wl,-rpath-link,${JETSON_SYSROOT}/lib/aarch64-linux-gnu)
endif()


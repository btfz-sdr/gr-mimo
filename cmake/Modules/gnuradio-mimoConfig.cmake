find_package(PkgConfig)

PKG_CHECK_MODULES(PC_GR_MIMO gnuradio-mimo)

FIND_PATH(
    GR_MIMO_INCLUDE_DIRS
    NAMES gnuradio/mimo/api.h
    HINTS $ENV{MIMO_DIR}/include
        ${PC_MIMO_INCLUDEDIR}
    PATHS ${CMAKE_INSTALL_PREFIX}/include
          /usr/local/include
          /usr/include
)

FIND_LIBRARY(
    GR_MIMO_LIBRARIES
    NAMES gnuradio-mimo
    HINTS $ENV{MIMO_DIR}/lib
        ${PC_MIMO_LIBDIR}
    PATHS ${CMAKE_INSTALL_PREFIX}/lib
          ${CMAKE_INSTALL_PREFIX}/lib64
          /usr/local/lib
          /usr/local/lib64
          /usr/lib
          /usr/lib64
          )

include("${CMAKE_CURRENT_LIST_DIR}/gnuradio-mimoTarget.cmake")

INCLUDE(FindPackageHandleStandardArgs)
FIND_PACKAGE_HANDLE_STANDARD_ARGS(GR_MIMO DEFAULT_MSG GR_MIMO_LIBRARIES GR_MIMO_INCLUDE_DIRS)
MARK_AS_ADVANCED(GR_MIMO_LIBRARIES GR_MIMO_INCLUDE_DIRS)

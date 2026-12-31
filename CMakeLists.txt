message(
    STATUS "CMake version: "
           ${CMAKE_VERSION})

cmake_minimum_required(
    VERSION 3.10 # include_guard command was introduced
    # VERSION 3.11 for VS 2017 generator, 3.14 for VS 2019, 3.21 for VS 2022
    FATAL_ERROR)

# ############################# Project generate options ###########################################################

if(EXISTS
   "${CMAKE_BINARY_DIR}/CMakeCache.txt"
   AND NOT
       ESMINI_INSTALL_PREFIX_INITIALIZED)
    message(
        WARNING "Install prefix marker missing (typically from a pre-v3.14.0 build). "
                "Resetting the prefix to ${CMAKE_CURRENT_SOURCE_DIR}. "
                "To use a different prefix, set CMAKE_INSTALL_PREFIX again.")
    set(CMAKE_INSTALL_PREFIX
        "${CMAKE_CURRENT_SOURCE_DIR}"
        CACHE PATH
              "Install path prefix"
              FORCE)
endif()

project(
    esmini
    DESCRIPTION "esmini"
    LANGUAGES C
              CXX)

if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX
        "${CMAKE_CURRENT_SOURCE_DIR}"
        CACHE PATH
              "Install path prefix"
              FORCE)
endif()
set(ESMINI_INSTALL_PREFIX_INITIALIZED
    TRUE
    CACHE INTERNAL
          "esmini has initialized the install prefix")

set(ENABLE_COLORED_DIAGNOSTICS
    OFF
    CACHE BOOL
          "Enable colorful diagnostic messages from the compiler in console")

set(ENABLE_WARNINGS_AS_ERRORS
    OFF
    CACHE BOOL
          "Make compile warnings be treated as errors")

set(ENABLE_CCACHE
    OFF
    CACHE BOOL
          "Enable CCACHE")

set(ENABLE_COVERAGE
    OFF
    CACHE BOOL
          "Enable code coverage (Will force no optimizations)")

set(ENABLE_SANITIZERS
    OFF
    CACHE BOOL
          "Enable sanitizers (Only valid for Linux and Mac OS)")

set(ENABLE_INCLUDE_WHAT_YOU_USE
    ON
    CACHE BOOL
          "Enable iwyu")

set(DOWNLOAD_EXTERNALS
    ON
    CACHE BOOL
          "Download external packages")

set(PRUNE_EXTERNALS
    OFF
    CACHE BOOL
          "Remove external dependency versions other than the defaults")

set(USE_OSG
    ON
    CACHE BOOL
          "If projects that depend on osg should be compiled.")

set(USE_OSI
    ON
    CACHE BOOL
          "If code that depend on osi should be compiled.")

set(USE_SUMO
    ON
    CACHE BOOL
          "If code that depend on sumo should be compiled.")

set(USE_GTEST
    ON
    CACHE BOOL
          "If unit test suites based on googletest should be compiled.")

set(DYN_PROTOBUF
    OFF
    CACHE BOOL
          "Set for dynamic linking of protobuf library (.so/.dll)")

set(USE_IMPLOT
    ON
    CACHE BOOL
          "If implot for replayer gui or esmini real-time plotting should be compiled.")

set(USE_PROJ
    ON
    CACHE BOOL
          "If PROJ support for geodetic coordinate transformations should be compiled.")

set(BUILD_ODRPLOT
    ON
    CACHE BOOL
          "If odrplot should be compiled.")

set(BUILD_REPLAYER
    ON
    CACHE BOOL
          "If replayer should be compiled.")

set(BUILD_EXAMPLES
    ON
    CACHE BOOL
          "If examples should be compiled.")

set(ESMINI_BUILD_VERSION
    "N/A - client build"
    CACHE STRING
          "Esmini CI Build Version")

set(CMAKE_BUILD_TYPE
    "Release"
    CACHE STRING
          "build mode")
set(FMT_INSTALL
    OFF
    CACHE BOOL
          "If FMT should be installed")

# ############################### Setting external dependency lib versions ############################################################
# Available versions can be found in support/cmake/common/version_mapping.cmake

include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/common/version_mapping.cmake)
set_default_dependency_libs_versions()

# ############################### Setting project rules ############################################################

set_property(
    GLOBAL
    PROPERTY USE_FOLDERS
             ON)

include(support/cmake/rule/project_options.cmake)

if(${CMAKE_SYSTEM_NAME}
   MATCHES
   "Linux")
    set(LINUX
        true)
else()
    set(LINUX
        false)
endif()

if(NOT
   (LINUX
    OR APPLE
    OR MINGW
    OR MSVC))
    message(FATAL_ERROR "Unrecognized platform therefore there isn't an installation directory. Stopping the cmake process.")
endif()

# ############################### Loading common packages ############################################################

include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/common/version_mapping.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/common/color.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/common/locations.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/common/definitions.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/common/flags.cmake)

set_tags_from_version()
set_project_internal_paths()
set_project_external_paths()

set_project_os_specific_paths()
set_project_includes()
set_project_library_paths()
set_definitions()
set_special_build_flags()

# ############################### Loading utils packages ##############################################################

include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/utils/get_subdirectories.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/utils/set_folder.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/utils/prune_externals.cmake)

# ############################### Deleting any external package not matching a default tag ############################

if(PRUNE_EXTERNALS)
    prune_external_versions(
        osi
        "${DEFAULT_OSI_VERSION}")
    prune_external_versions(
        implot
        "${DEFAULT_IMPLOT_VERSION}")
    prune_external_versions(
        proj
        "${DEFAULT_PROJ_VERSION}")
    prune_external_versions(
        sumo
        "${DEFAULT_SUMO_VERSION}")
endif()

# ############################### Downloading cloud packages #########################################################
if(DOWNLOAD_EXTERNALS)
    include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/cloud/set_cloud_links.cmake)
    set_cloud_links()

    include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/cloud/download.cmake)

    message(STATUS "Downloading dependencies...")

    download(
        osg
        ${EXTERNALS_OSG_PATH}
        ${EXTERNALS_OSG_OS_SPECIFIC_PATH}
        "*"
        "${OSG_PACKAGE_URL}"
        "${USE_OSG}")

    download(
        osi
        ${EXTERNALS_OSI_PATH}
        ${EXTERNALS_OSI_OS_SPECIFIC_PATH}
        "*"
        "${OSI_PACKAGE_URL}"
        "${USE_OSI}")

    download(
        sumo
        ${EXTERNALS_SUMO_PATH}
        ${EXTERNALS_SUMO_OS_SPECIFIC_PATH}
        "*"
        "${SUMO_PACKAGE_URL}"
        "${USE_SUMO}")

    download(
        implot
        ${EXTERNALS_IMPLOT_PATH}
        ${EXTERNALS_IMPLOT_OS_SPECIFIC_PATH}
        "*"
        "${IMPLOT_PACKAGE_URL}"
        "${USE_IMPLOT}")

    if(USE_PROJ)
        download(
            proj
            ${EXTERNALS_PROJ_PATH}
            ${EXTERNALS_PROJ_OS_SPECIFIC_PATH}
            "*"
            "${PROJ_PACKAGE_URL}"
            "${USE_PROJ}")
    endif()

    download(
        models
        ${RESOURCES_PATH}
        ${MODELS_PATH}
        "models"
        "${MODELS_PACKAGE_URL}"
        TRUE)

    if(NOT
       (APPLE
        OR MINGW))
        download(
            googletest
            ${EXTERNALS_GOOGLETEST_PATH}
            ${EXTERNALS_GOOGLETEST_OS_SPECIFIC_PATH}
            "*"
            "${GTEST_PACKAGE_URL}"
            "${USE_GTEST}")
    endif()
endif()
# ############################### Loading external packages ##########################################################

if(USE_GTEST)
    include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/external/gtest.cmake)
    set_gtest_libs()
endif()

if(USE_OSG)
    include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/external/osg.cmake)
    set_osg_libs()
endif()

if(USE_OSI)
    include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/external/osi.cmake)
    set_osi_libs()
endif()

if(USE_SUMO)
    include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/external/sumo.cmake)
    set_sumo_libs()
endif()

if(USE_IMPLOT)
    include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/external/implot.cmake)
    set_implot_libs()
endif()

if(USE_PROJ)
    include(${CMAKE_CURRENT_SOURCE_DIR}/support/cmake/external/proj.cmake)
    set_proj_libs()
endif()

# ############################### Resolve submodules #################################################################

if(NOT
   EXISTS
   "test/ASAM-OSC-XML-scenarios/.git"
   OR NOT
      EXISTS
      "test/sl-3-1-osc_alks_scenarios/.git"
   OR NOT
      EXISTS
      "test/OSC-NCAP-scenarios/.git"
   OR NOT
      EXISTS
      "externals/fmt/.git")
    execute_process(
        COMMAND git submodule update --init --recursive
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
endif()

# ############################### Add submodules #####################################################################

set(YAML_LIBRARIES
    yaml)
set(FMT_LIBRARIES
    fmt)
set(CMAKE_POSITION_INDEPENDENT_CODE
    ON)
set(FMT_SHARED
    OFF)

if(LINUX)
    set(FMT_LIBRARIES
        ${FMT_LIBRARIES}
        "-lstdc++fs")
endif()

add_subdirectory(externals/fmt)
# target_compile_options( fmt PRIVATE -fPIC)
# ############################### OTHERS #############################################################################

# Add variables to global scope, e.g. when esmini is used as submodule
set(EXTERNALS_PUGIXML_PATH
    ${EXTERNALS_PUGIXML_PATH}
    CACHE INTERNAL
          "")
set(EXTERNALS_EXPR_PATH
    ${EXTERNALS_EXPR_PATH}
    CACHE INTERNAL
          "")
set(EXTERNALS_YAML_PATH
    ${EXTERNALS_YAML_PATH}
    CACHE INTERNAL
          "")
set(EXTERNALS_FMT_PATH
    ${EXTERNALS_FMT_PATH}
    CACHE INTERNAL
          "")

# ############################### Compiling targets ##################################################################

add_subdirectory(EnvironmentSimulator)

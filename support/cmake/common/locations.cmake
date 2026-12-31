include_guard()

# ############################### Setting internal paths ##############################################################

macro(set_project_internal_paths)

    set(CODE_EXAMPLES_BIN_PATH
        code-examples-bin)
    set(ENVIRONMENT_SIMULATOR_PATH
        ${CMAKE_SOURCE_DIR}/EnvironmentSimulator)
    set(RESOURCES_PATH
        ${CMAKE_SOURCE_DIR}/resources)
    set(RUN_PATH
        ${CMAKE_SOURCE_DIR}/run)
    set(SUPPORT_PATH
        ${CMAKE_SOURCE_DIR}/support)
    set(INSTALL_BIN_DIR
        bin)
    # Use the configured absolute path in the runtime library search path.
    set(INSTALL_PATH
        "${CMAKE_INSTALL_PREFIX}/${INSTALL_BIN_DIR}")

    set(APPLICATIONS_PATH
        ${ENVIRONMENT_SIMULATOR_PATH}/Applications)
    set(CODE_EXAMPLES_PATH
        ${ENVIRONMENT_SIMULATOR_PATH}/code-examples)
    set(LIBRARIES_PATH
        ${ENVIRONMENT_SIMULATOR_PATH}/Libraries)
    set(MODULES_PATH
        ${ENVIRONMENT_SIMULATOR_PATH}/Modules)

    set(COMMON_MINI_PATH
        ${MODULES_PATH}/CommonMini)
    set(CONTROLLERS_PATH
        ${MODULES_PATH}/Controllers)
    set(PLAYER_BASE_PATH
        ${MODULES_PATH}/PlayerBase)
    set(ROAD_MANAGER_PATH
        ${MODULES_PATH}/RoadManager)
    set(SCENARIO_ENGINE_PATH
        ${MODULES_PATH}/ScenarioEngine)
    set(VIEWER_BASE_PATH
        ${MODULES_PATH}/ViewerBase)

    set(ESMINI_RM_LIB_PATH
        ${LIBRARIES_PATH}/esminiRMLib)
    set(ESMINI_LIB_PATH
        ${LIBRARIES_PATH}/esminiLib)

    set(REPLAYER_PATH
        ${APPLICATIONS_PATH}/replayer)

endmacro()

# ############################### Setting project external paths ###################################################

macro(set_project_external_paths)

    set(EXTERNALS_PATH
        ${CMAKE_SOURCE_DIR}/externals)
    set(EXTERNALS_DIRENT_PATH
        ${EXTERNALS_PATH}/dirent)
    set(EXTERNALS_EXPR_PATH
        ${EXTERNALS_PATH}/expr)
    set(EXTERNALS_GOOGLETEST_PATH
        ${EXTERNALS_PATH}/googletest/${GTEST_RELEASE_TAG})
    set(EXTERNALS_OSG_PATH
        ${EXTERNALS_PATH}/osg)
    set(EXTERNALS_OSI_PATH
        ${EXTERNALS_PATH}/osi/${OSI_RELEASE_TAG})
    set(EXTERNALS_PROJ_PATH
        ${EXTERNALS_PATH}/proj/${PROJ_RELEASE_TAG})
    set(EXTERNALS_PUGIXML_PATH
        ${EXTERNALS_PATH}/pugixml)
    set(EXTERNALS_SUMO_PATH
        ${EXTERNALS_PATH}/sumo/${SUMO_RELEASE_TAG})
    set(EXTERNALS_IMPLOT_PATH
        ${EXTERNALS_PATH}/implot/${IMPLOT_RELEASE_TAG})
    set(EXTERNALS_YAML_PATH
        ${EXTERNALS_PATH}/yaml)
    set(EXTERNALS_FMT_PATH
        ${EXTERNALS_PATH}/fmt)
    set(MODELS_PATH
        ${RESOURCES_PATH}/models)

endmacro()

# ############################### Setting OS specific paths ########################################################

macro(set_project_os_specific_paths)

    if(APPLE)
        set(EXTERNALS_OSG_OS_SPECIFIC_PATH
            ${EXTERNALS_OSG_PATH}/mac)
        set(EXTERNALS_OSI_OS_SPECIFIC_PATH
            ${EXTERNALS_OSI_PATH}/mac)
        set(EXTERNALS_PROJ_OS_SPECIFIC_PATH
            ${EXTERNALS_PROJ_PATH}/mac)
        set(EXTERNALS_SUMO_OS_SPECIFIC_PATH
            ${EXTERNALS_SUMO_PATH}/mac)
        set(EXTERNALS_GOOGLETEST_OS_SPECIFIC_PATH
            ${EXTERNALS_GOOGLETEST_PATH}/mac)
        set(EXTERNALS_IMPLOT_OS_SPECIFIC_PATH
            ${EXTERNALS_IMPLOT_PATH}/mac)
        set(TIME_LIB
            "")
    elseif(LINUX)
        set(EXTERNALS_OSG_OS_SPECIFIC_PATH
            ${EXTERNALS_OSG_PATH}/linux)
        set(EXTERNALS_OSI_OS_SPECIFIC_PATH
            ${EXTERNALS_OSI_PATH}/linux)
        set(EXTERNALS_PROJ_OS_SPECIFIC_PATH
            ${EXTERNALS_PROJ_PATH}/linux)
        set(EXTERNALS_SUMO_OS_SPECIFIC_PATH
            ${EXTERNALS_SUMO_PATH}/linux)
        set(EXTERNALS_GOOGLETEST_OS_SPECIFIC_PATH
            ${EXTERNALS_GOOGLETEST_PATH}/linux)
        set(EXTERNALS_IMPLOT_OS_SPECIFIC_PATH
            ${EXTERNALS_IMPLOT_PATH}/linux)
        set(TIME_LIB
            "")
    elseif(MINGW)
        set(SOCK_LIB
            Ws2_32.lib)
        set(TIME_LIB
            winmm)
    elseif(MSVC)
        if("${CMAKE_VS_PLATFORM_NAME}"
           STREQUAL
           "Win32")
            message("Win32 configurations not supported")
        else()
            set(EXTERNALS_OSG_OS_SPECIFIC_PATH
                ${EXTERNALS_OSG_PATH}/v10)
            set(EXTERNALS_OSI_OS_SPECIFIC_PATH
                ${EXTERNALS_OSI_PATH}/v10)
            set(EXTERNALS_PROJ_OS_SPECIFIC_PATH
                ${EXTERNALS_PROJ_PATH}/v10)
            set(EXTERNALS_SUMO_OS_SPECIFIC_PATH
                ${EXTERNALS_SUMO_PATH}/v10)
            set(EXTERNALS_GOOGLETEST_OS_SPECIFIC_PATH
                ${EXTERNALS_GOOGLETEST_PATH}/v10)
            set(EXTERNALS_IMPLOT_OS_SPECIFIC_PATH
                ${EXTERNALS_IMPLOT_PATH}/v10)
            set(SOCK_LIB
                Ws2_32.lib)
            set(TIME_LIB
                "")
        endif()
    endif()
    if(MSVC)
        set(EXTERNALS_DIRENT_INCLUDES
            "${EXTERNALS_DIRENT_PATH}/win")
    else()
        set(EXTERNALS_DIRENT_INCLUDES
            "")
    endif()

endmacro()

# ############################### Setting project includes #########################################################

macro(set_project_includes)

    set(EXTERNALS_OSG_INCLUDES
        ${EXTERNALS_OSG_OS_SPECIFIC_PATH}/build/include
        ${EXTERNALS_OSG_OS_SPECIFIC_PATH}/include)

    # Split CI output layout for OSI 3.8 artifacts.
    set(EXTERNALS_OSI_INCLUDES
        ${EXTERNALS_OSI_OS_SPECIFIC_PATH}/include)

    set(EXTERNALS_PROJ_INCLUDES
        ${EXTERNALS_PROJ_OS_SPECIFIC_PATH}/include)

    set(EXTERNALS_SUMO_INCLUDES
        ${EXTERNALS_SUMO_OS_SPECIFIC_PATH}/include)
    set(EXTERNALS_GOOGLETEST_INCLUDES
        ${EXTERNALS_GOOGLETEST_OS_SPECIFIC_PATH}/include)
    set(EXTERNALS_IMPLOT_INCLUDES
        ${EXTERNALS_IMPLOT_OS_SPECIFIC_PATH}/include/implot
        ${EXTERNALS_IMPLOT_OS_SPECIFIC_PATH}/include/imgui
        ${EXTERNALS_IMPLOT_OS_SPECIFIC_PATH}/include/imgui/backends
        ${EXTERNALS_IMPLOT_OS_SPECIFIC_PATH}/include/glfw)
    set(EXTERNALS_YAML_INCLUDES
        ${EXTERNALS_YAML_PATH})
    set(EXTERNALS_FMT_INCLUDES
        ${EXTERNALS_FMT_PATH}/include)

endmacro()

# ############################### Setting project library paths ####################################################

macro(set_project_library_paths)

    set(EXTERNALS_OSG_LIBRARY_PATH
        ${EXTERNALS_OSG_OS_SPECIFIC_PATH}/lib)

    set(EXTERNALS_OSG_PLUGINS_LIBRARY_PATH
        ${EXTERNALS_OSG_LIBRARY_PATH}/osgPlugins-3.6.5)

    if(DYN_PROTOBUF)
        set(EXTERNALS_OSI_LIBRARY_PATH
            ${EXTERNALS_OSI_OS_SPECIFIC_PATH}/lib-dyn)
    else()
        set(EXTERNALS_OSI_LIBRARY_PATH
            ${EXTERNALS_OSI_OS_SPECIFIC_PATH}/lib)
    endif(DYN_PROTOBUF)

    set(EXTERNALS_PROJ_LIBRARY_PATH
        ${EXTERNALS_PROJ_OS_SPECIFIC_PATH}/lib)

    set(EXTERNALS_SUMO_LIBRARY_PATH
        ${EXTERNALS_SUMO_OS_SPECIFIC_PATH}/lib)

    set(EXTERNALS_GTEST_LIBRARY_PATH
        ${EXTERNALS_GOOGLETEST_OS_SPECIFIC_PATH}/lib)

    set(EXTERNALS_IMPLOT_LIBRARY_PATH
        ${EXTERNALS_IMPLOT_OS_SPECIFIC_PATH}/lib)

endmacro()

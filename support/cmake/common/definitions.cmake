include_guard()

# ############################### Setting definitions ##############################################################

macro(set_definitions)

    if(USE_OSG)
        add_definitions(-D_USE_OSG)
        add_definitions(-DOSG_LIBRARY_STATIC)
    endif(USE_OSG)

    if(USE_OSI)
        add_definitions(-D_USE_OSI)

        # Pedestrian skeleton bones (MovingObject.PedestrianAttributes) are not available in OSI 3.5
        string(REGEX REPLACE "_.*$" "" _osi_base_version "${OSI_VERSION}")
        if(_osi_base_version VERSION_GREATER_EQUAL "3.8.0")
            add_definitions(-D_OSI_PEDESTRIAN_BONES)
        endif()
    endif(USE_OSI)

    if(USE_SUMO)
        add_definitions(-D_USE_SUMO)
    endif(USE_SUMO)

    if(USE_GTEST)
        add_definitions(-D_USE_GTEST)
    endif(USE_GTEST)

    if(DYN_PROTOBUF)
        add_definitions(-D_DYN_PROTOBUF)
        add_definitions(-DPROTOBUF_USE_DLLS)
    endif(DYN_PROTOBUF)

    if(USE_IMPLOT)
        add_definitions(-D_USE_IMPLOT)
    endif(USE_IMPLOT)

    if(USE_PROJ)
        add_definitions(-D_USE_PROJ)
    endif(USE_PROJ)

endmacro()

include_guard()

macro(prune_external_versions external_name default_version)
    set(_external_versions_dir "${EXTERNALS_PATH}/${external_name}")
    file(GLOB _external_version_dirs LIST_DIRECTORIES TRUE "${_external_versions_dir}/v*")

    foreach(_external_version_dir IN LISTS _external_version_dirs)
        if(IS_DIRECTORY "${_external_version_dir}")
            get_filename_component(_external_version_tag "${_external_version_dir}" NAME)
            if(NOT _external_version_tag STREQUAL "v${default_version}")
                message(STATUS "Removing non-default external lib: ${_external_version_dir}")
                file(REMOVE_RECURSE "${_external_version_dir}")
            endif()
        endif()
    endforeach()
endmacro()


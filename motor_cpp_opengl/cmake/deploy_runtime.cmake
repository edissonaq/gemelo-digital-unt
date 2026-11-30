if(POLICY CMP0207)
    cmake_policy(SET CMP0207 NEW)
endif()

# Deploys all required runtime DLLs (including dynamic GGML CPU SIMD backends)
# and espeak-ng-data alongside gemelo_unt.exe so it runs 100% standalone from
# Windows Explorer or a clean Windows PATH (fixes 0xC0000135 STATUS_DLL_NOT_FOUND).

get_filename_component(DEST_DIR "${EXE_MAIN}" DIRECTORY)
set(MSYS_BIN "${MSYS_PREFIX}/bin")

if(EXISTS "${MSYS_BIN}")
    file(GLOB GGML_CPU_PLUGINS "${MSYS_BIN}/ggml-cpu-*.dll")

    set(EXEC_LIST "${EXE_MAIN}")
    if(DEFINED EXE_TESTS AND EXISTS "${EXE_TESTS}")
        list(APPEND EXEC_LIST "${EXE_TESTS}")
    endif()

    file(GET_RUNTIME_DEPENDENCIES
        EXECUTABLES ${EXEC_LIST}
        MODULES ${GGML_CPU_PLUGINS}
        RESOLVED_DEPENDENCIES_VAR RESOLVED_DLLS
        UNRESOLVED_DEPENDENCIES_VAR UNRESOLVED_DLLS
        CONFLICTING_DEPENDENCIES_PREFIX CONFLICT_DLLS
        DIRECTORIES "${MSYS_BIN}"
        PRE_EXCLUDE_REGEXES
            "^api-ms-.*"
            "^ext-ms-.*"
            "^hvsifiletrust\\.dll$"
        POST_EXCLUDE_REGEXES
            ".*[Ww][Ii][Nn][Dd][Oo][Ww][Ss]/.*"
            ".*[Ss][Yy][Ss][Tt][Ee][Mm]32/.*"
    )

    set(ALL_DLLS_TO_COPY ${RESOLVED_DLLS} ${GGML_CPU_PLUGINS})
    foreach(CONF_NAME IN LISTS CONFLICT_DLLS_FILENAMES)
        if(EXISTS "${MSYS_BIN}/${CONF_NAME}")
            list(APPEND ALL_DLLS_TO_COPY "${MSYS_BIN}/${CONF_NAME}")
        endif()
    endforeach()
    list(REMOVE_DUPLICATES ALL_DLLS_TO_COPY)

    file(TO_CMAKE_PATH "${DEST_DIR}" NORM_DEST_DIR)
    foreach(DLL_FILE IN LISTS ALL_DLLS_TO_COPY)
        get_filename_component(DLL_SRC_DIR "${DLL_FILE}" DIRECTORY)
        file(TO_CMAKE_PATH "${DLL_SRC_DIR}" NORM_SRC_DIR)
        if(EXISTS "${DLL_FILE}" AND NOT "${NORM_SRC_DIR}" STREQUAL "${NORM_DEST_DIR}")
            execute_process(
                COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${DLL_FILE}" "${DEST_DIR}"
                RESULT_VARIABLE COPY_RES
            )
            if(NOT COPY_RES EQUAL 0)
                message(WARNING "Failed to copy runtime DLL: ${DLL_FILE}")
            endif()
        endif()
    endforeach()
endif()

set(ESPEAK_SRC "${MSYS_PREFIX}/share/espeak-ng-data")
set(ESPEAK_DST "${DEST_DIR}/espeak-ng-data")
if(EXISTS "${ESPEAK_SRC}/phontab" AND NOT EXISTS "${ESPEAK_DST}/phontab")
    message(STATUS "Packaging local espeak-ng-data into ${ESPEAK_DST} ...")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E copy_directory "${ESPEAK_SRC}" "${ESPEAK_DST}"
        RESULT_VARIABLE ESPEAK_RES
    )
    if(NOT ESPEAK_RES EQUAL 0)
        message(WARNING "Failed to copy espeak-ng-data from ${ESPEAK_SRC}")
    endif()
endif()

set(CABUNDLE_SRC "${MSYS_PREFIX}/etc/ssl/certs/ca-bundle.crt")
set(CABUNDLE_DST "${DEST_DIR}/ca-bundle.crt")
if(EXISTS "${CABUNDLE_SRC}")
    execute_process(
        COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${CABUNDLE_SRC}" "${CABUNDLE_DST}"
    )
endif()

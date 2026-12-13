# Create an extension module
pybind11_add_module(pyuipc)
target_compile_features(pyuipc PUBLIC cxx_std_20)
target_link_libraries(pyuipc PUBLIC pybind11::module)
target_link_libraries(pyuipc PUBLIC uipc::uipc)
# ensure all backends are built before pyuipc
add_dependencies(pyuipc uipc::backends)
# A backend-only rebuild must also relink pyuipc so its POST_BUILD packaging
# step refreshes runtime libraries and stubs. A target dependency alone only
# guarantees build order and otherwise leaves site-packages stale.
get_property(_uipc_backend_targets GLOBAL PROPERTY UIPC_BACKEND_TARGETS)
foreach(_uipc_backend_target IN LISTS _uipc_backend_targets)
    set_property(TARGET pyuipc APPEND PROPERTY LINK_DEPENDS
        "$<TARGET_FILE:${_uipc_backend_target}>")
endforeach()
unset(_uipc_backend_target)
unset(_uipc_backend_targets)
# Geometry implementations can change without changing the Windows import
# library. Refresh the Python runtime even when only the mesher DLL changed.
set_property(TARGET pyuipc APPEND PROPERTY LINK_DEPENDS "$<TARGET_FILE:uipc_geometry>")
target_include_directories(pyuipc PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../")
target_compile_definitions(pyuipc PRIVATE "PYBIND11_DETAILED_ERROR_MESSAGES")

set(_uipc_py_cuda_backend 0)
set(_uipc_py_cuda_architectures "none")
set(_uipc_py_cuda_toolkit_version "none")
if(UIPC_WITH_CUDA_BACKEND)
    set(_uipc_py_cuda_backend 1)
    set(_uipc_py_cuda_architectures "${UIPC_CUDA_ARCHITECTURES}")
    string(REPLACE ";" "," _uipc_py_cuda_architectures
           "${_uipc_py_cuda_architectures}")
    if(UIPC_CUDA_TOOLKIT_VERSION)
        set(_uipc_py_cuda_toolkit_version "${UIPC_CUDA_TOOLKIT_VERSION}")
    else()
        set(_uipc_py_cuda_toolkit_version "unknown")
    endif()
endif()
target_compile_definitions(pyuipc PRIVATE
    UIPC_PY_CUDA_BACKEND=${_uipc_py_cuda_backend}
    UIPC_PY_CUDA_ARCHITECTURES="${_uipc_py_cuda_architectures}"
    UIPC_PY_CUDA_TOOLKIT_VERSION="${_uipc_py_cuda_toolkit_version}"
    UIPC_PY_BUILD_TYPE="$<CONFIG>")
uipc_target_set_output_directory(pyuipc)
uipc_target_set_rpath(pyuipc)

file(GLOB SOURCES CONFIGURE_DEPENDS "*.cpp" "*.h")
target_sources(pyuipc PRIVATE ${SOURCES})

add_subdirectory(common)
add_subdirectory(core)
add_subdirectory(geometry)
add_subdirectory(constitution)
add_subdirectory(backend)
add_subdirectory(builtin)
add_subdirectory(diff_sim)

if (UIPC_WITH_USD_SUPPORT)
    target_compile_definitions(pyuipc PRIVATE "UIPC_WITH_USD_SUPPORT=1")
    add_subdirectory(usd)
endif()

uipc_target_set_relative_source_file(pyuipc)

# Setup IDE
get_target_property(SOURCES pyuipc SOURCES)
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES ${SOURCES})

uipc_require_python_module(${UIPC_PYTHON_EXECUTABLE_PATH} "pybind11_stubgen")
uipc_require_python_module(${UIPC_PYTHON_EXECUTABLE_PATH}  "numpy")
uipc_require_python_module(${UIPC_PYTHON_EXECUTABLE_PATH} "typing_extensions")

# After build pyuipc, call the script to copy the dependent shared libraries to python package.
add_custom_command(
    TARGET pyuipc POST_BUILD
    COMMAND ${UIPC_PYTHON_EXECUTABLE_PATH} 
    ARGS
    "${PROJECT_SOURCE_DIR}/scripts/after_build_pyuipc.py"
    "--target=$<TARGET_FILE:pyuipc>"
    "--project_dir=${PROJECT_SOURCE_DIR}"
    "--binary_dir=${CMAKE_BINARY_DIR}"
    "--config=$<CONFIG>"
    "--build_type=${CMAKE_BUILD_TYPE}"
    "--build_wheel=${UIPC_BUILD_PYTHON_WHEEL}"
    WORKING_DIRECTORY ${PROJECT_SOURCE_DIR}
    COMMENT "Generating type stubs for pyuipc package"
)

if(UIPC_BUILD_PYTHON_WHEEL)
    # Stubs are rooted at uipc/ already. In standalone wheel builds
    # UIPC_INSTALL_DIR can be ".", so never traverse its parent directories.
    install(DIRECTORY "${CMAKE_BINARY_DIR}/python/src/"
        DESTINATION "."
        FILES_MATCHING PATTERN "*.pyi" PATTERN "py.typed"
    )
endif()

# ------------------------------------------------------------------------------
# Install targets
# ------------------------------------------------------------------------------
uipc_install_target(pyuipc)

# Install all vcpkg runtime dependencies (DLLs/shared libraries)
# This installs DLLs from vcpkg_installed/bin which contain dependencies like spdlog, fmt, TBB, etc.
uipc_install_vcpkg_runtime()


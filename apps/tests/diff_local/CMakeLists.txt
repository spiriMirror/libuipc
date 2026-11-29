enable_language(CUDA)
file(GLOB local_derivative_tests CONFIGURE_DEPENDS "*.cu")
uipc_add_test(diff_local ${local_derivative_tests}
    "${PROJECT_SOURCE_DIR}/src/backends/cuda/affine_body/utils.cu"
    "${PROJECT_SOURCE_DIR}/src/backends/cuda/affine_body/abd_jacobi_matrix.cu")
set_target_properties(diff_local PROPERTIES CUDA_SEPARABLE_COMPILATION ON)
set_tests_properties(uipc.diff_local PROPERTIES LABELS "gpu;diff-local" RESOURCE_LOCK uipc_gpu)
target_include_directories(diff_local PRIVATE
    "${PROJECT_SOURCE_DIR}/src/backends/cuda")
target_compile_options(diff_local PRIVATE
    $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr>
    $<$<COMPILE_LANGUAGE:CUDA>:--extended-lambda>)
if(MSVC)
    target_compile_options(diff_local PRIVATE
        $<$<COMPILE_LANGUAGE:CUDA>:-Xcompiler=/Zc:preprocessor>)
endif()
uipc_set_target_cuda_architectures(diff_local "${UIPC_CUDA_ARCHITECTURES}")

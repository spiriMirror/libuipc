target("diff_local")
    set_group("tests")
    add_rules("uipc_test")
    add_files("*.cu")
    add_files(path.join(os.projectdir(), "src/backends/cuda/affine_body/utils.cu"))
    add_files(path.join(os.projectdir(), "src/backends/cuda/affine_body/abd_jacobi_matrix.cu"))
    add_includedirs(path.join(os.projectdir(), "src/backends/cuda"))
    add_cuflags("--extended-lambda", "--expt-relaxed-constexpr", "-rdc=true")
    if is_plat("windows") then
        add_cuflags("-Xcompiler=/Zc:preprocessor")
    end
    if has_config("github_actions") then
        add_cugencodes("sm_89")
    else
        add_cugencodes("native")
    end

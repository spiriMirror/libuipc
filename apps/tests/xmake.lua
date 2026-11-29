rule("uipc_test")
    on_load(function (target)
        target:set("basename", "uipc_test_" .. target:name())
        target:set("kind","binary")
        target:add("deps","app", "none", {public = true})
        target:add("files", path.join(os.projectdir(), "apps/tests/catch_main.cpp"))
        local include_dir = path.join(os.projectdir(), "include")
        target:add("includedirs", include_dir)
        target:add("headerfiles", path.join(include_dir, "**.h"), path.join(include_dir, "**.inl"))
    end)

includes("common")
includes("core")
includes("geometry")
includes("sanity_check")
if has_config("usd") then
    includes("usd")
end
if has_config("backend_cuda") then
    includes("diff_local")
    includes("diff_sim")
    includes("backends")
    includes("sim_case")
    includes("regression")
end

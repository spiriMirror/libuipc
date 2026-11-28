file(GLOB SOURCE CONFIGURE_DEPENDS "*.cpp")
uipc_add_test(diff_sim ${SOURCE})
target_link_libraries(diff_sim PRIVATE uipc::backend::cuda)

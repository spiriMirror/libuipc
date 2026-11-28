#include <app/app.h>
#include <uipc/backend/buffer_view.h>
#include <uipc/diff_sim/adjoint_method_feature.h>

namespace
{
class LegacyAdjoint final : public uipc::diff_sim::AdjointMethodFeatureOverrider
{
  public:
    void do_select_dofs(uipc::SizeT, uipc::backend::BufferView) override {}
    void do_receive_dofs(uipc::backend::BufferView) override {}
    void do_compute_dLdP(uipc::backend::BufferView, uipc::backend::BufferView) override
    {
        ++calls;
    }
    size_t calls = 0;
};
}  // namespace

TEST_CASE("adjoint_dispatch_preserves_the_two_buffer_backend_contract", "[scene][diff]")
{
    auto backend = uipc::make_shared<LegacyAdjoint>();
    uipc::diff_sim::AdjointMethodFeature feature(backend);
    REQUIRE_THROWS(feature.select_dofs(0, {}));
    REQUIRE(feature.trajectory_version() == 0);
    feature.select_dofs(1, {});
    const auto version = feature.trajectory_version();
    REQUIRE(version == 1);
    feature.compute_dLdP({}, {});
    feature.compute_dLdP({}, {}, false);
    REQUIRE_THROWS(feature.compute_dLdP({}, {}, true));
    CHECK(backend->calls == 2);
    CHECK(feature.trajectory_version() == version);
}

TEST_CASE("nested_buffer_subviews_count_elements_not_bytes", "[backend][diff]")
{
    const uipc::backend::BufferView data{1024, 1, 5, 8, 16, "none"};
    const auto                      slice = data.subview(2, 3).subview(1, 2);
    CHECK(slice.offset() == 4);
    CHECK(slice.element_stride() == 16);
    CHECK(slice.size() == 2);
    CHECK_THROWS(data.subview(1, ~uipc::SizeT{0}));
}

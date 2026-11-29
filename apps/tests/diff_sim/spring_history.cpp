#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/hookean_spring.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/diff_sim/enable_grad_feature.h>
#include <uipc/diff_sim/parameter_collection.h>

using namespace uipc;

namespace
{
template <class T>
backend::BufferView host_buffer(span<T> values)
{
    return {reinterpret_cast<backend::HandleT>(values.data()),
            0,
            values.size(),
            sizeof(T),
            sizeof(T),
            builtin::none};
}

std::pair<Float, Float> spring_trajectory(Float stiffness, IndexT dynamic, bool differentiate)
{
    using namespace core;
    using namespace geometry;
    static SizeT run = 0;
    const auto   path =
        fmt::format("{}run-{}/", AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE), run++);
    Engine engine{"cuda", path};
    World  world{engine};
    auto   config                               = Scene::default_config();
    config["dt"]                                = 0.05;
    config["gravity"]                           = Vector3{2, 0, 0};
    config["contact"]["enable"]                 = false;
    config["sanity_check"]["enable"]            = false;
    config["newton"]["velocity_tol"]            = 1e-10;
    config["newton"]["velocity_tol_relative"]   = 0.0;
    config["newton"]["semi_implicit"]["enable"] = 0;
    config["linear_system"]["tol_rate"]         = 1e-12;
    Scene scene{config};
    auto& parameters = scene.diff_sim().parameters();
    parameters.resize(1);
    view(parameters)[0] = stiffness;
    vector<Vector3>  positions{Vector3{0, 0, 0}, Vector3{1, 0, 0}};
    vector<Vector2i> edges{Vector2i{0, 1}};
    auto             mesh = linemesh(positions, edges);
    label_surface(mesh);
    constitution::HookeanSpring{}.apply_to(mesh, stiffness, 10, 0.1);
    view(*mesh.vertices().find<IndexT>(builtin::is_fixed))[0]   = 1;
    view(*mesh.vertices().find<IndexT>(builtin::is_dynamic))[1] = dynamic;
    mesh.edges().create<IndexT>("diff/kappa", 0);
    auto object           = scene.objects().create("spring");
    auto [geometry, rest] = object->geometries().create(mesh);
    world.init(scene);
    REQUIRE(world.is_valid());
    auto adjoint   = world.features().find<diff_sim::AdjointMethodFeature>();
    auto recording = world.features().find<diff_sim::EnableGradFeature>();
    REQUIRE(adjoint);
    REQUIRE(recording);
    if(differentiate)
        recording->with_grad();
    else
        recording->no_grad();
    const auto offset =
        geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0];
    vector<IndexT> selected;
    for(SizeT frame = 1; frame <= 3; ++frame)
    {
        world.advance();
        REQUIRE(world.is_valid());
        selected.clear();
        if(frame == 3)
            selected.push_back(offset + 3);
        adjoint->select_dofs(frame, host_buffer(span<IndexT>{selected}));
    }
    vector<Float> value(1), gradient(1), seed{1};
    adjoint->receive_dofs(host_buffer(span<Float>{value}));
    if(differentiate)
        adjoint->compute_dLdP(host_buffer(span<Float>{gradient}),
                              host_buffer(span<Float>{seed}));
    return {value[0], gradient[0]};
}
}  // namespace

TEST_CASE("material_gradient_respects_native_dynamic_predictor_policy", "[diff][fd][history][gpu]")
{
    const Float stiffness = 50;
    const Float step      = 0.05;
    for(IndexT dynamic : {IndexT{0}, IndexT{1}})
    {
        const auto [value, analytic] = spring_trajectory(stiffness, dynamic, true);
        REQUIRE(value > 1.001);
        const Float numerical =
            (spring_trajectory(stiffness - 2 * step, dynamic, false).first
             - 8 * spring_trajectory(stiffness - step, dynamic, false).first
             + 8 * spring_trajectory(stiffness + step, dynamic, false).first
             - spring_trajectory(stiffness + 2 * step, dynamic, false).first)
            / (12 * step);
        INFO("is_dynamic=" << dynamic << ", analytic=" << analytic << ", FD=" << numerical);
        REQUIRE(std::isfinite(analytic));
        REQUIRE(std::abs(numerical) > 1e-8);
        REQUIRE(std::abs(analytic - numerical) / std::abs(numerical) < 2e-5);
    }
}

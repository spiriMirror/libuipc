#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/affine_body_constitution.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/diff_sim/enable_grad_feature.h>
#include <uipc/diff_sim/update_parameter_feature.h>
#include <uipc/diff_sim/parameter_collection.h>
#include <uipc/diff_sim/learning_rate_feature.h>

using namespace uipc;
namespace
{
template <class T>
backend::BufferView host(span<T> v)
{
    return {reinterpret_cast<backend::HandleT>(v.data()), 0, v.size(), sizeof(T), sizeof(T), builtin::none};
}
}  // namespace

TEST_CASE("sparse_affine_rest_updates_preserve_complete_mass_integrals", "[diff][shape][gpu]")
{
    using namespace core;
    using namespace geometry;
    const bool preflip = GENERATE(false, true);
    Engine     engine{"cuda", AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE)};
    World      world{engine};
    auto       config                   = Scene::default_config();
    config["contact"]["enable"]         = false;
    config["sanity_check"]["enable"]    = false;
    config["gravity"]                   = Vector3{0, 0, 0};
    config["dt"]                        = 0.02;
    config["linear_system"]["tol_rate"] = 1e-12;
    Scene scene{config};
    auto& parameters = scene.diff_sim().parameters();
    parameters.resize(1);
    view(parameters)[0] = 0;
    vector<Vector3> points{
        Vector3{0, 0, 0}, Vector3{1, 0, 0}, Vector3{0, 1, 0}, Vector3{0, 0, 1}};
    vector<Vector4i> tets{Vector4i{0, 1, 2, 3}};
    auto             volume = tetmesh(points, tets);
    label_surface(volume);
    label_triangle_orient(volume);
    auto surface = extract_surface(volume);
    auto mesh    = preflip ? flip_inward_triangles(surface) : surface;
    constitution::AffineBodyConstitution{}.apply_to(mesh, 1e6, 1000);
    auto velocity = mesh.instances().find<Matrix4x4>(builtin::velocity);
    if(!velocity)
        velocity =
            mesh.instances().create<Matrix4x4>(builtin::velocity, Matrix4x4::Zero());
    view(*velocity)[0](0, 3) = 0.1;
    auto rest                = mesh;
    // Gravity belongs to the current instances, not the rest-geometry copy.
    auto gravity =
        mesh.instances().create<Vector3>(builtin::gravity, Vector3{0.3, 0, 0});
    auto indices = rest.vertices().create<Vector3i>("diff/position", -Vector3i::Ones());
    bool selected = false;
    for(SizeT i = 0; i < rest.vertices().size(); ++i)
        if(rest.positions().view()[i].isZero())
        {
            view(*indices)[i](0) = 0;
            selected             = true;
        }
    REQUIRE(selected);
    auto object                = scene.objects().create("affine");
    auto [geometry, rest_slot] = object->geometries().create(mesh, rest);
    world.init(scene);
    REQUIRE(world.is_valid());
    world.dump();
    auto recorder = world.features().find<diff_sim::EnableGradFeature>();
    auto adjoint  = world.features().find<diff_sim::AdjointMethodFeature>();
    auto update   = world.features().find<diff_sim::UpdateParameterFeature>();
    REQUIRE(recorder);
    REQUIRE(adjoint);
    REQUIRE(update);
    const auto dof =
        geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0];
    const auto forward = [&](Float parameter, bool apply, bool record)
    {
        world.recover(0);
        REQUIRE(world.frame() == 0);
        if(apply)
        {
            vector<Float> p{parameter};
            update->update(host(span<Float>{p}));
        }
        if(record)
            recorder->with_grad();
        else
            recorder->no_grad();
        world.advance();
        REQUIRE(world.is_valid());
        REQUIRE(world.frame() == 1);
        vector<IndexT> selected{dof};
        adjoint->select_dofs(1, host(span<IndexT>{selected}));
        vector<Float> out(1);
        adjoint->receive_dofs(host(span<Float>{out}));
        REQUIRE(std::isfinite(out[0]));
        CHECK(std::abs(out[0] - 0.00212) < 1e-10);
        return out[0];
    };
    const Float reference = forward(0, false, false);
    CHECK(std::abs(forward(0, true, true) - reference) < 1e-10);
    vector<Float> gradient(1), seed{1};
    adjoint->compute_dLdP(host(span<Float>{gradient}), host(span<Float>{seed}));
    CHECK(std::isfinite(gradient[0]));
    CHECK(std::abs(gradient[0]) < 1e-10);
    for(Float p : {0.02, 0.01, 0.0})
        CHECK(std::abs(forward(p, true, false) - reference) < 1e-10);
    world.recover(0);
    vector<Float> invalid{2};
    REQUIRE_THROWS(update->update(host(span<Float>{invalid})));
    CHECK(parameters.view()[0] == 0);
    auto rate = world.features().find<diff_sim::LearningRateFeature>();
    REQUIRE(rate);
    REQUIRE_THROWS(rate->learning_rate(host(span<Float>{invalid})));
    CHECK(parameters.view()[0] == 0);
    CHECK(std::abs(forward(0, false, false) - reference) < 1e-10);
}

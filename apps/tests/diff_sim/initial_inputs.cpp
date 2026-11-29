#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/particle.h>
#include <uipc/constitution/affine_body_constitution.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/diff_sim/enable_grad_feature.h>
#include <uipc/diff_sim/update_parameter_feature.h>
#include <uipc/diff_sim/parameter_collection.h>

using namespace uipc;
namespace
{
template <class T>
backend::BufferView host(span<T> v)
{
    return {reinterpret_cast<backend::HandleT>(v.data()), 0, v.size(), sizeof(T), sizeof(T), builtin::none};
}

void initial_inputs(bool affine, IndexT dynamic, SizeT frames)
{
    using namespace core;
    using namespace geometry;
    Engine engine{"cuda",
                  fmt::format("{}abd-{}-dynamic-{}-frames-{}/",
                              AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE),
                              affine,
                              dynamic,
                              frames)};
    World  world{engine};
    auto   config                               = Scene::default_config();
    config["contact"]["enable"]                 = false;
    config["sanity_check"]["enable"]            = false;
    config["gravity"]                           = Vector3{0, 0, 0};
    config["dt"]                                = 0.02;
    config["linear_system"]["tol_rate"]         = 1e-12;
    config["newton"]["semi_implicit"]["enable"] = 0;
    Scene scene{config};
    auto& parameters = scene.diff_sim().parameters();
    parameters.resize(2);
    view(parameters)[0]             = 0.2;
    view(parameters)[1]             = 0.4;
    auto                     object = scene.objects().create("initial-inputs");
    S<SimplicialComplexSlot> geometry;
    if(affine)
    {
        vector<Vector3> points{
            Vector3{0, 0, 0}, Vector3{1, 0, 0}, Vector3{0, 1, 0}, Vector3{0, 0, 1}};
        vector<Vector4i> tets{Vector4i{0, 1, 2, 3}};
        auto             mesh = tetmesh(points, tets);
        label_surface(mesh);
        label_triangle_orient(mesh);
        mesh.instances().resize(2);
        view(mesh.transforms())[0](0, 3) = -2;
        view(mesh.transforms())[1](0, 3) = 0.2;
        view(mesh.transforms())[1](1, 3) = 0.4;
        constitution::AffineBodyConstitution{}.apply_to(mesh, 1e6, 1000);
        view(*mesh.instances().find<IndexT>(builtin::is_fixed))[0]   = 1;
        view(*mesh.instances().find<IndexT>(builtin::is_dynamic))[1] = dynamic;
        auto velocity = mesh.instances().find<Matrix4x4>(builtin::velocity);
        if(!velocity)
            velocity = mesh.instances().create<Matrix4x4>(builtin::velocity,
                                                          Matrix4x4::Zero());
        view(*velocity)[1](0, 3) = 0.1;
        view(*velocity)[1](1, 3) = 0.2;
        auto rest                = mesh;
        auto selected = mesh.instances().create<Matrix4x4i>("diff/transform",
                                                            -Matrix4x4i::Ones());
        view(*selected)[1](0, 3) = 0;
        view(*selected)[1](1, 3) = 1;
        auto [current_geometry, rest_geometry] = object->geometries().create(mesh, rest);
        geometry = current_geometry;
    }
    else
    {
        vector<Vector3> points{Vector3{-2, 0, 0}, Vector3{0.2, 0.4, 0}};
        auto            mesh = pointcloud(points);
        label_surface(mesh);
        constitution::Particle{}.apply_to(mesh, 1, 0.0);
        view(*mesh.vertices().find<IndexT>(builtin::is_fixed))[0]   = 1;
        view(*mesh.vertices().find<IndexT>(builtin::is_dynamic))[1] = dynamic;
        view(*mesh.vertices().find<Vector3>(builtin::velocity))[1] =
            Vector3{0.1, 0.2, 0};
        Matrix4x4 transform = Matrix4x4::Identity();
        transform.block<3, 3>(0, 0) << 0, -1, 0, 1, 0, 0, 0, 0, 1;
        transform(0, 3)            = 1;
        transform(1, 3)            = 2;
        view(mesh.transforms())[0] = transform;
        auto rest                  = mesh;
        auto selected =
            mesh.vertices().create<Vector3i>("diff/position", -Vector3i::Ones());
        view(*selected)[1] = Vector3i{0, 1, -1};
        auto [current_geometry, rest_geometry] = object->geometries().create(mesh, rest);
        geometry = current_geometry;
    }
    world.init(scene);
    REQUIRE(world.is_valid());
    world.dump();
    auto recorder = world.features().find<diff_sim::EnableGradFeature>();
    auto adjoint  = world.features().find<diff_sim::AdjointMethodFeature>();
    auto update   = world.features().find<diff_sim::UpdateParameterFeature>();
    REQUIRE(recorder);
    REQUIRE(adjoint);
    REQUIRE(update);
    const auto offset =
        geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0]
        + (affine ? 12 : 3);
    auto forward = [&](Vector2 value, bool record)
    {
        world.recover(0);
        REQUIRE(world.frame() == 0);
        vector<Float> p{value.x(), value.y()};
        const auto    before_update = adjoint->trajectory_version();
        update->update(host(span<Float>{p}));
        CHECK(adjoint->trajectory_version() > before_update);
        if(record)
            recorder->with_grad();
        else
            recorder->no_grad();
        for(SizeT frame = 1; frame <= frames; ++frame)
        {
            const auto before_frame = adjoint->trajectory_version();
            world.advance();
            CHECK(adjoint->trajectory_version() > before_frame);
            REQUIRE(world.is_valid());
            REQUIRE(world.frame() == frame);
            vector<IndexT> selected;
            if(frame == frames)
                selected = {offset, offset + 1};
            const auto before_selection = adjoint->trajectory_version();
            adjoint->select_dofs(frame, host(span<IndexT>{selected}));
            CHECK(adjoint->trajectory_version() > before_selection);
        }
        vector<Float> value_out(2);
        adjoint->receive_dofs(host(span<Float>{value_out}));
        return Vector2{value_out[0], value_out[1]};
    };
    const Vector2 p{0.25, 0.45};
    const auto    value   = forward(p, true);
    const Vector2 initial = affine ? p : Vector2{1 - p.y(), 2 + p.x()};
    const Vector2 expected = initial + (dynamic ? 0.02 * frames : 0) * Vector2{0.1, 0.2};
    INFO("affine=" << affine << ", dynamic=" << dynamic << ", frames=" << frames);
    CHECK((value - expected).norm() < 1e-9);
    vector<Float> seed{2, 3}, gradient(2);
    const auto    trajectory = adjoint->trajectory_version();
    adjoint->compute_dLdP(host(span<Float>{gradient}), host(span<Float>{seed}));
    CHECK(adjoint->trajectory_version() == trajectory);
    const Vector2 expected_gradient = affine ? Vector2{2, 3} : Vector2{3, -2};
    CHECK((Vector2{gradient[0], gradient[1]} - expected_gradient).norm() < 1e-9);
    for(int axis = 0; axis < 2; ++axis)
    {
        const Float h = 1e-5;
        Vector2     d = Vector2::Zero();
        d(axis)       = h;
        const Vector2 fd = (forward(p - 2 * d, false) - 8 * forward(p - d, false)
                            + 8 * forward(p + d, false) - forward(p + 2 * d, false))
                           / (12 * h);
        CHECK(std::abs(gradient[axis] - Vector2{2, 3}.dot(fd)) < 1e-8);
    }
}
}  // namespace

TEST_CASE("initial_fem_positions_and_affine_poses_include_first_two_frame_terms",
          "[diff][fd][initial][gpu]")
{
    for(bool affine : {false, true})
        for(IndexT dynamic : {0, 1})
            for(SizeT frames : {SizeT{1}, SizeT{2}, SizeT{3}})
                initial_inputs(affine, dynamic, frames);
}

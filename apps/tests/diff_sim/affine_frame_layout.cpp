#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/affine_body_constitution.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/diff_sim/enable_grad_feature.h>
#include <uipc/diff_sim/update_parameter_feature.h>
#include <uipc/diff_sim/parameter_collection.h>

using namespace uipc;

namespace
{
template <class T>
backend::BufferView host_view(span<T> values)
{
    return {reinterpret_cast<backend::HandleT>(values.data()),
            0,
            values.size(),
            sizeof(T),
            sizeof(T),
            builtin::none};
}
}  // namespace

TEST_CASE("affine_adjoint_records_frame_layout_and_selected_body", "[diff][gpu]")
{
    using namespace core;
    using namespace geometry;
    for(SizeT frames : {SizeT{1}, SizeT{3}})
    {
        for(IndexT dynamic : {0, 1})
        {
            const auto  path = fmt::format("{}frames-{}-dynamic-{}/",
                                          AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE),
                                          frames,
                                          dynamic);
            Engine      engine{"cuda", path};
            World       world{engine};
            auto        config                  = Scene::default_config();
            const Float dt                      = 0.02;
            config["dt"]                        = dt;
            config["gravity"]                   = Vector3{0, 0, 0};
            config["contact"]["enable"]         = false;
            config["sanity_check"]["enable"]    = false;
            config["linear_system"]["tol_rate"] = 1e-12;
            Scene scene{config};
            auto& parameters = scene.diff_sim().parameters();
            parameters.resize(1);
            view(parameters)[0] = 0.7;

            vector<Vector3> vertices{
                Vector3{0, 0, 0}, Vector3{1, 0, 0}, Vector3{0, 1, 0}, Vector3{0, 0, 1}};
            vector<Vector4i> tetrahedra{Vector4i{0, 1, 2, 3}};
            auto             volume = tetmesh(vertices, tetrahedra);
            label_surface(volume);
            label_triangle_orient(volume);
            auto mesh = flip_inward_triangles(extract_surface(volume));
            mesh.instances().resize(2);
            view(mesh.transforms())[1](0, 3) = 2;
            constitution::AffineBodyConstitution{}.apply_to(mesh, 1e6, 1000);
            view(*mesh.instances().find<IndexT>(builtin::is_fixed))[0] = 1;
            view(*mesh.instances().find<IndexT>(builtin::is_dynamic))[1] = dynamic;
            auto indices = mesh.instances().create<Matrix4x4i>("diff/velocity",
                                                               -Matrix4x4i::Ones());
            view(*indices)[1](0, 3) = 0;
            auto object           = scene.objects().create("two-affine-bodies");
            auto [geometry, rest] = object->geometries().create(mesh, mesh);
            world.init(scene);
            REQUIRE(world.is_valid());
            auto recording = world.features().find<diff_sim::EnableGradFeature>();
            auto adjoint = world.features().find<diff_sim::AdjointMethodFeature>();
            auto update = world.features().find<diff_sim::UpdateParameterFeature>();
            REQUIRE(recording);
            REQUIRE(adjoint);
            REQUIRE(update);
            vector<Float> values{0.7};
            update->update(host_view(span<Float>{values}));
            recording->with_grad();
            const auto offset =
                geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0];
            vector<IndexT> selected;
            for(SizeT frame = 1; frame <= frames; ++frame)
            {
                world.advance();
                REQUIRE(world.is_valid());
                REQUIRE(world.frame() == frame);
                REQUIRE(engine.frame_stats().at("converged").get<bool>());
                selected.clear();
                if(frame == frames)
                    selected = {offset, offset + 12};
                adjoint->select_dofs(frame, host_view(span<IndexT>{selected}));
            }
            vector<Float> output(2);
            adjoint->receive_dofs(host_view(span<Float>{output}));
            const Float sensitivity = dynamic ? frames * dt : 0;
            INFO("frames=" << frames << ", dynamic=" << dynamic);
            CHECK(std::abs(output[0]) < 1e-10);
            CHECK(std::abs(output[1] - (2 + 0.7 * sensitivity)) < 1e-10);
            for(Float seed_value : {1.0, 2.0})
            {
                vector<Float> seed{5, seed_value}, gradient(1);
                adjoint->compute_dLdP(host_view(span<Float>{gradient}),
                                      host_view(span<Float>{seed}));
                CHECK(std::abs(gradient[0] - seed_value * sensitivity) < 1e-10);
                CHECK(world.frame() == frames);
            }
        }
    }
}

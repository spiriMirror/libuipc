#include <cmath>
#include <filesystem>
#include <iostream>

#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/particle.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/diff_sim/enable_grad_feature.h>
#include <uipc/diff_sim/update_parameter_feature.h>

using namespace uipc;

template <typename T>
backend::BufferView host_buffer(span<T> values)
{
    return {reinterpret_cast<backend::HandleT>(values.data()),
            0,
            values.size(),
            sizeof(T),
            sizeof(T),
            builtin::none};
}

int main(int argc, char** argv)
{
    using namespace uipc::core;
    using namespace uipc::geometry;
    using namespace uipc::diff_sim;
    if(argc != 2)
    {
        std::cerr << "Pass the directory containing the CUDA backend module.\n";
        return 1;
    }
    auto library_config          = uipc::default_config();
    library_config["module_dir"] = std::filesystem::absolute(argv[1]).string();
    uipc::init(library_config);
    const std::string workspace = "output/docs/native_adjoint_cpp";
    std::filesystem::create_directories(workspace);
    Engine engine{"cuda", workspace};
    World  world{engine};
    auto   config                               = Scene::default_config();
    config["dt"]                                = 0.02;
    config["gravity"]                           = Vector3{0, 0, 0};
    config["contact"]["enable"]                 = false;
    config["newton"]["semi_implicit"]["enable"] = 0;
    config["newton"]["velocity_tol"]            = 1e-10;
    config["newton"]["velocity_tol_relative"]   = 0.0;
    config["linear_system"]["tol_rate"]         = 1e-12;
    Scene scene{config};
    auto& parameters = scene.diff_sim().parameters();
    parameters.resize(1);
    view(parameters)[0] = 0.2;

    vector<Vector3> points{Vector3::Zero()};
    auto            mesh = pointcloud(points);
    label_surface(mesh);
    constitution::Particle{}.apply_to(mesh, 1000.0, 0.001);
    mesh.vertices().create<Float>("mass", 1.0);
    mesh.vertices().create<Vector3i>("diff/velocity", Vector3i{0, -1, -1});
    auto [slot, rest] = scene.objects().create("particle")->geometries().create(mesh);
    world.init(scene);
    if(!world.is_valid() || !world.dump())
        return 1;

    auto recording = world.features().find<EnableGradFeature>();
    auto update    = world.features().find<UpdateParameterFeature>();
    auto adjoint   = world.features().find<AdjointMethodFeature>();
    if(!recording || !update || !adjoint || !world.recover(0))
        return 1;
    vector<Float> physical{0.5};  // initial x velocity for this rollout
    update->update(host_buffer<Float>(physical));
    recording->with_grad();
    auto offset = slot->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0];
    vector<IndexT> selected;
    for(SizeT frame = 1; frame <= 2; ++frame)
    {
        world.advance();
        if(!world.is_valid() || world.frame() != frame
           || !engine.frame_stats().at("converged").get<bool>())
            return 1;
        if(frame == 2)
            selected.push_back(offset);
        adjoint->select_dofs(frame, host_buffer<IndexT>(selected));
    }
    recording->no_grad();

    vector<Float> output(1), gradient(1);
    adjoint->receive_dofs(host_buffer<Float>(output));
    vector<Float> seed{output[0] - 0.07};  // dL/dy for L = (y - 0.07)^2 / 2
    adjoint->compute_dLdP(host_buffer<Float>(gradient), host_buffer<Float>(seed));
    std::cout << "x = " << output[0] << ", dL/dP = " << gradient[0] << '\n';
    return std::abs(output[0] - 0.02) < 1e-10 && std::abs(gradient[0] + 0.002) < 1e-10 ? 0 : 1;
}

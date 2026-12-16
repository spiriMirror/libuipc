#include <contact_system/adaptive_contact_parameter_reporter.h>
#include <uipc/builtin/constants.h>
#include <contact_system/global_contact_manager.h>
#include <global_geometry/global_vertex_manager.h>
#include <global_geometry/global_simplicial_surface_manager.h>
#include <uipc/common/zip.h>
#include <uipc/common/enumerate.h>
#include <linear_system/global_linear_system.h>
#include <cuda_tool/linear_reduction.h>
#include <contact_system/contact_models/codim_ipc_contact_function.h>
#include <cuda_tool/cub.h>

namespace uipc::backend::cuda
{
namespace
{
    __global__ void do_init_kernel(cuda_tool::BufferView<Vector2i> adaptive_topos,
                                   cuda_tool::Dense2D<ContactCoeff> contact_tabular,
                                   int n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        Vector2i topo  = adaptive_topos(I);
        auto&    coefL = contact_tabular(topo.x(), topo.y());
        auto&    coefR = contact_tabular(topo.y(), topo.x());
        coefL.kappa    = 1.0;
        coefR.kappa    = 1.0;
    }

    __global__ void do_compute_parameters_kernel(cuda_tool::BufferView<Vector2i> adaptive_topos,
                                                 cuda_tool::Dense2D<ContactCoeff> contact_tabular,
                                                 Float new_kappa,
                                                 int   n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        Vector2i topo  = adaptive_topos(I);
        auto&    coefL = contact_tabular(topo.x(), topo.y());
        auto&    coefR = contact_tabular(topo.y(), topo.x());

        coefL.kappa = new_kappa;
        coefR.kappa = new_kappa;
    }
}  // namespace

// ref: https://github.com/KemengHuang/Stiff-GIPC
class GIPCAdaptiveParameterStrategy : public AdaptiveContactParameterReporter
{
  public:
    using AdaptiveContactParameterReporter::AdaptiveContactParameterReporter;

    SimSystemSlot<GlobalContactManager>           contact_manager;
    SimSystemSlot<GlobalVertexManager>            vertex_manager;
    SimSystemSlot<GlobalSimplicialSurfaceManager> surface_manager;
    SimSystemSlot<GlobalLinearSystem>             linear_system;
    SimSystemSlot<GlobalDyTopoEffectManager>      dytopo_effect_manager;

    std::vector<IndexT>                        h_adaptive_kappa_index;
    cuda_tool::DeviceBuffer<Vector2i>          adaptive_topos;
    S<cuda_tool::DeviceBuffer2D<ContactCoeff>> test_contact_tabular;

    Float min_kappa  = 0.0;
    Float init_kappa = 0.0;
    Float max_kappa  = 0.0;
    Float new_kappa  = 0.0;

    void do_build(BuildInfo& info) override
    {
        auto scene = world().scene();
        {
            auto kappas = scene.contact_tabular().contact_models().find<Float>("resistance");
            auto kappa_view      = kappas->view();
            auto found_min_kappa = std::ranges::min(kappa_view);
            if(found_min_kappa >= 0.0)
                throw SimSystemException{"No Adaptive Kappa is detected"};
        }

        contact_manager       = require<GlobalContactManager>();
        vertex_manager        = require<GlobalVertexManager>();
        surface_manager       = require<GlobalSimplicialSurfaceManager>();
        linear_system         = require<GlobalLinearSystem>();
        dytopo_effect_manager = require<GlobalDyTopoEffectManager>();

        min_kappa = scene.config().find<Float>("contact/adaptive/min_kappa")->view()[0];
        init_kappa =
            scene.config().find<Float>("contact/adaptive/init_kappa")->view()[0];
        max_kappa = scene.config().find<Float>("contact/adaptive/max_kappa")->view()[0];

        on_write_scene([this] { write_scene(); });
    }


    virtual void do_init(InitInfo& info) override
    {
        auto scene          = world().scene();
        auto N              = scene.contact_tabular().element_count();
        auto contact_models = scene.contact_tabular().contact_models();
        auto kappas         = contact_models.find<Float>("resistance");
        auto topos          = contact_models.find<Vector2i>("topo");

        auto kappa_view = kappas->view();
        auto topo_view  = topos->view();

        std::vector<Vector2i> h_adaptive_topos;
        h_adaptive_kappa_index.clear();
        h_adaptive_kappa_index.reserve(topos->size());

        // Mirror GlobalContactManager::_build_contact_tabular:
        // pairs not explicitly overridden inherit default_model's kappa.
        const bool default_is_adaptive =
            scene.contact_tabular().default_model_is_user_set()
            && !kappa_view.empty() && kappa_view[0] < 0.0;
        std::vector<uint8_t> is_adaptive(N * N, default_is_adaptive ? 1 : 0);

        for(auto [i, topo] : uipc::enumerate(topo_view))
        {
            const bool entry_adaptive =
                (i == 0) ? default_is_adaptive : (kappa_view[i] < 0.0);
            if(entry_adaptive)
                h_adaptive_kappa_index.push_back(static_cast<IndexT>(i));

            const SizeT x          = static_cast<SizeT>(topo.x());
            const SizeT y          = static_cast<SizeT>(topo.y());
            is_adaptive[x * N + y] = entry_adaptive ? 1 : 0;
            is_adaptive[y * N + x] = entry_adaptive ? 1 : 0;
        }

        h_adaptive_topos.reserve(N * (N + 1) / 2);
        for(SizeT i = 0; i < N; ++i)
        {
            for(SizeT j = i; j < N; ++j)
            {
                if(is_adaptive[i * N + j])
                    h_adaptive_topos.push_back(
                        Vector2i{static_cast<IndexT>(i), static_cast<IndexT>(j)});
            }
        }

        adaptive_topos.copy_from(h_adaptive_topos);

        // initialize test contact tabular
        // non-adaptive kappa to 0.0 (don't contribute)
        // adaptive kappa to 1.0 (contribute)

        test_contact_tabular =
            std::make_shared<cuda_tool::DeviceBuffer2D<ContactCoeff>>();
        test_contact_tabular->resize({N, N});
        test_contact_tabular->fill(ContactCoeff{0.0f});

        using namespace cuda_tool;
        if(adaptive_topos.size() > 0)
        {
            do_init_kernel<<<cuda_tool::best_grid_dim((int)adaptive_topos.size(), do_init_kernel), cuda_tool::best_block_dim(do_init_kernel), 0, nullptr>>>(
                adaptive_topos.viewer(),
                test_contact_tabular->viewer(),
                (int)adaptive_topos.size());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }

        //auto             d_hats = vertex_manager->d_hats();
        //DeviceVar<Float> min_d_hat;
        //DeviceReduce().Min(d_hats.data(), min_d_hat.data(), d_hats.size());
    }

    cuda_tool::DeviceDenseVector<Float> contact_gradient;
    cuda_tool::DeviceDenseVector<Float> non_contact_gradient;

    void compute_gradient(AdaptiveParameterInfo& info)
    {
        // set a test contact tabular
        auto original_contact_tabular = info.exchange_contact_tabular(test_contact_tabular);

        auto _compute_gradient = [this](EnergyComponentFlags flags,
                                        cuda_tool::DenseVectorView<Float> gradient)
        {
            // 1. Compute dytopo effect
            GlobalDyTopoEffectManager::ComputeDyTopoEffectInfo dytopo_effect_info;
            dytopo_effect_info.component_flags(flags);
            dytopo_effect_info.gradient_only(true);
            dytopo_effect_manager->compute_dytopo_effect(dytopo_effect_info);

            // 2. Compute the gradient
            GlobalLinearSystem::ComputeGradientInfo grad_info;
            grad_info.buffer_view(gradient);
            grad_info.flags(flags);
            linear_system->compute_gradient(grad_info);
        };

        contact_gradient.resize(linear_system->dof_count());
        non_contact_gradient.resize(linear_system->dof_count());

        // compute contact gradient
        _compute_gradient(EnergyComponentFlags::Contact, contact_gradient);
        // compute non-contact gradient
        _compute_gradient(EnergyComponentFlags::Complement, non_contact_gradient);


        // recover original contact tabular
        info.exchange_contact_tabular(original_contact_tabular);
    }

    virtual void do_compute_parameters(AdaptiveParameterInfo& info) override
    {

        using namespace cuda_tool;
        using namespace sym::codim_ipc_contact;

        compute_gradient(info);

        std::vector<Float> h_contact_gradient;
        contact_gradient.copy_to(h_contact_gradient);

        std::vector<Float> h_non_contact_gradient;
        non_contact_gradient.copy_to(h_non_contact_gradient);

        auto& ctx = linear_system->ctx();

        Float contact2 = ctx.dot(contact_gradient.cview(), contact_gradient.cview());
        Float proj = ctx.dot(contact_gradient.cview(), non_contact_gradient.cview());

        // 1. No contact contribution -> keep initial kappa
        Float proj_kappa = (contact2 == 0.0) ? init_kappa : -proj / contact2;

        // 2. Clamp to the scene-adaptive corridor when the manager computed
        //    one (Stiff-GIPC suggestKappa/upperBoundKappa); config min/max
        //    are only the fallback
        Float lo = contact_manager->kappa_lower_bound();
        Float hi = contact_manager->kappa_upper_bound();
        if(lo <= 0.0)
            lo = min_kappa;
        if(hi <= 0.0)
            hi = max_kappa;
        new_kappa = std::clamp(proj_kappa, lo, hi);

        logger::info(R"(Adaptive Contact Parameter: > Kappa = {:e}
* ProjKappa = {:e}, Contact^2 = {:e}, Contact.NonContact = {:e}
* LoBound = {:e}, InitKappa={:e}, HiBound = {:e})",
                     new_kappa,
                     proj_kappa,
                     contact2,
                     proj,
                     lo,
                     init_kappa,
                     hi);

        if(adaptive_topos.size() > 0)
        {
            do_compute_parameters_kernel<<<
                cuda_tool::best_grid_dim((int)adaptive_topos.size(), do_compute_parameters_kernel),
                cuda_tool::best_block_dim(do_compute_parameters_kernel),
                0,
                nullptr>>>(adaptive_topos.viewer(),
                           info.contact_tabular().viewer(),
                           new_kappa,
                           (int)adaptive_topos.size());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    vector<Float> h_kappas;

    void write_scene()
    {
        auto scene = world().scene();
        auto kappa = scene.contact_tabular().contact_models().find<Float>("resistance");
        auto kappa_view = view(*kappa);
        for(auto index : h_adaptive_kappa_index)
            kappa_view[index] = new_kappa;
    }
};

REGISTER_SIM_SYSTEM(GIPCAdaptiveParameterStrategy);
}  // namespace uipc::backend::cuda

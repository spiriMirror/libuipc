#include <affine_body/affine_body_dynamics.h>
#include <affine_body/constraints/affine_body_external_body_force_constraint.h>
#include <diff_sim/adjoint_method_replayer.h>
#include <diff_sim/frame_history.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <finite_element/constraints/finite_element_external_vertex_force_constraint.h>
#include <finite_element/finite_element_method.h>
#include <uipc/builtin/attribute_name.h>

namespace uipc::backend::cuda
{
namespace
{
    template <int N>
    __global__ void external_force_parameter_products(
        cuda_tool::CBufferView<IndexT>            active,
        cuda_tool::CBufferView<Vector<IndexT, N>> bindings,
        cuda_tool::CBufferView<IndexT>            skip_kinetic,
        cuda_tool::CBufferView<Float>             masses,
        cuda_tool::CDenseVectorView<Float>        adjoint,
        cuda_tool::BufferView<Float>              gradient,
        IndexT                                    offset,
        Float                                     dt_squared)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= active.size())
            return;
        const auto entity = active(i);
        if(skip_kinetic.size() > 0 && skip_kinetic(entity))
            return;
        if(masses.size() > 0 && masses(entity) <= Float{0})
            return;
        const auto ids = bindings(entity);
        // The inertia metric cancels the inverse mass in the predictor:
        // partial g / partial applied force = -dt^2 I on the free DoFs.
        for(int axis = 0; axis < N; ++axis)
            if(ids(axis) >= 0)
                cuda_tool::atomic_add(&gradient(ids(axis)),
                                      dt_squared * adjoint(offset + N * entity + axis));
    }
}  // namespace

template <bool Affine>
class ExternalForceAdjoint final : public AdjointMethodReplayer
{
  public:
    using AdjointMethodReplayer::AdjointMethodReplayer;

  private:
    using Model = std::conditional_t<Affine, AffineBodyDynamics, FiniteElementMethod>;
    using Force = std::conditional_t<Affine, AffineBodyExternalBodyForceConstraint, FiniteElementExternalVertexForceConstraint>;
    static constexpr int N = Affine ? 12 : 3;
    using Indices          = Vector<IndexT, N>;

    void do_build(BuildInfo&) override
    {
        m_model    = &this->template require<Model>();
        m_force    = &this->template require<Force>();
        auto& diff = this->template require<GlobalDiffSimManager>();
        diff.on_initialize(this, [this] { init(); });
        diff.on_adjoint_product(this,
                                [this](const auto& info) { accumulate(info); });
    }

    void init()
    {
        auto scene       = world().scene();
        m_dt             = scene.dt();
        const auto count = [&]
        {
            if constexpr(Affine)
                return m_model->qs().size();
            else
                return m_model->xs().size();
        }();
        vector<Indices> host;
        for(const auto& slot : scene.geometries())
        {
            auto* sc = slot->geometry().template as<geometry::SimplicialComplex>();
            if(!sc)
                continue;
            auto offset = sc->meta().template find<IndexT>(
                Affine ? builtin::backend_abd_body_offset : builtin::backend_fem_vertex_offset);
            if(!offset)
                continue;
            auto uids = sc->meta().template find<VectorXu64>(builtin::constraint_uids);
            if(!uids || !(uids->view()[0].array() == Force::UID).any())
                continue;
            auto attributes = [&]()
            {
                if constexpr(Affine)
                    return sc->instances();
                else
                    return sc->vertices();
            }();
            auto selected = std::move(attributes).template find<Indices>("diff/external_force");
            if(!selected)
                continue;
            const auto ids = selected->view();
            if(std::ranges::none_of(
                   ids, [](const auto& p) { return p.maxCoeff() >= 0; }))
                continue;
            if(host.empty())
                host.resize(count, Indices::Constant(-1));
            std::ranges::copy(ids, host.begin() + offset->view()[0]);
        }
        m_indices.copy_from(host);
    }

    void do_record(RecordInfo& info) override
    {
        if(!m_indices.size())
            return;
        if constexpr(Affine)
            m_active.record(info.frame(), m_force->body_ids());
        else
            m_active.record(info.frame(), m_force->vertex_ids());
    }
    void do_replay(ReplayInfo&) override {}
    void do_capture_live() override {}
    void do_restore_live() override {}
    void do_clear() override { m_active.clear(); }

    void accumulate(const GlobalDiffSimManager::AdjointProductInfo& info)
    {
        if(!m_indices.size())
            return;
        const auto active = m_active.at(info.frame);
        if(!active.size())
            return;
        cuda_tool::CBufferView<IndexT> skip_kinetic;
        cuda_tool::CBufferView<Float>  masses;
        if constexpr(Affine)
            skip_kinetic = m_model->body_external_kinetic();
        else
            masses = m_model->masses();
        auto k = external_force_parameter_products<N>;
        k<<<cuda_tool::best_grid_dim(active.size(), k), cuda_tool::best_block_dim(k)>>>(
            active,
            m_indices.cview(),
            skip_kinetic,
            masses,
            info.adjoint,
            info.parameter_gradient,
            m_model->dof_offset(info.frame),
            m_dt * m_dt);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    Model*                           m_model = nullptr;
    Force*                           m_force = nullptr;
    Float                            m_dt    = 0;
    cuda_tool::DeviceBuffer<Indices> m_indices;
    FrameHistory<IndexT>             m_active;
};

using FEMExternalForceAdjoint = ExternalForceAdjoint<false>;
using ABDExternalForceAdjoint = ExternalForceAdjoint<true>;
REGISTER_SIM_SYSTEM(FEMExternalForceAdjoint);
REGISTER_SIM_SYSTEM(ABDExternalForceAdjoint);
}  // namespace uipc::backend::cuda

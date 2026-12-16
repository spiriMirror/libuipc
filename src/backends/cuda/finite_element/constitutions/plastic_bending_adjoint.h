#pragma once
#include <diff_sim/adjoint_method_replayer.h>
#include <diff_sim/frame_history.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <finite_element/fem_diff_sim_manager.h>
#include <finite_element/finite_element_method.h>
#include <finite_element/constitutions/strain_plastic_discrete_shell_bending_function.h>
#include <finite_element/constitutions/stress_plastic_discrete_shell_bending_function.h>
#include <finite_element/constitutions/shell_parameter_derivatives.h>
#include <cmath>

namespace uipc::backend::cuda::plastic_bending_diff
{
namespace Strain = sym::strain_plastic_discrete_shell_bending;
namespace Stress = sym::stress_plastic_discrete_shell_bending;

namespace
{
    struct HingeInput
    {
        cuda_tool::CBufferView<Vector4i> stencils;
        cuda_tool::CBufferView<Vector3i> material_indices, rest_indices;
        cuda_tool::CBufferView<Vector3>  xs, rest;
        cuda_tool::CBufferView<Float>    kappa, yield, hardening, angle_bar,
            length, height, volume;
    };

    __device__ void add_parameter(cuda_tool::BufferView<Float> gradient, IndexT i, Float value)
    {
        if(i >= 0)
            cuda_tool::atomic_add(&gradient(i), value);
    }

    // The native hinge metric is L/h = 3 L^2/(A_left + A_right).
    // The outer volume weight is identically one for both plastic laws.
    __device__ void add_rest_parameters(cuda_tool::BufferView<Float> gradient,
                                        const HingeInput&            input,
                                        const Vector4i&              stencil,
                                        Float                        length,
                                        Float                        metric,
                                        Float metric_seed,
                                        Float initial_angle_seed)
    {
        if(metric_seed == 0 && initial_angle_seed == 0)
            return;
        bool selected = false;
        for(int j = 0; j < 4; ++j)
            selected |= input.rest_indices(stencil(j)).maxCoeff() >= 0;
        if(!selected)
            return;
        const Vector3 a          = input.rest(stencil(0));
        const Vector3 b          = input.rest(stencil(1));
        const Vector3 c          = input.rest(stencil(2));
        const Vector3 d          = input.rest(stencil(3));
        Vector12      angle_grad = Vector12::Zero();
        if(initial_angle_seed != 0)
            dihedral_angle_gradient(a, b, c, d, angle_grad);
        Vector12 metric_grad = Vector12::Zero();
        if(metric_seed != 0)
        {
            const Vector3 edge = (c - b) / length;
            Vector9       first, second;
            first << a, b, c;
            second << d, c, b;
            const Vector9 da = shell_diff::area_gradient(first);
            const Vector9 db = shell_diff::area_gradient(second);
            Vector12      dA;
            dA << da.segment<3>(0), da.segment<3>(3) + db.segment<3>(6),
                da.segment<3>(6) + db.segment<3>(3), db.segment<3>(0);
            const Float area = 3 * length * length / metric;
            metric_grad      = -(metric / area) * dA;
            metric_grad.segment<3>(3) -= (2 * metric / length) * edge;
            metric_grad.segment<3>(6) += (2 * metric / length) * edge;
        }
        for(int j = 0; j < 4; ++j)
            for(int axis = 0; axis < 3; ++axis)
            {
                const int row = 3 * j + axis;
                add_parameter(gradient,
                              input.rest_indices(stencil(j))(axis),
                              metric_seed * metric_grad(row)
                                  + initial_angle_seed * angle_grad(row));
            }
    }

    template <bool IsStress>
    __global__ void plastic_update_rhs_kernel(HingeInput input,
                                              IndexT     dof_offset,
                                              cuda_tool::BufferView<Vector2> carry,
                                              cuda_tool::DenseVectorView<Float> rhs,
                                              cuda_tool::BufferView<Float> gradient)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= input.stencils.size())
            return;
        const Vector2 future = carry(i);
        if(future(0) == 0 && future(1) == 0)
            return;
        const Vector4i t  = input.stencils(i);
        const Vector3  x0 = input.xs(t(0)), x1 = input.xs(t(1));
        const Vector3  x2 = input.xs(t(2)), x3 = input.xs(t(3));
        const Float    metric    = input.length(i) / input.height(i);
        Float          a         = input.angle_bar(i);
        Float          y         = input.yield(i);
        const Float    initial_y = y;
        const Float    h         = input.hardening(i);
        const Float    k         = input.kappa(i);
        Float          theta, delta;
        Float          c = 1;
        bool           updated;
        if constexpr(IsStress)
        {
            if(!Stress::try_angle_delta(x0, x1, x2, x3, a, theta, delta))
                return;
            c       = 2 * k * input.length(i) / input.height(i);
            updated = Stress::update_plastic_state(
                theta, a, y, h, k, input.length(i), input.height(i));
        }
        else
        {
            if(!Strain::try_angle_delta(x0, x1, x2, x3, a, theta, delta))
                return;
            updated = Strain::update_plastic_state(theta, a, y, h);
        }
        if(!updated)
            return;  // Unchanged state: identity pullback.

        // For a yielded hinge, z = |theta-a| - y/c,
        // (a_next, y_next) = (a + sign(delta)*z, y + h*z).
        // Evaluate the native branch on the restored state, including its write threshold.
        const Float z          = std::abs(delta) - initial_y / c;
        const Float s          = delta >= 0 ? Float{1} : Float{-1};
        const Float z_bar      = s * future(0) + h * future(1);
        const Float theta_seed = s * z_bar;
        Vector12    theta_grad;
        dihedral_angle_gradient(x0, x1, x2, x3, theta_grad);
        for(int j = 0; j < 4; ++j)
            for(int axis = 0; axis < 3; ++axis)
                cuda_tool::atomic_add(&rhs(dof_offset + 3 * t(j) + axis),
                                      theta_seed * theta_grad(3 * j + axis));
        carry(i)     = Vector2{future(0) - theta_seed, future(1) - z_bar / c};
        const auto p = input.material_indices(i);
        add_parameter(gradient, p(2), future(1) * z);
        if constexpr(IsStress)
        {
            const Float c_bar = z_bar * (initial_y / c) / c;
            add_parameter(gradient, p(0), c_bar * 2 * metric);
            add_rest_parameters(gradient, input, t, input.length(i), metric, c_bar * 2 * k, 0);
        }
    }

    template <bool IsStress>
    __global__ void plastic_force_products_kernel(HingeInput input,
                                                  IndexT     dof_offset,
                                                  Float      dt,
                                                  bool       first_frame,
                                                  cuda_tool::CDenseVectorView<Float> adjoint,
                                                  cuda_tool::BufferView<Vector2> carry,
                                                  cuda_tool::BufferView<Float> gradient)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= input.stencils.size())
            return;
        const Vector4i t  = input.stencils(i);
        const Vector3  x0 = input.xs(t(0)), x1 = input.xs(t(1));
        const Vector3  x2 = input.xs(t(2)), x3 = input.xs(t(3));
        const Float    k      = input.kappa(i);
        const Float    a      = input.angle_bar(i);
        const Float    y      = input.yield(i);
        const Float    metric = input.length(i) / input.height(i);
        Float          theta, delta;
        bool           valid;
        bool           elastic = true;
        if constexpr(IsStress)
        {
            valid = Stress::try_angle_delta(x0, x1, x2, x3, a, theta, delta);
            Float energy, slope, stiffness;
            if(valid)
                valid = Stress::augmented_response_from_angle_delta(
                    delta, k, input.length(i), input.height(i), y, energy, slope, stiffness);
            if(valid)
                elastic = std::abs(delta)
                          <= y / (2 * (k * input.length(i) / input.height(i)));
        }
        else
            valid = Strain::try_angle_delta(x0, x1, x2, x3, a, theta, delta);
        const auto p           = input.material_indices(i);
        Vector2    prior       = carry(i);
        Float      metric_seed = 0;
        if(valid)
        {
            Vector12 theta_grad;
            dihedral_angle_gradient(x0, x1, x2, x3, theta_grad);
            Float contract = 0;
            for(int j = 0; j < 4; ++j)
                for(int axis = 0; axis < 3; ++axis)
                    contract += theta_grad(3 * j + axis)
                                * adjoint(dof_offset + 3 * t(j) + axis);
            contract *= -input.volume(i) * dt * dt;
            if(elastic)
            {
                add_parameter(gradient, p(0), contract * 2 * metric * delta);
                prior(0) -= contract * 2 * k * metric;
                metric_seed = contract * 2 * k * delta;
            }
            else
                prior(1) += contract * (delta >= 0 ? Float{1} : Float{-1});
        }
        carry(i) = prior;
        if(first_frame)
            add_parameter(gradient, p(1), prior(1));
        add_rest_parameters(gradient,
                            input,
                            t,
                            input.length(i),
                            metric,
                            metric_seed,
                            first_frame ? prior(0) : Float{0});
    }

    __global__ void update_plastic_parameters_kernel(
        cuda_tool::CBufferView<Vector4i> stencils,
        cuda_tool::CBufferView<Vector3i> material_indices,
        cuda_tool::CBufferView<Vector3i> rest_indices,
        cuda_tool::CBufferView<Vector3>  rest,
        cuda_tool::CBufferView<Float>    parameters,
        cuda_tool::BufferView<Float>     kappa,
        cuda_tool::BufferView<Float>     yield,
        cuda_tool::BufferView<Float>     hardening,
        cuda_tool::BufferView<Float>     angle,
        cuda_tool::BufferView<Float>     length,
        cuda_tool::BufferView<Float>     height,
        cuda_tool::BufferView<Float>     volume)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= stencils.size())
            return;
        const auto p = material_indices(i);
        if(p(0) >= 0)
            kappa(i) = parameters(p(0));
        if(p(1) >= 0)
            yield(i) = parameters(p(1));
        if(p(2) >= 0)
            hardening(i) = parameters(p(2));
        const Vector4i t = stencils(i);
        for(int j = 0; j < 4; ++j)
            if(rest_indices(t(j)).maxCoeff() >= 0)
            {
                detail::compute_discrete_shell_bending_reference(length(i),
                                                                 height(i),
                                                                 angle(i),
                                                                 volume(i),
                                                                 rest(t(0)),
                                                                 rest(t(1)),
                                                                 rest(t(2)),
                                                                 rest(t(3)));
                break;
            }
    }
}  // namespace

template <class Owner, bool IsStress>
class Replayer : public AdjointMethodReplayer
{
  public:
    using AdjointMethodReplayer::AdjointMethodReplayer;

  private:
    void do_build(BuildInfo&) override
    {
        m_owner = &this->template require<Owner>();
        m_diff  = &this->template require<GlobalDiffSimManager>();
        m_fem   = &this->template require<FiniteElementMethod>();
        m_rest  = &this->template require<FEMDiffSimManager>();
        m_diff->on_initialize(this, [this] { initialize(); });
        m_diff->on_parm_validate(this,
                                 [this](GlobalDiffSimManager::DiffParmUpdateInfo&)
                                 { validate(); });
        m_diff->on_parm_update(this,
                               [this](GlobalDiffSimManager::DiffParmUpdateInfo& info)
                               { update(info.parameters()); });
        m_diff->on_adjoint_rhs(this,
                               [this](const GlobalDiffSimManager::AdjointRhsInfo& info)
                               { update_rhs(info); });
        m_diff->on_adjoint_product(this,
                                   [this](const GlobalDiffSimManager::AdjointProductInfo& info)
                                   { contract(info); });
    }

    void initialize()
    {
        UIPC_ASSERT(m_owner->h_diff_parameters.size() == m_owner->stencils.size(),
                    "Plastic hinge parameter layout does not match the mechanical stencils");
        validate();
        m_material_indices.copy_from(m_owner->h_diff_parameters);
        for(const auto& p : m_owner->h_diff_parameters)
            m_has_material |= p.maxCoeff() >= 0;
    }

    void validate()
    {
        const auto values = this->world().scene().diff_sim().parameters().view();
        for(const auto& p : m_owner->h_diff_parameters)
            for(int j = 0; j < 3; ++j)
                if(p(j) >= 0)
                {
                    UIPC_ASSERT_THROW(static_cast<SizeT>(p(j)) < values.size(),
                                      "Plastic bending parameter index is out of range");
                    const Float value = values[p(j)];
                    UIPC_ASSERT_THROW(std::isfinite(value)
                                          && (IsStress && j == 0 ? value > 0 : value >= 0),
                                      "Plastic bending parameters must be finite and nonnegative; stress-plastic stiffness must be positive");
                }
    }

    HingeInput input() const
    {
        return {m_owner->stencils.cview(),
                m_material_indices.cview(),
                m_rest->rest_parameter_indices(),
                m_fem->xs(),
                m_fem->x_bars(),
                m_owner->bending_stiffnesses.cview(),
                m_owner->yield_values().cview(),
                m_owner->hardening_moduli.cview(),
                m_owner->theta_bars.cview(),
                m_owner->rest_lengths.cview(),
                m_owner->h_bars.cview(),
                m_owner->V_bars.cview()};
    }

    void update(cuda_tool::CBufferView<Float> parameters)
    {
        const auto n = m_owner->stencils.size();
        if(!n || (!m_has_material && !m_rest->has_rest_parameters()))
            return;
        auto kernel = update_plastic_parameters_kernel;
        kernel<<<cuda_tool::best_grid_dim(n, kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_owner->stencils.cview(),
            m_material_indices.cview(),
            m_rest->rest_parameter_indices(),
            m_fem->x_bars(),
            parameters,
            m_owner->bending_stiffnesses.view(),
            m_owner->yield_values().view(),
            m_owner->hardening_moduli.view(),
            m_owner->theta_bars.view(),
            m_owner->rest_lengths.view(),
            m_owner->h_bars.view(),
            m_owner->V_bars.view());
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    void update_rhs(const GlobalDiffSimManager::AdjointRhsInfo& info)
    {
        const auto n = m_owner->stencils.size();
        if(!n || info.frame == m_last_frame)
            return;  // The loss has no direct seed for the final plastic state.
        auto kernel = plastic_update_rhs_kernel<IsStress>;
        kernel<<<cuda_tool::best_grid_dim(n, kernel), cuda_tool::best_block_dim(kernel)>>>(
            input(),
            m_diff->dof_offset(info.frame) + m_fem->dof_offset(info.frame),
            m_carry.view(),
            info.trajectory_rhs,
            info.parameter_gradient);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    void contract(const GlobalDiffSimManager::AdjointProductInfo& info)
    {
        const auto n = m_owner->stencils.size();
        if(!n)
            return;
        const Float dt     = this->world().scene().dt();
        auto        kernel = plastic_force_products_kernel<IsStress>;
        kernel<<<cuda_tool::best_grid_dim(n, kernel), cuda_tool::best_block_dim(kernel)>>>(
            input(),
            m_fem->dof_offset(info.frame),
            dt,
            info.frame == 1,
            info.adjoint,
            m_carry.view(),
            info.parameter_gradient);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    void do_record(RecordInfo& info) override
    {
        m_angles.record(info.frame(), m_owner->theta_bars.cview());
        m_yields.record(info.frame(), m_owner->yield_values().cview());
        m_last_frame = info.frame();
    }
    void do_replay(ReplayInfo& info) override
    {
        m_angles.restore(info.frame(), m_owner->theta_bars.view());
        m_yields.restore(info.frame(), m_owner->yield_values().view());
    }
    void do_clear() override
    {
        m_angles.clear();
        m_yields.clear();
        m_last_frame = 0;
    }
    void do_capture_live() override
    {
        m_angles.capture_live(m_owner->theta_bars.cview());
        m_yields.capture_live(m_owner->yield_values().cview());
        m_carry.resize_discard(m_owner->stencils.size());
        m_carry.view().fill(Vector2{0, 0});
    }
    void do_restore_live() override
    {
        m_angles.restore_live(m_owner->theta_bars.view());
        m_yields.restore_live(m_owner->yield_values().view());
    }

    Owner*                            m_owner = nullptr;
    GlobalDiffSimManager*             m_diff  = nullptr;
    FiniteElementMethod*              m_fem   = nullptr;
    FEMDiffSimManager*                m_rest  = nullptr;
    FrameHistory<Float>               m_angles, m_yields;
    cuda_tool::DeviceBuffer<Vector3i> m_material_indices;
    cuda_tool::DeviceBuffer<Vector2>  m_carry;
    bool                              m_has_material = false;
    SizeT                             m_last_frame   = 0;
};
}  // namespace uipc::backend::cuda::plastic_bending_diff

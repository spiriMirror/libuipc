#include <diff_sim/adjoint_method_feature.h>
#include <diff_sim/adjoint_index_extent.h>
#include <diff_sim/adjoint_method.h>
#include <sim_engine.h>
#include <linear_system/global_linear_system.h>
#include <cuda_tool/cub.h>
#include <cstring>
#include <diff_sim/global_adjoint_method_replayer.h>
#include <uipc/builtin/backend_name.h>
#include <utils/auto_device_buffer_utils.h>
#include <uipc/common/log_pattern_guard.h>

namespace uipc::backend::cuda
{
AdjointMethodFeatureOverrider::AdjointMethodFeatureOverrider(AdjointMethod& am)
    : m_am{am}
{
}

U64 AdjointMethodFeatureOverrider::do_trajectory_version() const
{
    return m_am.m_impl.global_adjoint_method_replayer->trajectory_version();
}

void AdjointMethodFeatureOverrider::do_select_dofs(SizeT frame, backend::BufferView in_SDI)
{
    LogPatternGuard guard{UIPC_BACKEND_NAME};

    UIPC_ASSERT(m_am.is_valid(), "Invalid AdjointMethod SimSystem, why can it happen?");
    m_am.engine().activate_device();
    InArgBufferView SDI{m_impl.local_SDI};
    const auto      dof_count = m_am.m_impl.global_linear_system->dof_count();
    checked_adjoint_extent(m_am.m_impl.SDI.size(), in_SDI.size(), "Selected trajectory DoFs");
    if(in_SDI.backend() == builtin::none)
    {
        const auto* bytes = detail::arg_buffer_data<IndexT>(in_SDI);
        for(SizeT i = 0; i < in_SDI.size(); ++i)
        {
            IndexT index;
            std::memcpy(&index, bytes + i * in_SDI.element_stride(), sizeof(index));
            UIPC_ASSERT_THROW(index >= 0 && static_cast<SizeT>(index) < dof_count,
                              "Selected DoF {} is outside [0, {})",
                              index,
                              dof_count);
        }
    }
    auto indices = SDI(in_SDI);
    if(in_SDI.backend() == builtin::cuda && indices.size())
    {
        // Validate device-resident input before appending any trajectory data.
        m_impl.index_range.resize_discard(2);
        auto* range = m_impl.index_range.view().data();
        cuda_tool::DeviceReduce{}.Min(
            indices.data(), range, static_cast<int>(indices.size()));
        cuda_tool::DeviceReduce{}.Max(
            indices.data(), range + 1, static_cast<int>(indices.size()));
        IndexT bounds[2];
        m_impl.index_range.view().copy_to(bounds);
        UIPC_ASSERT_THROW(bounds[0] >= 0 && static_cast<SizeT>(bounds[1]) < dof_count,
                          "Selected DoF range [{}, {}] is outside [0, {})",
                          bounds[0],
                          bounds[1],
                          dof_count);
    }
    m_am.select_dofs(frame, indices);
}

void AdjointMethodFeatureOverrider::do_receive_dofs(backend::BufferView out_dofs)
{
    LogPatternGuard guard{UIPC_BACKEND_NAME};

    UIPC_ASSERT(m_am.is_valid(), "Invalid AdjointMethod SimSystem, why can it happen?");
    m_am.engine().activate_device();
    OutArgBufferView dofs{m_impl.dofs};
    m_am.receive_dofs(dofs(out_dofs));

    dofs.commit();
}

void AdjointMethodFeatureOverrider::do_compute_dLdP(backend::BufferView out_dLdP,
                                                    backend::BufferView in_dLdX,
                                                    bool static_case)
{
    LogPatternGuard guard{UIPC_BACKEND_NAME};

    UIPC_ASSERT(m_am.is_valid(), "Invalid AdjointMethod SimSystem, why can it happen?");
    // Staging allocates device buffers before BackwardScope enters replay.
    m_am.engine().activate_device();
    OutArgBufferView dLdP{m_impl.dLdP};
    InArgBufferView  dLdX{m_impl.dLdX};
    if(static_case)
    {
        m_am.compute_dLdP_static(dLdP(out_dLdP), dLdX(in_dLdX));
    }
    else
    {
        m_am.compute_dLdP(dLdP(out_dLdP), dLdX(in_dLdX));
    }


    dLdP.commit();
}
}  // namespace uipc::backend::cuda

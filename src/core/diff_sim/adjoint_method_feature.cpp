#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/core/diff_sim.h>
#include <Eigen/Core>
#include <uipc/common/timer.h>
#include <uipc/backend/buffer_view.h>
#include <uipc/common/zip.h>
#include <uipc/backend/visitors/world_visitor.h>
#include <uipc/core/scene.h>

namespace uipc::diff_sim
{
void AdjointMethodFeatureOverrider::do_compute_dLdP(backend::BufferView out_dLdP,
                                                    backend::BufferView in_dLdX,
                                                    bool static_case)
{
    UIPC_ASSERT_THROW(!static_case, "This backend does not implement single-step sensitivities");
    do_compute_dLdP(out_dLdP, in_dLdX);
}

AdjointMethodFeature::AdjointMethodFeature(S<AdjointMethodFeatureOverrider> overrider)
    : m_impl{overrider}
{
    UIPC_ASSERT_THROW(overrider, "Overrider must not be null");
}

std::string_view AdjointMethodFeature::get_name() const
{
    return FeatureName;
}

void AdjointMethodFeature::select_dofs(SizeT frame, backend::BufferView in_SDI)
{
    UIPC_ASSERT_THROW(frame >= 1, "Frame must be >= 1, but it is {}", frame);

    // The backend owns the selection cursor and resets it with physical recovery.
    m_impl->do_select_dofs(frame, in_SDI);
    ++m_selection_version;
}

void AdjointMethodFeature::receive_dofs(backend::BufferView out_Dofs)
{
    m_impl->do_receive_dofs(out_Dofs);
}

U64 AdjointMethodFeature::trajectory_version() const
{
    return m_selection_version + m_impl->do_trajectory_version();
}

void AdjointMethodFeature::compute_dLdP(backend::BufferView out_dLdP, backend::BufferView in_dLdX)
{
    compute_dLdP(out_dLdP, in_dLdX, false);
}

void AdjointMethodFeature::compute_dLdP(backend::BufferView out_dLdP,
                                        backend::BufferView in_dLdX,
                                        bool                static_case)
{
    m_impl->do_compute_dLdP(out_dLdP, in_dLdX, static_case);
}
}  // namespace uipc::diff_sim

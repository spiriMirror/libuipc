#pragma once
#include <type_define.h>
#include <uipc/core/finite_element_state_accessor_feature.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda
{
class FiniteElementMethod;
class FiniteElementVertexReporter;
class GlobalAdjointMethodReplayer;
class BDF2Flag;

class FiniteElementStateAccessorFeatureOverrider final : public core::FiniteElementStateAccessorFeatureOverrider
{
  public:
    FiniteElementStateAccessorFeatureOverrider(FiniteElementMethod& fem,
                                               FiniteElementVertexReporter& vertex_reporter,
                                               GlobalAdjointMethodReplayer* replayer,
                                               BDF2Flag* bdf2);

    SizeT get_vertex_count() override;
    void  do_copy_from(const geometry::SimplicialComplex& state_geo) override;
    void  do_copy_to(geometry::SimplicialComplex& state_geo) override;

    void do_copy_position_to(backend::BufferView buffer_view,
                             IndexT              vertex_offset,
                             SizeT               vertex_count) override;
    void do_copy_velocity_to(backend::BufferView buffer_view,
                             IndexT              vertex_offset,
                             SizeT               vertex_count) override;

  private:
    FiniteElementMethod&         m_fem;
    FiniteElementVertexReporter& m_vertex_reporter;
    GlobalAdjointMethodReplayer* m_replayer;
    BDF2Flag*                    m_bdf2;
};
}  // namespace uipc::backend::cuda

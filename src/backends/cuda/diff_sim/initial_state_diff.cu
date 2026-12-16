#include <diff_sim/initial_state_diff.h>
#include <finite_element/finite_element_method.h>
#include <finite_element/finite_element_vertex_reporter.h>
#include <affine_body/affine_body_dynamics.h>
#include <affine_body/affine_body_vertex_reporter.h>
#include <affine_body/utils.h>
#include <joint_dof_system/global_joint_dof_manager.h>
#include <uipc/builtin/attribute_name.h>

namespace uipc::backend::cuda
{
namespace
{
    __global__ void update_initial_fem_kernel(cuda_tool::CBufferView<Vector3i> indices,
                                              cuda_tool::CBufferView<Vector3> base,
                                              cuda_tool::CBufferView<Matrix3x3> maps,
                                              cuda_tool::CBufferView<Vector3> translation,
                                              cuda_tool::CBufferView<Float> parameters,
                                              cuda_tool::BufferView<Vector3> x,
                                              cuda_tool::BufferView<Vector3> previous,
                                              cuda_tool::BufferView<Vector3> predicted)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= indices.size() || indices(i).maxCoeff() < 0)
            return;
        Vector3 local = base(i);
        for(int axis = 0; axis < 3; ++axis)
            if(indices(i)(axis) >= 0)
                local(axis) = parameters(indices(i)(axis));
        x(i)        = maps(i) * local + translation(i);
        previous(i) = predicted(i) = x(i);
    }

    __global__ void update_initial_abd_kernel(cuda_tool::CBufferView<Vector12i> indices,
                                              cuda_tool::CBufferView<Float> parameters,
                                              cuda_tool::BufferView<Vector12> q,
                                              cuda_tool::BufferView<Vector12> previous,
                                              cuda_tool::BufferView<Vector12> predicted)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= indices.size() || indices(i).maxCoeff() < 0)
            return;
        Vector12 value = q(i);
        for(int axis = 0; axis < 12; ++axis)
            if(indices(i)(axis) >= 0)
                value(axis) = parameters(indices(i)(axis));
        q(i) = previous(i) = predicted(i) = value;
    }

    __global__ void initial_fem_inertia_kernel(cuda_tool::CBufferView<Vector3i> indices,
                                               cuda_tool::CBufferView<Matrix3x3> maps,
                                               cuda_tool::CBufferView<Float> masses,
                                               cuda_tool::CBufferView<IndexT> dynamic,
                                               cuda_tool::CDenseVectorView<Float> adjoint,
                                               IndexT offset,
                                               bool   first,
                                               cuda_tool::BufferView<Float> gradient)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= indices.size() || indices(i).maxCoeff() < 0)
            return;
        if(!first && !dynamic(i))
            return;
        const Vector3 value = (first ? 1 : -1) * masses(i) * maps(i).transpose()
                              * adjoint.segment<3>(offset + 3 * i).as_eigen();
        for(int axis = 0; axis < 3; ++axis)
            if(indices(i)(axis) >= 0)
                cuda_tool::atomic_add(&gradient(indices(i)(axis)), value(axis));
    }

    __global__ void initial_abd_inertia_kernel(cuda_tool::CBufferView<Vector12i> indices,
                                               cuda_tool::CBufferView<ABDJacobiDyadicMass> masses,
                                               cuda_tool::CBufferView<IndexT> dynamic,
                                               cuda_tool::CDenseVectorView<Float> adjoint,
                                               IndexT offset,
                                               bool   first,
                                               cuda_tool::BufferView<Float> gradient)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= indices.size() || indices(i).maxCoeff() < 0)
            return;
        if(!first && !dynamic(i))
            return;
        const Vector12 value = (first ? 1 : -1) * masses(i).to_mat()
                               * adjoint.segment<12>(offset + 12 * i).as_eigen();
        for(int axis = 0; axis < 12; ++axis)
            if(indices(i)(axis) >= 0)
                cuda_tool::atomic_add(&gradient(indices(i)(axis)), value(axis));
    }

    template <class V>
    void validate_initial_indices(const V& indices, SizeT count, bool fixed)
    {
        UIPC_ASSERT_THROW(indices.maxCoeff() < static_cast<IndexT>(count),
                          "Initial-state parameter index exceeds the parameter count");
        UIPC_ASSERT_THROW(indices.maxCoeff() < 0 || !fixed,
                          "Initial-position parameters require free motion DoFs; prescribed/fixed motion needs its own control derivatives");
    }
}  // namespace

REGISTER_SIM_SYSTEM(InitialStateDiff);

void InitialStateDiff::do_build()
{
    auto& manager  = require<GlobalDiffSimManager>();
    m_fem          = find<FiniteElementMethod>();
    m_fem_vertices = find<FiniteElementVertexReporter>();
    m_abd          = find<AffineBodyDynamics>();
    m_abd_vertices = find<AffineBodyVertexReporter>();
    m_joints       = find<GlobalJointDofManager>();
    // FEM initialization bakes transforms into positions. Preserve the input
    // coordinates and their map before that operation for updates and adjoints.
    const auto slots = world().scene().geometries();
    m_input_transforms.resize(slots.size(), Matrix4x4::Identity());
    m_input_positions.resize(slots.size());
    for(SizeT i = 0; i < slots.size(); ++i)
        if(auto* sc = slots[i]->geometry().as<geometry::SimplicialComplex>())
            if(sc->vertices().find<Vector3i>("diff/position"))
            {
                m_input_transforms[i] = sc->transforms().view()[0];
                const auto positions  = sc->positions().view();
                m_input_positions[i].assign(positions.begin(), positions.end());
            }
    manager.on_parm_update(this,
                           [this](GlobalDiffSimManager::DiffParmUpdateInfo& info)
                           { update(info); });
}

void InitialStateDiff::init()
{
    const auto count = world().scene().diff_sim().parameters().size();
    if(m_fem)
    {
        const auto       n = m_fem->xs().size();
        vector<Vector3i> indices(n, -Vector3i::Ones());
        vector<Vector3> base(n, Vector3::Zero()), translation(n, Vector3::Zero());
        vector<Matrix3x3> maps(n, Matrix3x3::Identity());
        bool              selected = false;
        m_fem->for_each(
            world().scene().geometries(),
            [&](const FiniteElementMethod::ForEachInfo& info, geometry::SimplicialComplex& sc)
            {
                const auto attribute = sc.vertices().find<Vector3i>("diff/position");
                if(!attribute)
                    return;
                const auto  slot      = info.geo_info().geo_slot_index;
                const auto& transform = m_input_transforms[slot];
                for(SizeT i = 0; i < attribute->size(); ++i)
                {
                    const auto v = info.geo_info().vertex_offset + i;
                    indices[v]   = attribute->view()[i];
                    validate_initial_indices(
                        indices[v], count, m_fem->m_impl.h_vertex_is_fixed[v] != 0);
                    if(!m_fem->m_impl.h_fixed_dofs.empty())
                        for(int coordinate = 0; coordinate < 3; ++coordinate)
                        {
                            const IndexT parameter = indices[v](coordinate);
                            if(parameter < 0)
                                continue;
                            Vector3 direction = Vector3::Zero();
                            for(int column = 0; column < 3; ++column)
                                if(indices[v](column) == parameter)
                                    direction += transform.block<3, 1>(0, column);
                            for(int axis = 0; axis < 3; ++axis)
                                UIPC_ASSERT_THROW(
                                    !m_fem->m_impl.h_fixed_dofs[v](axis)
                                        || std::abs(direction(axis))
                                               <= 1e-14 * direction.norm(),
                                    "Initial-position parameter {} changes fixed FEM coordinate {} of vertex {}",
                                    parameter,
                                    axis,
                                    v);
                        }
                    selected |= indices[v].maxCoeff() >= 0;
                    base[v]        = m_input_positions[slot][i];
                    maps[v]        = transform.block<3, 3>(0, 0);
                    translation[v] = transform.block<3, 1>(0, 3);
                }
            });
        if(selected)
        {
            m_fem_indices.copy_from(indices);
            m_fem_base.copy_from(base);
            m_fem_maps.copy_from(maps);
            m_fem_translation.copy_from(translation);
        }
    }
    if(m_abd)
    {
        vector<Vector12i> indices(m_abd->qs().size(), -Vector12i::Ones());
        vector<IndexT>    fixed(indices.size()), external(indices.size());
        m_abd->body_is_fixed().copy_to(fixed.data());
        m_abd->body_external_kinetic().copy_to(external.data());
        CUDA_TOOL_CHECK(cudaStreamSynchronize(cuda_tool::default_stream()));
        bool selected = false;
        m_abd->for_each(
            world().scene().geometries(),
            [&](const AffineBodyDynamics::ForEachInfo& info, geometry::SimplicialComplex& sc)
            {
                const auto attribute = sc.instances().find<Matrix4x4i>("diff/transform");
                if(!attribute)
                    return;
                for(SizeT i = 0; i < attribute->size(); ++i)
                {
                    const auto b = info.geo_info().body_offset + i;
                    UIPC_ASSERT_THROW(attribute->view()[i].row(3).maxCoeff() < 0,
                                      "The homogeneous transform row is not an affine motion DoF");
                    indices[b] = transform_indices_to_q(attribute->view()[i]);
                    validate_initial_indices(indices[b], count, fixed[b] || external[b]);
                    selected |= indices[b].maxCoeff() >= 0;
                }
            });
        if(selected)
            m_abd_indices.copy_from(indices);
    }
    m_input_positions.clear();
    m_input_transforms.clear();
}

void InitialStateDiff::update(GlobalDiffSimManager::DiffParmUpdateInfo& info)
{
    if(m_fem_indices.size())
    {
        auto& fem    = m_fem->m_impl;
        auto  kernel = update_initial_fem_kernel;
        kernel<<<cuda_tool::best_grid_dim(m_fem_indices.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_fem_indices.cview(),
            m_fem_base.cview(),
            m_fem_maps.cview(),
            m_fem_translation.cview(),
            info.parameters(),
            fem.xs.view(),
            fem.x_prevs.view(),
            fem.x_tildes.view());
        CUDA_TOOL_CHECK(cudaGetLastError());
        m_fem_vertices->request_attribute_update();
    }
    if(m_abd_indices.size())
    {
        auto& abd    = m_abd->m_impl;
        auto  kernel = update_initial_abd_kernel;
        kernel<<<cuda_tool::best_grid_dim(m_abd_indices.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_abd_indices.cview(),
            info.parameters(),
            abd.body_id_to_q.view(),
            abd.body_id_to_q_prev.view(),
            abd.body_id_to_q_tilde.view());
        CUDA_TOOL_CHECK(cudaGetLastError());
        m_abd_vertices->request_attribute_update();
        // Passive targets and angle unwrapping must start from the updated q0.
        if(m_joints)
            m_joints->update_dof_attributes();
    }
}

void InitialStateDiff::accumulate_inertia(SizeT frame,
                                          cuda_tool::CDenseVectorView<Float> adjoint,
                                          cuda_tool::BufferView<Float> gradient)
{
    if(frame > 2)
        return;
    if(m_fem_indices.size())
    {
        auto kernel = initial_fem_inertia_kernel;
        kernel<<<cuda_tool::best_grid_dim(m_fem_indices.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_fem_indices.cview(),
            m_fem_maps.cview(),
            m_fem->masses(),
            m_fem->is_dynamic(),
            adjoint,
            m_fem->dof_offset(frame),
            frame == 1,
            gradient);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    if(m_abd_indices.size())
    {
        auto kernel = initial_abd_inertia_kernel;
        kernel<<<cuda_tool::best_grid_dim(m_abd_indices.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_abd_indices.cview(),
            m_abd->body_masses(),
            m_abd->body_is_dynamic(),
            adjoint,
            m_abd->dof_offset(frame),
            frame == 1,
            gradient);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}
}  // namespace uipc::backend::cuda

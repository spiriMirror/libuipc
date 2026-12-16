#include <contact_system/contact_adjoint_products.h>
#include <contact_system/global_contact_manager.h>
#include <contact_system/contact_models/friction_history_product.h>
#include <contact_system/contact_models/codim_ipc_simplex_frictional_contact_function.h>
#include <dytopo_effect_system/global_dytopo_effect_manager.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <global_geometry/global_vertex_manager.h>
#include <affine_body/affine_body_dynamics.h>
#include <affine_body/affine_body_vertex_reporter.h>
#include <affine_body/abd_diff_sim_manager.h>
#include <finite_element/finite_element_method.h>
#include <finite_element/finite_element_vertex_reporter.h>
#include <collision_detection/global_trajectory_filter.h>
#include <collision_detection/simplex_trajectory_filter.h>
#include <collision_detection/vertex_half_plane_trajectory_filter.h>
#include <implicit_geometry/half_plane.h>
#include <implicit_geometry/half_plane_vertex_reporter.h>
#include <utils/primitive_d_hat.h>
#include <utils/codim_thickness.h>
#include <diff_sim/initial_state_diff.h>
#include <finite_element/fem_diff_sim_manager.h>
#include <contact_system/contact_models/mollifier_rest_gradient.h>

namespace uipc::backend::cuda
{
namespace
{
    struct PointMaps
    {
        IndexT                            abd_vertices = 0, fem_vertices = 0;
        IndexT                            abd_dofs = 0, fem_dofs = 0;
        cuda_tool::CBufferView<ABDJacobi> jacobians;
        cuda_tool::CBufferView<IndexT>    vertex_to_body, abd_fixed, fem_fixed;
        cuda_tool::CBufferView<Vector12>  current_q, previous_q;
        cuda_tool::CBufferView<Vector3i>  rest_parameters;
        cuda_tool::CBufferView<Vector3i>  fem_rest_parameters;
        cuda_tool::CBufferView<Vector3i>  initial_fem_parameters;
        cuda_tool::CBufferView<Matrix3x3> initial_fem_maps;
        cuda_tool::CBufferView<Vector12i> initial_abd_parameters;
    };

    __device__ void add_vector(cuda_tool::BufferView<Vector3> output,
                               IndexT                         vertex,
                               const Vector3&                 value)
    {
        for(int axis = 0; axis < 3; ++axis)
            cuda_tool::atomic_add(&output(vertex)(axis), value(axis));
    }

    __global__ void ContactAdjointProducts_mollifier_rest_kernel(
        PointMaps                              maps,
        cuda_tool::CBufferView<Vector4i>       contacts,
        cuda_tool::CBuffer2DView<ContactCoeff> table,
        cuda_tool::CBufferView<IndexT>         contact_ids,
        cuda_tool::CBufferView<Vector3>        current,
        cuda_tool::CBufferView<Vector3>        rest,
        cuda_tool::CBufferView<Vector3>        mapped_adjoint,
        cuda_tool::CBufferView<Float>          d_hats,
        cuda_tool::CBufferView<Float>          thicknesses,
        cuda_tool::BufferView<Float>           gradient,
        Float                                  dt2)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= contacts.size())
            return;
        const auto           vertices = contacts(i);
        Vector12             x, reference, lambda;
        Vector4i             groups;
        Matrix<IndexT, 3, 4> indices;
        indices.setConstant(-1);
        for(int v = 0; v < 4; ++v)
        {
            const auto vertex           = vertices(v);
            x.segment<3>(3 * v)         = current(vertex);
            reference.segment<3>(3 * v) = rest(vertex);
            lambda.segment<3>(3 * v)    = mapped_adjoint(vertex);
            groups(v)                   = contact_ids(vertex);
            if(vertex >= maps.abd_vertices
               && vertex < maps.abd_vertices + maps.rest_parameters.size())
                indices.col(v) = maps.rest_parameters(vertex - maps.abd_vertices);
            if(vertex >= maps.fem_vertices
               && vertex < maps.fem_vertices + maps.fem_rest_parameters.size())
                indices.col(v) = maps.fem_rest_parameters(vertex - maps.fem_vertices);
        }
        if(indices.maxCoeff() < 0)
            return;
        const Float d_hat     = EE_d_hat(d_hats(vertices(0)),
                                     d_hats(vertices(1)),
                                     d_hats(vertices(2)),
                                     d_hats(vertices(3)));
        const Float thickness = EE_thickness(thicknesses(vertices(0)),
                                             thicknesses(vertices(1)),
                                             thicknesses(vertices(2)),
                                             thicknesses(vertices(3)));
        const Float kappa =
            sym::codim_ipc_simplex_contact::EE_kappa(table.cviewer(), groups) * dt2;
        const Vector12 product =
            contact_diff::mollifier_rest_gradient(x, reference, lambda, kappa, d_hat, thickness);
        for(int v = 0; v < 4; ++v)
            for(int axis = 0; axis < 3; ++axis)
                if(indices(axis, v) >= 0)
                    cuda_tool::atomic_add(&gradient(indices(axis, v)),
                                          product(3 * v + axis));
    }

    __global__ void ContactAdjointProducts_map_kernel(PointMaps maps,
                                                      cuda_tool::CDenseVectorView<Float> adjoint,
                                                      cuda_tool::BufferView<Vector3> output)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= output.size())
            return;
        Vector3 value = Vector3::Zero();
        if(i >= maps.abd_vertices && i < maps.abd_vertices + maps.jacobians.size())
        {
            const auto local = i - maps.abd_vertices;
            const auto body  = maps.vertex_to_body(local);
            if(!maps.abd_fixed(body))
            {
                const Vector12 lambda =
                    adjoint.segment<12>(maps.abd_dofs + 12 * body).as_eigen();
                value = maps.jacobians(local) * lambda;
            }
        }
        if(i >= maps.fem_vertices && i < maps.fem_vertices + maps.fem_fixed.size())
        {
            const auto local = i - maps.fem_vertices;
            if(!maps.fem_fixed(local))
                value = adjoint.segment<3>(maps.fem_dofs + 3 * local).as_eigen();
        }
        output(i) = value;
    }

    __global__ void ContactAdjointProducts_gradient_kernel(
        cuda_tool::CDoubletVectorView<Float, 3> input, cuda_tool::BufferView<Vector3> output)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= input.doublet_count())
            return;
        const auto& [vertex, value] = input(i);
        add_vector(output, vertex, value);
    }

    __global__ void ContactAdjointProducts_current_product_kernel(
        cuda_tool::CTripletMatrixView<Float, 3> input,
        cuda_tool::CBufferView<Vector3>         adjoint,
        cuda_tool::BufferView<Vector3>          output)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= input.triplet_count())
            return;
        const auto& [row, column, block] = input(i);
        UIPC_KERNEL_ASSERT(row <= column, "Point Hessians must use upper-triangular storage");
        add_vector(output, row, block * adjoint(column));
        if(row != column)
            add_vector(output, column, block.transpose() * adjoint(row));
    }

    template <friction_diff::Kind K>
    __device__ void self_history(
        IndexT work,
        cuda_tool::CBufferView<Vector<IndexT, friction_diff::VertexCount<K>>> contacts,
        cuda_tool::CBuffer2DView<ContactCoeff> table,
        cuda_tool::CBufferView<IndexT>         contact_ids,
        cuda_tool::CBufferView<Vector3>        current,
        cuda_tool::CBufferView<Vector3>        previous,
        cuda_tool::CBufferView<Vector3>        rest,
        cuda_tool::CBufferView<Vector3>        adjoint,
        cuda_tool::CBufferView<Float>          thicknesses,
        cuda_tool::CBufferView<Float>          d_hats,
        Float                                  dt2,
        Float                                  epsilon,
        cuda_tool::BufferView<Vector3>         output)
    {
        constexpr int       N       = friction_diff::VertexCount<K>;
        const auto          contact = work / (3 * N);
        const auto          column  = work % (3 * N);
        const auto          ids     = contacts(contact);
        Matrix<Float, 3, N> x, p, lambda;
        Vector<IndexT, N>   groups;
        for(int v = 0; v < N; ++v)
        {
            x.col(v)      = current(ids(v));
            p.col(v)      = previous(ids(v));
            lambda.col(v) = adjoint(ids(v));
            groups(v)     = contact_ids(ids(v));
        }
        namespace IPC = sym::codim_ipc_contact;
        ContactCoeff coefficient;
        Float        d_hat, thickness;
        if constexpr(K == friction_diff::Kind::PP)
        {
            coefficient = IPC::PP_contact_coeff(table.cviewer(), groups);
            thickness = PP_thickness(thicknesses(ids(0)), thicknesses(ids(1)));
            d_hat     = PP_d_hat(d_hats(ids(0)), d_hats(ids(1)));
        }
        else if constexpr(K == friction_diff::Kind::PE)
        {
            coefficient = IPC::PE_contact_coeff(table.cviewer(), groups);
            thickness   = PE_thickness(
                thicknesses(ids(0)), thicknesses(ids(1)), thicknesses(ids(2)));
            d_hat = PE_d_hat(d_hats(ids(0)), d_hats(ids(1)), d_hats(ids(2)));
        }
        else if constexpr(K == friction_diff::Kind::PT)
        {
            coefficient = IPC::PT_contact_coeff(table.cviewer(), groups);
            thickness   = PT_thickness(thicknesses(ids(0)),
                                     thicknesses(ids(1)),
                                     thicknesses(ids(2)),
                                     thicknesses(ids(3)));
            d_hat = PT_d_hat(d_hats(ids(0)), d_hats(ids(1)), d_hats(ids(2)), d_hats(ids(3)));
        }
        else
        {
            Float threshold;
            distance::edge_edge_mollifier_threshold<Float>(
                rest(ids(0)), rest(ids(1)), rest(ids(2)), rest(ids(3)), Float{1e-3}, threshold);
            if(distance::need_mollify<Float>(p.col(0), p.col(1), p.col(2), p.col(3), threshold))
                return;
            coefficient = IPC::EE_contact_coeff(table.cviewer(), groups);
            thickness   = EE_thickness(thicknesses(ids(0)),
                                     thicknesses(ids(1)),
                                     thicknesses(ids(2)),
                                     thicknesses(ids(3)));
            d_hat = EE_d_hat(d_hats(ids(0)), d_hats(ids(1)), d_hats(ids(2)), d_hats(ids(3)));
        }
        if(coefficient.mu == 0)
            return;
        const Float value = friction_diff::history_product<K>(
            x, p, lambda, column, coefficient.kappa * dt2, coefficient.mu, d_hat, thickness, epsilon);
        cuda_tool::atomic_add(&output(ids(column / 3))(column % 3), value);
    }

    __global__ void ContactAdjointProducts_self_history_kernel(
        cuda_tool::CBufferView<Vector4i>       pt,
        cuda_tool::CBufferView<Vector4i>       ee,
        cuda_tool::CBufferView<Vector3i>       pe,
        cuda_tool::CBufferView<Vector2i>       pp,
        cuda_tool::CBuffer2DView<ContactCoeff> table,
        cuda_tool::CBufferView<IndexT>         ids,
        cuda_tool::CBufferView<Vector3>        current,
        cuda_tool::CBufferView<Vector3>        previous,
        cuda_tool::CBufferView<Vector3>        rest,
        cuda_tool::CBufferView<Vector3>        adjoint,
        cuda_tool::CBufferView<Float>          thickness,
        cuda_tool::CBufferView<Float>          d_hats,
        Float                                  dt2,
        Float                                  epsilon,
        cuda_tool::BufferView<Vector3>         output)
    {
        IndexT work = blockIdx.x * blockDim.x + threadIdx.x;
        if(work < 12 * pt.size())
            self_history<friction_diff::Kind::PT>(
                work, pt, table, ids, current, previous, rest, adjoint, thickness, d_hats, dt2, epsilon, output);
        else if((work -= 12 * pt.size()) < 12 * ee.size())
            self_history<friction_diff::Kind::EE>(
                work, ee, table, ids, current, previous, rest, adjoint, thickness, d_hats, dt2, epsilon, output);
        else if((work -= 12 * ee.size()) < 9 * pe.size())
            self_history<friction_diff::Kind::PE>(
                work, pe, table, ids, current, previous, rest, adjoint, thickness, d_hats, dt2, epsilon, output);
        else if((work -= 9 * pe.size()) < 6 * pp.size())
            self_history<friction_diff::Kind::PP>(
                work, pp, table, ids, current, previous, rest, adjoint, thickness, d_hats, dt2, epsilon, output);
    }

    __global__ void ContactAdjointProducts_plane_history_kernel(
        cuda_tool::CBufferView<Vector2i>       contacts,
        cuda_tool::CBuffer2DView<ContactCoeff> table,
        cuda_tool::CBufferView<IndexT>         ids,
        cuda_tool::CBufferView<Vector3>        current,
        cuda_tool::CBufferView<Vector3>        previous,
        cuda_tool::CBufferView<Vector3>        adjoint,
        cuda_tool::CBufferView<Vector3>        plane_position,
        cuda_tool::CBufferView<Vector3>        plane_normal,
        cuda_tool::CBufferView<Float>          thickness,
        cuda_tool::CBufferView<Float>          d_hats,
        IndexT                                 plane_offset,
        Float                                  dt2,
        Float                                  epsilon,
        cuda_tool::BufferView<Vector3>         output)
    {
        const auto work = blockIdx.x * blockDim.x + threadIdx.x;
        if(work >= 3 * contacts.size())
            return;
        const auto  contact = contacts(work / 3);
        const auto  vertex = contact(0), plane = contact(1);
        const auto  coefficient = table(ids(vertex), ids(plane_offset + plane));
        const Float value =
            friction_diff::plane_history_product(current(vertex),
                                                 previous(vertex),
                                                 adjoint(vertex),
                                                 plane_position(plane),
                                                 plane_normal(plane),
                                                 work % 3,
                                                 coefficient.kappa * dt2,
                                                 coefficient.mu,
                                                 d_hats(vertex),
                                                 thickness(vertex),
                                                 epsilon);
        cuda_tool::atomic_add(&output(vertex)(work % 3), value);
    }

    __global__ void ContactAdjointProducts_project_kernel(
        PointMaps                          maps,
        cuda_tool::CDenseVectorView<Float> adjoint,
        cuda_tool::CBufferView<Vector3>    gamma,
        cuda_tool::CBufferView<Vector3>    current_product,
        cuda_tool::CBufferView<Vector3>    gradient,
        cuda_tool::DenseVectorView<Float>  rhs,
        cuda_tool::BufferView<Float>       parameters,
        IndexT                             previous_frame_offset,
        bool                               has_previous_frame,
        bool                               shape)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= gamma.size())
            return;
        if(i >= maps.abd_vertices && i < maps.abd_vertices + maps.jacobians.size())
        {
            const auto local = i - maps.abd_vertices;
            const auto body  = maps.vertex_to_body(local);
            if(has_previous_frame && !maps.abd_fixed(body))
            {
                const Vector12 contribution = -(maps.jacobians(local).T() * gamma(i));
                rhs.segment<12>(previous_frame_offset + maps.abd_dofs + 12 * body)
                    .atomic_add(contribution);
            }
            if(!has_previous_frame && body < maps.initial_abd_parameters.size())
            {
                const Vector12 contribution = -(maps.jacobians(local).T() * gamma(i));
                const auto indices = maps.initial_abd_parameters(body);
                for(int axis = 0; axis < 12; ++axis)
                    if(indices(axis) >= 0)
                        cuda_tool::atomic_add(&parameters(indices(axis)),
                                              contribution(axis));
            }
            if(shape && local < maps.rest_parameters.size())
            {
                Matrix3x3 A, previous_A, lambda_A = Matrix3x3::Zero();
                for(int axis = 0; axis < 3; ++axis)
                {
                    A.row(axis) =
                        maps.current_q(body).segment<3>(3 + 3 * axis).transpose();
                    previous_A.row(axis) =
                        maps.previous_q(body).segment<3>(3 + 3 * axis).transpose();
                    if(!maps.abd_fixed(body))
                        lambda_A.row(axis) =
                            adjoint
                                .segment<3>(maps.abd_dofs + 12 * body + 3 + 3 * axis)
                                .as_eigen()
                                .transpose();
                }
                const Vector3 contribution = -lambda_A.transpose() * gradient(i)
                                             - A.transpose() * current_product(i)
                                             - previous_A.transpose() * gamma(i);
                const auto indices = maps.rest_parameters(local);
                for(int axis = 0; axis < 3; ++axis)
                    if(indices(axis) >= 0)
                        cuda_tool::atomic_add(&parameters(indices(axis)),
                                              contribution(axis));
            }
        }
        if(has_previous_frame && i >= maps.fem_vertices
           && i < maps.fem_vertices + maps.fem_fixed.size())
        {
            const auto local = i - maps.fem_vertices;
            if(!maps.fem_fixed(local))
            {
                const Vector3 contribution = -gamma(i);
                rhs.segment<3>(previous_frame_offset + maps.fem_dofs + 3 * local)
                    .atomic_add(contribution);
            }
        }
        if(!has_previous_frame && i >= maps.fem_vertices
           && i < maps.fem_vertices + maps.initial_fem_parameters.size())
        {
            const auto    local = i - maps.fem_vertices;
            const Vector3 contribution =
                -maps.initial_fem_maps(local).transpose() * gamma(i);
            const auto indices = maps.initial_fem_parameters(local);
            for(int axis = 0; axis < 3; ++axis)
                if(indices(axis) >= 0)
                    cuda_tool::atomic_add(&parameters(indices(axis)), contribution(axis));
        }
    }
}  // namespace

REGISTER_SIM_SYSTEM(ContactAdjointProducts);

void ContactAdjointProducts::do_build()
{
    m_diff           = &require<GlobalDiffSimManager>();
    m_initial        = &require<InitialStateDiff>();
    m_vertices       = &require<GlobalVertexManager>();
    m_contact        = find<GlobalContactManager>();
    m_point_energy   = find<GlobalDyTopoEffectManager>();
    m_trajectory     = find<GlobalTrajectoryFilter>();
    m_abd            = find<AffineBodyDynamics>();
    m_abd_vertices   = find<AffineBodyVertexReporter>();
    m_abd_parameters = find<ABDDiffSimManager>();
    m_fem            = find<FiniteElementMethod>();
    m_fem_parameters = find<FEMDiffSimManager>();
    m_fem_vertices   = find<FiniteElementVertexReporter>();
    m_plane          = find<HalfPlane>();
    m_plane_vertices = find<HalfPlaneVertexReporter>();
    m_dt             = world().scene().config().find<Float>("dt");
}

void ContactAdjointProducts::accumulate(SizeT frame,
                                        cuda_tool::CDenseVectorView<Float> adjoint,
                                        cuda_tool::DenseVectorView<Float> trajectory_rhs,
                                        cuda_tool::BufferView<Float> parameter_gradient)
{
    if(!m_point_energy)
        return;
    if(m_point_energy->raw_gradients().doublet_count() == 0
       && m_point_energy->raw_hessians().triplet_count() == 0)
        return;
    const auto count = m_vertices->positions().size();
    if(count == 0)
        return;
    PointMaps maps;
    maps.initial_fem_parameters = m_initial->fem_indices();
    maps.initial_fem_maps       = m_initial->fem_maps();
    maps.initial_abd_parameters = m_initial->abd_indices();
    if(m_abd && m_abd_vertices)
    {
        maps.abd_vertices   = m_abd_vertices->vertex_offset();
        maps.abd_dofs       = m_abd->dof_offset(frame);
        maps.jacobians      = m_abd->Js();
        maps.vertex_to_body = m_abd->v2b();
        maps.abd_fixed      = m_abd->body_is_fixed();
        maps.current_q      = m_abd->qs();
        maps.previous_q     = m_abd->q_prevs();
        if(m_abd_parameters)
            maps.rest_parameters = m_abd_parameters->diff_rest_positions();
    }
    if(m_fem && m_fem_vertices)
    {
        maps.fem_vertices = m_fem_vertices->vertex_offset();
        maps.fem_dofs     = m_fem->dof_offset(frame);
        maps.fem_fixed    = m_fem->is_fixed();
        if(m_fem_parameters && m_fem_parameters->has_rest_parameters())
            maps.fem_rest_parameters = m_fem_parameters->rest_parameter_indices();
    }
    m_mapped_adjoint.resize_discard(count);
    m_history_product.resize_discard(count);
    m_history_product.fill(Vector3::Zero());
    auto map = ContactAdjointProducts_map_kernel;
    map<<<cuda_tool::best_grid_dim(count, map), cuda_tool::best_block_dim(map)>>>(
        maps, adjoint, m_mapped_adjoint.view());
    CUDA_TOOL_CHECK(cudaGetLastError());
    const Float dt = m_dt->view()[0];
    if(m_contact && m_trajectory)
    {
        auto simplex = m_trajectory->find<SimplexTrajectoryFilter>();
        if(simplex)
        {
            const bool rest_selected =
                (m_abd_parameters && m_abd_parameters->diff_vertices().size())
                || maps.fem_rest_parameters.size();
            if(rest_selected && simplex->EEs().size())
            {
                auto kernel = ContactAdjointProducts_mollifier_rest_kernel;
                kernel<<<cuda_tool::best_grid_dim(simplex->EEs().size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
                    maps,
                    simplex->EEs(),
                    m_contact->contact_tabular(),
                    m_vertices->contact_element_ids(),
                    m_vertices->positions(),
                    m_vertices->rest_positions(),
                    m_mapped_adjoint.cview(),
                    m_vertices->d_hats(),
                    m_vertices->thicknesses(),
                    parameter_gradient,
                    dt * dt);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
            const auto pt = simplex->friction_PTs(), ee = simplex->friction_EEs();
            const auto pe = simplex->friction_PEs();
            const auto pp = simplex->friction_PPs();
            const auto work =
                12 * (pt.size() + ee.size()) + 9 * pe.size() + 6 * pp.size();
            if(work)
            {
                auto kernel = ContactAdjointProducts_self_history_kernel;
                kernel<<<cuda_tool::best_grid_dim(work, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    pt,
                    ee,
                    pe,
                    pp,
                    m_contact->contact_tabular(),
                    m_vertices->contact_element_ids(),
                    m_vertices->positions(),
                    m_vertices->prev_positions(),
                    m_vertices->rest_positions(),
                    m_mapped_adjoint.cview(),
                    m_vertices->thicknesses(),
                    m_vertices->d_hats(),
                    dt * dt,
                    m_contact->eps_velocity() * dt,
                    m_history_product.view());
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }
        auto plane = m_trajectory->find<VertexHalfPlaneTrajectoryFilter>();
        if(plane && m_plane && m_plane_vertices && plane->friction_PHs().size())
        {
            auto kernel = ContactAdjointProducts_plane_history_kernel;
            kernel<<<cuda_tool::best_grid_dim(plane->friction_PHs().size() * 3, kernel), cuda_tool::best_block_dim(kernel)>>>(
                plane->friction_PHs(),
                m_contact->contact_tabular(),
                m_vertices->contact_element_ids(),
                m_vertices->positions(),
                m_vertices->prev_positions(),
                m_mapped_adjoint.cview(),
                m_plane->positions(),
                m_plane->normals(),
                m_vertices->thicknesses(),
                m_vertices->d_hats(),
                m_plane_vertices->vertex_offset(),
                dt * dt,
                m_contact->eps_velocity() * dt,
                m_history_product.view());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
    const bool shape = m_abd_parameters && m_abd_parameters->diff_vertices().size();
    if(shape)
    {
        m_point_gradient.resize_discard(count);
        m_point_gradient.fill(Vector3::Zero());
        m_current_product.resize_discard(count);
        m_current_product.fill(Vector3::Zero());
        const auto gradients = m_point_energy->raw_gradients();
        const auto hessians  = m_point_energy->raw_hessians();
        if(gradients.doublet_count())
        {
            auto kernel = ContactAdjointProducts_gradient_kernel;
            kernel<<<cuda_tool::best_grid_dim(gradients.doublet_count(), kernel), cuda_tool::best_block_dim(kernel)>>>(
                gradients, m_point_gradient.view());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
        if(hessians.triplet_count())
        {
            auto kernel = ContactAdjointProducts_current_product_kernel;
            kernel<<<cuda_tool::best_grid_dim(hessians.triplet_count(), kernel), cuda_tool::best_block_dim(kernel)>>>(
                hessians, m_mapped_adjoint.cview(), m_current_product.view());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
    auto project = ContactAdjointProducts_project_kernel;
    project<<<cuda_tool::best_grid_dim(count, project), cuda_tool::best_block_dim(project)>>>(
        maps,
        adjoint,
        m_history_product.cview(),
        m_current_product.cview(),
        m_point_gradient.cview(),
        trajectory_rhs,
        parameter_gradient,
        frame > 1 ? m_diff->dof_offset(frame - 1) : 0,
        frame > 1,
        shape);
    CUDA_TOOL_CHECK(cudaGetLastError());
}
}  // namespace uipc::backend::cuda

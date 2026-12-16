#pragma once
#include <affine_body/joint_parameter_derivatives.h>
#include <affine_body/joint_mass_products.h>
#include <affine_body/abd_diff_sim_manager.h>
#include <affine_body/affine_body_dynamics.h>
#include <diff_sim/adjoint_method_replayer.h>
#include <diff_sim/frame_history.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <diff_sim/initial_state_diff.h>
#include <uipc/geometry/simplicial_complex.h>
#include <cmath>
#include <map>
#include <set>

namespace uipc::backend::cuda
{
namespace joint_diff
{
    struct Accumulation
    {
        cuda_tool::CDenseVectorView<Float> adjoint;
        cuda_tool::DenseVectorView<Float>  rhs;
        cuda_tool::BufferView<Float>       parameters;
        cuda_tool::CBufferView<Vector12i>  initial_indices;
        cuda_tool::CBufferView<IndexT>     fixed;
        cuda_tool::CBufferView<IndexT>     external_kinetic;
        IndexT                             current_offset, previous_offset;
        bool                               first_frame;

        UIPC_DEVICE Vector24 pair_adjoint(const Vector2i& bodies) const
        {
            Vector24 result;
            for(int side = 0; side < 2; ++side)
            {
                result.segment<12>(12 * side) =
                    adjoint.segment<12>(current_offset + 12 * bodies(side)).as_eigen();
                if(fixed(bodies(side)))
                    result.segment<12>(12 * side).setZero();
            }
            return result;
        }

        UIPC_DEVICE Vector24 pair_adjoint_kinetic(const Vector2i& bodies) const
        {
            Vector24 result = pair_adjoint(bodies);
            for(int side = 0; side < 2; ++side)
            {
                if(external_kinetic(bodies(side)))
                    result.segment<12>(12 * side).setZero();
            }
            return result;
        }

        UIPC_DEVICE void add_history(IndexT body, int coordinate, Float value) const
        {
            if(fixed(body))
                return;
            if(first_frame && body < initial_indices.size())
            {
                const IndexT parameter = initial_indices(body)(coordinate);
                if(parameter >= 0)
                    cuda_tool::atomic_add(&parameters(parameter), value);
            }
            else if(!first_frame)
                rhs.segment<1>(previous_offset + 12 * body + coordinate)
                    .atomic_add(Vector<Float, 1>{value});
        }
    };

    template <bool Revolute>
    static __global__ void target_products_kernel(
        cuda_tool::CBufferView<Vector2i>            body_ids,
        cuda_tool::CBufferView<Vector6>             basis_a,
        cuda_tool::CBufferView<Vector6>             basis_b,
        cuda_tool::CBufferView<IndexT>              active,
        cuda_tool::CBufferView<IndexT>              passive,
        cuda_tool::CBufferView<Float>               strength,
        cuda_tool::CBufferView<IndexT>              parameter_indices,
        cuda_tool::CBufferView<Vector12>            current,
        cuda_tool::CBufferView<Vector12>            previous,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> masses,
        Accumulation                                output)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= active.size() || !active(i))
            return;
        const auto  bodies = body_ids(i);
        const Float stiffness =
            strength(i) * (masses(bodies(0)).mass() + masses(bodies(1)).mass());
        Coordinate coordinate;
        if constexpr(Revolute)
            coordinate = revolute_coordinate(
                current(bodies(0)), current(bodies(1)), basis_a(i), basis_b(i));
        else
            coordinate = prismatic_coordinate(
                current(bodies(0)), current(bodies(1)), basis_a(i), basis_b(i));
        const Float product =
            -target_column<Revolute>(stiffness, coordinate).dot(output.pair_adjoint(bodies));
        if(!passive(i))
        {
            const auto p = parameter_indices(i);
            if(p >= 0)
                cuda_tool::atomic_add(&output.parameters(p), product);
        }
        else
        {
            Coordinate prev;
            if constexpr(Revolute)
                prev = revolute_coordinate(
                    previous(bodies(0)), previous(bodies(1)), basis_a(i), basis_b(i));
            else
                prev = prismatic_coordinate(
                    previous(bodies(0)), previous(bodies(1)), basis_a(i), basis_b(i));
            for(int k = 0; k < 24; ++k)
                output.add_history(bodies(k / 12), k % 12, product * prev.gradient(k));
        }
    }

    template <bool Revolute>
    static __global__ void force_products_kernel(cuda_tool::CBufferView<Vector2i> body_ids,
                                                 cuda_tool::CBufferView<IndexT> joint_indices,
                                                 cuda_tool::CBufferView<Vector6> axes,
                                                 cuda_tool::CBufferView<IndexT> active,
                                                 cuda_tool::CBufferView<Float> efforts,
                                                 cuda_tool::CBufferView<IndexT> parameter_indices,
                                                 cuda_tool::CBufferView<Vector12> previous,
                                                 Float        dt2,
                                                 Accumulation output)
    {
        const auto work   = blockIdx.x * blockDim.x + threadIdx.x;
        const auto i      = work / 24;
        const int  column = work % 24;
        if(i >= active.size() || !active(i))
            return;
        const auto     joint  = joint_indices(i);
        const auto     bodies = body_ids(joint);
        const auto     qi = previous(bodies(0)), qj = previous(bodies(1));
        const Vector24 lambda = output.pair_adjoint_kinetic(bodies);
        const Vector24 derivative =
            force_state_column<Revolute>(efforts(i), qi, qj, axes(joint), column);
        // Native force enters the predictor: C = -h^2 dF/dq_previous.
        output.add_history(bodies(column / 12), column % 12, dt2 * derivative.dot(lambda));
        const auto parameter = parameter_indices(i);
        if(column == 0 && parameter >= 0)
        {
            Vector24 unit;
            if constexpr(Revolute)
                unit = revolute_force(1, qi, qj, axes(joint));
            else
                unit = prismatic_force(1, qi, qj, axes(joint));
            cuda_tool::atomic_add(&output.parameters(parameter), dt2 * unit.dot(lambda));
        }
    }
}  // namespace joint_diff

// Native controls keep their forward equations. This optional component stores
// the controls consumed by each frame and contracts their derivatives after its
// coupled adjoint solve, including the first-frame initial-pose dependence.
template <class Joint, class Driver, class Force, class Limit, bool Revolute>
class JointAdjointReplayer : public AdjointMethodReplayer
{
  public:
    using Base = AdjointMethodReplayer;
    using Base::Base;

  private:
    void do_build(typename Base::BuildInfo&) override
    {
        m_joint   = &this->template require<Joint>();
        m_driver  = this->template find<Driver>();
        m_force   = this->template find<Force>();
        m_limit   = this->template find<Limit>();
        m_abd     = &this->template require<AffineBodyDynamics>();
        m_rest    = &this->template require<ABDDiffSimManager>();
        m_initial = &this->template require<InitialStateDiff>();
        m_diff    = &this->template require<GlobalDiffSimManager>();
        m_diff->on_initialize(this, [this] { init(); });
        m_diff->on_parm_validate(this,
                                 [this](const auto&)
                                 {
                                     validate_strengths();
                                     validate_bounds();
                                 });
        m_diff->on_parm_update(
            this, [this](const auto& info) { update_strengths(info); });
        m_diff->on_adjoint_product(this,
                                   [this](const auto& info) { accumulate(info); });
    }

    template <class Constraint>
    vector<IndexT> indices(const Constraint& constraint, std::string_view name, SizeT frame)
    {
        vector<IndexT> result;
        const auto     geometries = this->world().scene().geometries();
        const auto count = this->world().scene().diff_sim().parameters().size();
        SizeT      geometry_index = 0;
        for(const auto& info : constraint.animated_inter_geo_info())
        {
            const auto* sc =
                geometries[info.geo_slot_index]->geometry().template as<geometry::SimplicialComplex>();
            const auto selected = constraint.frame_controls[geometry_index++].indices(
                frame, sc->edges().template find<IndexT>(name));
            for(SizeT i = 0; i < sc->edges().size(); ++i)
            {
                const IndexT p = selected ? selected->view()[i] : -1;
                UIPC_ASSERT_THROW(p < 0 || p < count, "Joint parameter index out of range");
                result.push_back(p);
            }
        }
        return result;
    }

    template <class Constraint>
    void initialize_indices(const Constraint&                constraint,
                            std::string_view                 name,
                            cuda_tool::DeviceBuffer<IndexT>& base,
                            std::map<SizeT, cuda_tool::DeviceBuffer<IndexT>>& frames)
    {
        const auto upload = [](cuda_tool::DeviceBuffer<IndexT>& device,
                               const vector<IndexT>&            host)
        {
            device.resize_discard(host.size());
            device.view().copy_from(host.data());
        };
        upload(base, indices(constraint, name, 0));
        std::set<SizeT> selected_frames;
        for(const auto& control : constraint.frame_controls)
            for(SizeT frame : control.frames())
                selected_frames.insert(frame);
        for(SizeT frame : selected_frames)
            upload(frames[frame], indices(constraint, name, frame));
    }

    cuda_tool::CBufferView<IndexT> parameter_indices(
        SizeT                                                   frame,
        const cuda_tool::DeviceBuffer<IndexT>&                  base,
        const std::map<SizeT, cuda_tool::DeviceBuffer<IndexT>>& frames) const
    {
        const auto found = frames.find(frame);
        return found == frames.end() ? base.cview() : found->second.cview();
    }

    struct ScalarBinding
    {
        vector<IndexT>                  host;
        cuda_tool::DeviceBuffer<IndexT> device;
    };

    template <typename Geometries>
    void initialize_scalar(const Geometries& geometry_infos,
                           std::string_view  field,
                           SizeT             count,
                           ScalarBinding&    binding)
    {
        const auto geometries = this->world().scene().geometries();
        bool       selected   = false;
        for(const auto& info : geometry_infos)
        {
            const auto* mesh =
                geometries[info.geo_slot_index]->geometry().template as<geometry::SimplicialComplex>();
            const auto slot = mesh->edges().template find<IndexT>(field);
            if(!slot)
            {
                binding.host.insert(binding.host.end(), mesh->edges().size(), -1);
                continue;
            }
            for(IndexT index : slot->view())
            {
                binding.host.push_back(index);
                selected = selected || index >= 0;
            }
        }
        if(selected)
        {
            UIPC_ASSERT_THROW(binding.host.size() == count,
                              "Joint scalar layout mismatch for {}",
                              field);
            binding.device.copy_from(binding.host);
        }
        else
            binding.host.clear();
    }

    void validate_strengths()
    {
        const auto params = this->world().scene().diff_sim().parameters().view();
        for(const auto* binding : {&m_structural_strength, &m_driving_strength, &m_limit_strength})
            for(IndexT index : binding->host)
            {
                if(index < 0)
                    continue;
                UIPC_ASSERT_THROW(static_cast<SizeT>(index) < params.size(),
                                  "Joint strength parameter index out of range");
                UIPC_ASSERT_THROW(std::isfinite(params[index]) && params[index] >= 0,
                                  "Differentiable joint strengths must be finite and nonnegative");
            }
    }

    auto structural_strength()
    {
        if constexpr(Revolute)
            return m_joint->strength_ratio.view();
        else
            return m_joint->strength_ratios.view();
    }

    void validate_bounds()
    {
        if(!(m_lower_bound.device.size() || m_upper_bound.device.size()))
            return;
        const auto params = this->world().scene().diff_sim().parameters().view();
        const auto scalar_index = [](const ScalarBinding& binding, SizeT joint)
        { return binding.host.empty() ? IndexT{-1} : binding.host[joint]; };
        const auto scalar_value = [&](IndexT index, Float constant)
        {
            if(index < 0)
                return constant;
            UIPC_ASSERT_THROW(static_cast<SizeT>(index) < params.size(),
                              "Joint limit bound parameter index out of range");
            return params[index];
        };
        const auto& initial = [&]() -> const vector<Float>&
        {
            if constexpr(Revolute)
                return m_joint->h_init_angles;
            else
                return m_joint->h_init_distances;
        }();
        for(SizeT joint = 0; joint < m_joint->body_ids.size(); ++joint)
        {
            const auto lower_index = scalar_index(m_lower_bound, joint);
            const auto upper_index = scalar_index(m_upper_bound, joint);
            if(lower_index < 0 && upper_index < 0)
                continue;
            const Float lower =
                scalar_value(lower_index, m_limit->h_lowers[joint]) - initial[joint];
            const Float upper =
                scalar_value(upper_index, m_limit->h_uppers[joint]) - initial[joint];
            UIPC_ASSERT_THROW(std::isfinite(lower) && std::isfinite(upper)
                                  && std::isfinite(upper - lower) && lower < upper,
                              "Differentiable joint limit bounds require a finite nonzero width (lower < upper)");
        }
    }

    void update_strengths(const GlobalDiffSimManager::DiffParmUpdateInfo& info)
    {
        const auto update = [&](const ScalarBinding&         binding,
                                cuda_tool::BufferView<Float> strengths)
        {
            const auto count = binding.device.size();
            if(!count)
                return;
            auto kernel = joint_diff::update_joint_strengths_kernel;
            kernel<<<cuda_tool::best_grid_dim(count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                binding.device.cview(), info.parameters(), strengths);
            CUDA_TOOL_CHECK(cudaGetLastError());
        };
        update(m_structural_strength, structural_strength());
        if(m_limit)
        {
            update(m_limit_strength, m_limit->strengths.view());
            update(m_lower_bound, m_limit->lowers.view());
            update(m_upper_bound, m_limit->uppers.view());
        }
        // The driver already reads each step's strength from its scene attribute.
    }

    void init()
    {
        const auto count = m_joint->body_ids.size();
        initialize_scalar(m_joint->inter_geo_info(), "diff/strength_ratio", count, m_structural_strength);
        if(m_limit)
        {
            initialize_scalar(m_limit->inter_geo_info(), "diff/limit/strength", count, m_limit_strength);
            initialize_scalar(m_limit->inter_geo_info(), "diff/limit/lower", count, m_lower_bound);
            initialize_scalar(m_limit->inter_geo_info(), "diff/limit/upper", count, m_upper_bound);
        }
        if(m_driver)
        {
            initialize_scalar(m_driver->animated_inter_geo_info(),
                              "diff/driving/strength_ratio",
                              count,
                              m_driving_strength);
            initialize_indices(*m_driver.view(),
                               Revolute ? "diff/aim_angle" : "diff/aim_distance",
                               m_target_indices,
                               m_target_frames);
            UIPC_ASSERT_THROW(m_target_indices.size() == m_joint->body_ids.size(),
                              "Joint target layout mismatch");
        }
        if(m_force)
        {
            initialize_indices(*m_force.view(),
                               Revolute ? "diff/external_torque" : "diff/external_force",
                               m_effort_indices,
                               m_effort_frames);
            UIPC_ASSERT_THROW(m_effort_indices.size() == m_force->joint_indices.size(),
                              "Joint effort layout mismatch");
        }
        if constexpr(Revolute)
        {
            vector<Vector6> axes(m_joint->h_rest_positions.size());
            for(SizeT i = 0; i < axes.size(); ++i)
            {
                const auto& p = m_joint->h_rest_positions[i];
                axes[i].head<3>() = p.template segment<3>(3) - p.template head<3>();
                axes[i].tail<3>() = p.template tail<3>() - p.template segment<3>(6);
            }
            m_axes.resize_discard(axes.size());
            m_axes.view().copy_from(axes.data());
        }
        validate_strengths();
        validate_bounds();
    }

    auto coordinate_values()
    {
        if constexpr(Revolute)
            return m_joint->current_angles.view();
        else
            return m_joint->current_distances.view();
    }
    auto target_values()
    {
        if constexpr(Revolute)
            return m_driver->aim_angles.view();
        else
            return m_driver->aim_distances.view();
    }
    auto effort_values()
    {
        if constexpr(Revolute)
            return m_force->torques.view();
        else
            return m_force->forces.view();
    }
    auto basis_a()
    {
        if constexpr(Revolute)
            return m_joint->l_basis.cview();
        else
            return m_joint->rest_cs.cview();
    }
    auto basis_b()
    {
        if constexpr(Revolute)
            return m_joint->r_basis.cview();
        else
            return m_joint->rest_ts.cview();
    }
    auto force_axes()
    {
        if constexpr(Revolute)
            return m_axes.cview();
        else
            return m_joint->rest_ts.cview();
    }

    void do_record(RecordInfo& info) override
    {
        const auto f = info.frame();
        m_coordinate_history.record(f, coordinate_values());
        if(m_driver)
        {
            m_target_history.record(f, target_values());
            m_strength_history.record(f, m_driver->strength_ratios.cview());
            m_target_active_history.record(f, m_driver->is_constrained.cview());
            m_passive_history.record(f, m_driver->is_passive.cview());
        }
        if(m_force)
        {
            m_effort_history.record(f, effort_values());
            m_force_active_history.record(f, m_force->is_constrained.cview());
        }
    }
    void do_replay(ReplayInfo& info) override
    {
        const auto f = info.frame();
        m_coordinate_history.restore(f, coordinate_values());
        if(m_driver)
        {
            m_target_history.restore(f, target_values());
            m_strength_history.restore(f, m_driver->strength_ratios.view());
            m_target_active_history.restore(f, m_driver->is_constrained.view());
            m_passive_history.restore(f, m_driver->is_passive.view());
        }
        if(m_force)
        {
            m_effort_history.restore(f, effort_values());
            m_force_active_history.restore(f, m_force->is_constrained.view());
        }
    }
    void do_capture_live() override
    {
        m_coordinate_history.capture_live(coordinate_values());
        if(m_driver)
        {
            m_target_history.capture_live(target_values());
            m_strength_history.capture_live(m_driver->strength_ratios.cview());
            m_target_active_history.capture_live(m_driver->is_constrained.cview());
            m_passive_history.capture_live(m_driver->is_passive.cview());
        }
        if(m_force)
        {
            m_effort_history.capture_live(effort_values());
            m_force_active_history.capture_live(m_force->is_constrained.cview());
        }
    }
    void do_restore_live() override
    {
        m_coordinate_history.restore_live(coordinate_values());
        if(m_driver)
        {
            m_target_history.restore_live(target_values());
            m_strength_history.restore_live(m_driver->strength_ratios.view());
            m_target_active_history.restore_live(m_driver->is_constrained.view());
            m_passive_history.restore_live(m_driver->is_passive.view());
        }
        if(m_force)
        {
            m_effort_history.restore_live(effort_values());
            m_force_active_history.restore_live(m_force->is_constrained.view());
        }
    }
    void do_clear() override
    {
        m_coordinate_history.clear();
        m_target_history.clear();
        m_strength_history.clear();
        m_target_active_history.clear();
        m_passive_history.clear();
        m_effort_history.clear();
        m_force_active_history.clear();
    }

    void accumulate(const GlobalDiffSimManager::AdjointProductInfo& info)
    {
        joint_diff::Accumulation output{info.adjoint,
                                        info.trajectory_rhs,
                                        info.parameter_gradient,
                                        m_initial->abd_indices(),
                                        m_abd->body_is_fixed(),
                                        m_abd->body_external_kinetic(),
                                        m_abd->dof_offset(info.frame),
                                        info.frame > 1 ?
                                            m_diff->dof_offset(info.frame - 1)
                                                + m_abd->dof_offset(info.frame - 1) :
                                            0,
                                        info.frame == 1};
        if(m_driver && m_target_indices.size())
        {
            auto kernel = joint_diff::target_products_kernel<Revolute>;
            kernel<<<cuda_tool::best_grid_dim(m_target_indices.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
                m_joint->body_ids.cview(),
                basis_a(),
                basis_b(),
                m_driver->is_constrained.cview(),
                m_driver->is_passive.cview(),
                m_driver->strength_ratios.cview(),
                parameter_indices(info.frame, m_target_indices, m_target_frames),
                m_abd->qs(),
                m_abd->q_prevs(),
                m_abd->body_masses(),
                output);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
        if(m_force && m_effort_indices.size())
        {
            const Float dt =
                this->world().scene().config().template find<Float>("dt")->view()[0];
            auto kernel = joint_diff::force_products_kernel<Revolute>;
            kernel<<<cuda_tool::best_grid_dim(24 * m_effort_indices.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
                m_joint->body_ids.cview(),
                m_force->joint_indices.cview(),
                force_axes(),
                m_force->is_constrained.cview(),
                effort_values(),
                parameter_indices(info.frame, m_effort_indices, m_effort_frames),
                m_abd->q_prevs(),
                dt * dt,
                output);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
        const auto shape_count = m_rest->diff_triangles().size();
        if(m_joint->body_ids.size()
           && (shape_count || m_structural_strength.device.size()
               || m_driving_strength.device.size() || m_limit_strength.device.size()
               || m_lower_bound.device.size() || m_upper_bound.device.size()))
        {
            cuda_tool::BufferView<Float> weights;
            if(shape_count)
            {
                m_mass_weights.resize_discard(m_abd->qs().size());
                m_mass_weights.view().fill(0);
                weights = m_mass_weights.view();
            }
            joint_diff::MassInputs inputs;
            inputs.bodies              = m_joint->body_ids.cview();
            inputs.current             = m_abd->qs();
            inputs.previous            = m_abd->q_prevs();
            inputs.masses              = m_abd->body_masses();
            inputs.structural_strength = structural_strength();
            inputs.structural_indices  = m_structural_strength.device.cview();
            inputs.driving_indices     = m_driving_strength.device.cview();
            inputs.limit_indices       = m_limit_strength.device.cview();
            inputs.lower_indices       = m_lower_bound.device.cview();
            inputs.upper_indices       = m_upper_bound.device.cview();
            inputs.a                   = basis_a();
            inputs.b                   = basis_b();
            inputs.previous_coordinate = coordinate_values();
            if constexpr(Revolute)
            {
                inputs.endpoints = m_joint->rest_positions.cview();
                inputs.initial   = m_joint->init_angles.cview();
            }
            else
            {
                inputs.normal   = m_joint->rest_ns.cview();
                inputs.binormal = m_joint->rest_bs.cview();
                inputs.initial  = m_joint->init_distances.cview();
            }
            if(m_driver)
            {
                inputs.driving_active   = m_driver->is_constrained.cview();
                inputs.passive          = m_driver->is_passive.cview();
                inputs.driving_strength = m_driver->strength_ratios.cview();
                inputs.targets          = target_values();
            }
            if(m_limit)
            {
                inputs.lower          = m_limit->lowers.cview();
                inputs.upper          = m_limit->uppers.cview();
                inputs.limit_strength = m_limit->strengths.cview();
            }
            auto weights_kernel =
                joint_diff::joint_strength_and_mass_products_kernel<Revolute, joint_diff::Accumulation>;
            weights_kernel<<<cuda_tool::best_grid_dim(inputs.bodies.size(), weights_kernel), cuda_tool::best_block_dim(weights_kernel)>>>(
                inputs, output, weights);
            CUDA_TOOL_CHECK(cudaGetLastError());
            if(!shape_count)
                return;
            auto project = joint_diff::project_mass_weights_kernel;
            project<<<cuda_tool::best_grid_dim(m_rest->diff_triangles().size(), project), cuda_tool::best_block_dim(project)>>>(
                m_rest->diff_triangles(),
                m_rest->diff_rest_positions(),
                m_abd->v2b(),
                m_abd->Js(),
                m_rest->body_mass_density(),
                m_mass_weights.cview(),
                info.parameter_gradient);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    Joint*                          m_joint = nullptr;
    SimSystemSlot<Driver>           m_driver;
    SimSystemSlot<Force>            m_force;
    SimSystemSlot<Limit>            m_limit;
    AffineBodyDynamics*             m_abd     = nullptr;
    ABDDiffSimManager*              m_rest    = nullptr;
    InitialStateDiff*               m_initial = nullptr;
    GlobalDiffSimManager*           m_diff    = nullptr;
    cuda_tool::DeviceBuffer<IndexT> m_target_indices, m_effort_indices;
    std::map<SizeT, cuda_tool::DeviceBuffer<IndexT>> m_target_frames, m_effort_frames;
    cuda_tool::DeviceBuffer<Vector6> m_axes;
    cuda_tool::DeviceBuffer<Float>   m_mass_weights;
    ScalarBinding m_structural_strength, m_driving_strength, m_limit_strength;
    ScalarBinding m_lower_bound, m_upper_bound;
    FrameHistory<Float> m_coordinate_history, m_target_history,
        m_strength_history, m_effort_history;
    FrameHistory<IndexT> m_target_active_history, m_passive_history, m_force_active_history;
};
}  // namespace uipc::backend::cuda

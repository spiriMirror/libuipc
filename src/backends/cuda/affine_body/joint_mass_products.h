#pragma once
#include <affine_body/joint_parameter_derivatives.h>
#include <affine_body/abd_jacobi_matrix.h>
#include <affine_body/constitutions/diff_volume_function.h>
#include <affine_body/constitutions/joint_limit_penalty.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda::joint_diff
{
static __global__ void update_joint_strengths_kernel(cuda_tool::CBufferView<IndexT> indices,
                                                     cuda_tool::CBufferView<Float> parameters,
                                                     cuda_tool::BufferView<Float> strengths)
{
    const auto i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i < indices.size())
    {
        const auto index = indices(i);
        if(index >= 0)
            strengths(i) = parameters(index);
    }
}

struct MassInputs
{
    cuda_tool::CBufferView<Vector2i>            bodies;
    cuda_tool::CBufferView<Vector12>            endpoints, current, previous;
    cuda_tool::CBufferView<ABDJacobiDyadicMass> masses;
    cuda_tool::CBufferView<Vector6>             a, b, normal, binormal;
    cuda_tool::CBufferView<Float> structural_strength, driving_strength,
        targets, initial, previous_coordinate, lower, upper, limit_strength;
    cuda_tool::CBufferView<IndexT> driving_active, passive;
    cuda_tool::CBufferView<IndexT> structural_indices, driving_indices,
        limit_indices, lower_indices, upper_indices;
};

template <bool Revolute, class Accumulation>
static __global__ void joint_strength_and_mass_products_kernel(
    MassInputs input, Accumulation output, cuda_tool::BufferView<Float> weights)
{
    const auto i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i >= input.bodies.size())
        return;
    const IndexT structural =
        input.structural_indices.size() ? input.structural_indices(i) : -1;
    const IndexT driving = input.driving_indices.size() ? input.driving_indices(i) : -1;
    const IndexT limit = input.limit_indices.size() ? input.limit_indices(i) : -1;
    const IndexT p_lower = input.lower_indices.size() ? input.lower_indices(i) : -1;
    const IndexT p_upper = input.upper_indices.size() ? input.upper_indices(i) : -1;
    const bool need_mass = weights.size() != 0;
    if(!need_mass && structural < 0 && driving < 0 && limit < 0 && p_lower < 0 && p_upper < 0)
        return;
    const auto     bodies = input.bodies(i);
    const Vector12 qi = input.current(bodies(0)), qj = input.current(bodies(1));
    const Vector24 lambda       = output.pair_adjoint(bodies);
    Float          mass_product = 0;
    if(need_mass || structural >= 0)
    {
        Vector24 gradient;
        if constexpr(Revolute)
        {
            namespace J  = sym::affine_body_revolute_joint;
            const auto p = input.endpoints(i);
            Vector6    f, g;
            J::Faxis<Float>(
                f, p.head<3>(), p.segment<3>(3), qi, p.segment<3>(6), p.tail<3>(), qj);
            J::dEaxisdFaxis<Float>(g, Float{1}, f);
            J::JaxisT_Gaxis<Float>(
                gradient, g, p.head<3>(), p.segment<3>(3), p.segment<3>(6), p.tail<3>());
        }
        else
        {
            namespace J  = sym::affine_body_prismatic_joint;
            const auto c = input.a(i), t = input.b(i), n = input.normal(i),
                       b = input.binormal(i);
            Vector9 f, g;
            J::F01<Float>(f, c.head<3>(), t.head<3>(), qi, c.tail<3>(), t.tail<3>(), qj);
            J::dE01dF01<Float>(g, Float{1}, f);
            J::J01T_G01<Float>(
                gradient, g, c.head<3>(), t.head<3>(), c.tail<3>(), t.tail<3>());
            Vector24 rotation;
            J::dE23dQ<Float>(
                rotation, Float{1}, n.head<3>(), b.head<3>(), qi, n.tail<3>(), b.tail<3>(), qj);
            gradient += rotation;
        }
        const Float product = -gradient.dot(lambda);
        if(structural >= 0)
        {
            const Float mass =
                input.masses(bodies(0)).mass() + input.masses(bodies(1)).mass();
            cuda_tool::atomic_add(&output.parameters(structural), mass * product);
        }
        if(need_mass)
            mass_product += input.structural_strength(i) * product;
    }
    if((need_mass || driving >= 0) && input.driving_active.size() && input.driving_active(i))
    {
        const Float target =
            input.passive(i) ? input.previous_coordinate(i) : input.targets(i);
        Vector24 gradient;
        if constexpr(Revolute)
        {
            namespace J  = sym::affine_body_driving_revolute_joint;
            const auto a = input.a(i), b = input.b(i);
            Vector12   f, g;
            J::F01_q<Float>(f, a.head<3>(), a.tail<3>(), qi, b.head<3>(), b.tail<3>(), qj);
            const Float shifted = driving_theta_tilde(
                f, target, input.initial(i), input.previous_coordinate(i));
            J::dEdF01<Float>(g, Float{1}, f, shifted);
            J::J01T_G01<Float>(
                gradient, g, a.head<3>(), a.tail<3>(), b.head<3>(), b.tail<3>());
        }
        else
        {
            namespace J  = sym::affine_body_driving_prismatic_joint;
            const auto c = input.a(i), t = input.b(i);
            Vector9    f, g;
            J::F01_q<Float>(f, c.head<3>(), t.head<3>(), qi, c.tail<3>(), t.tail<3>(), qj);
            J::dE01dF01<Float>(g, Float{1}, f, target - input.initial(i));
            J::J01T_G01<Float>(
                gradient, g, c.head<3>(), t.head<3>(), c.tail<3>(), t.tail<3>());
        }
        const Float product = -gradient.dot(lambda);
        if(driving >= 0)
        {
            const Float mass =
                input.masses(bodies(0)).mass() + input.masses(bodies(1)).mass();
            cuda_tool::atomic_add(&output.parameters(driving), mass * product);
        }
        if(need_mass)
            mass_product += input.driving_strength(i) * product;
    }
    if(limit >= 0 || p_lower >= 0 || p_upper >= 0)
    {
        Float      x;
        Vector24   dx_dq;
        const auto a = input.a(i), b = input.b(i);
        if constexpr(Revolute)
        {
            namespace L = sym::affine_body_revolute_joint_limit;
            const auto pi = input.previous(bodies(0)), pj = input.previous(bodies(1));
            Float delta;
            L::DeltaTheta<Float>(delta, a, qi, pi, b, qj, pj);
            x = input.previous_coordinate(i) - input.initial(i) + delta;
            L::dDeltaTheta_dQ<Float>(dx_dq, a, qi, pi, b, qj, pj);
        }
        else
        {
            const auto coordinate = prismatic_coordinate(qi, qj, a, b);
            x                     = coordinate.value;
            dx_dq                 = coordinate.gradient;
        }
        // Limits use their absolute prescribed strength, without a mass scale.
        const Float lower   = input.lower(i) - input.initial(i);
        const Float upper   = input.upper(i) - input.initial(i);
        const Float product = -dx_dq.dot(lambda);
        if(limit >= 0)
        {
            Float dE_dx, d2E_dx2;
            joint_limit::eval_penalty_derivatives<Float>(x, lower, upper, Float{1}, dE_dx, d2E_dx2);
            cuda_tool::atomic_add(&output.parameters(limit), dE_dx * product);
        }
        if(p_lower >= 0 || p_upper >= 0)
        {
            const Vector2 bound_derivatives = joint_limit::eval_penalty_bound_derivatives(
                x, lower, upper, input.limit_strength(i));
            if(p_lower >= 0)
                cuda_tool::atomic_add(&output.parameters(p_lower),
                                      bound_derivatives(0) * product);
            if(p_upper >= 0)
                cuda_tool::atomic_add(&output.parameters(p_upper),
                                      bound_derivatives(1) * product);
        }
    }
    if(need_mass)
    {
        cuda_tool::atomic_add(&weights(bodies(0)), mass_product);
        cuda_tool::atomic_add(&weights(bodies(1)), mass_product);
    }
}

static __global__ void project_mass_weights_kernel(
    cuda_tool::CBufferView<Vector3i>  triangles,
    cuda_tool::CBufferView<Vector3i>  parameters,
    cuda_tool::CBufferView<IndexT>    vertex_to_body,
    cuda_tool::CBufferView<ABDJacobi> points,
    cuda_tool::CBufferView<Float>     rho,
    cuda_tool::CBufferView<Float>     weights,
    cuda_tool::BufferView<Float>      gradient)
{
    const auto i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i >= triangles.size())
        return;
    const auto  t      = triangles(i);
    const auto  body   = vertex_to_body(t(0));
    const Float factor = weights(body) * rho(body);
    if(factor == 0)
        return;
    Vector9 x, volume_gradient;
    for(int v = 0; v < 3; ++v)
        x.segment<3>(3 * v) = points(t(v)).x_bar();
    sym::diff_v::pVpX0(volume_gradient, x);
    for(int k = 0; k < 9; ++k)
    {
        const auto p = parameters(t(k / 3))(k % 3);
        if(p >= 0)
            cuda_tool::atomic_add(&gradient(p), factor * volume_gradient(k));
    }
}
}  // namespace uipc::backend::cuda::joint_diff

#pragma once
#include <affine_body/joint_parameter_derivatives.h>
#include <affine_body/abd_jacobi_matrix.h>
#include <affine_body/constitutions/diff_volume_function.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda::joint_diff
{
struct MassInputs
{
    cuda_tool::CBufferView<Vector2i> bodies;
    cuda_tool::CBufferView<Vector12> endpoints, current;
    cuda_tool::CBufferView<Vector6>  a, b, normal, binormal;
    cuda_tool::CBufferView<Float>    structural_strength, driving_strength,
        targets, initial, previous_coordinate;
    cuda_tool::CBufferView<IndexT> driving_active, passive;
};

template <bool Revolute, class Accumulation>
static __global__ void joint_mass_weights_kernel(MassInputs   input,
                                                 Accumulation output,
                                                 cuda_tool::BufferView<Float> weights)
{
    const auto i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i >= input.bodies.size())
        return;
    const auto     bodies = input.bodies(i);
    const Vector12 qi = input.current(bodies(0)), qj = input.current(bodies(1));
    Vector24       gradient;
    const Float    stiffness = input.structural_strength(i);
    if constexpr(Revolute)
    {
        namespace J  = sym::affine_body_revolute_joint;
        const auto p = input.endpoints(i);
        Vector6    f, g;
        J::Faxis<Float>(f, p.head<3>(), p.segment<3>(3), qi, p.segment<3>(6), p.tail<3>(), qj);
        J::dEaxisdFaxis<Float>(g, stiffness, f);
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
        J::dE01dF01<Float>(g, stiffness, f);
        J::J01T_G01<Float>(gradient, g, c.head<3>(), t.head<3>(), c.tail<3>(), t.tail<3>());
        Vector24 rotation;
        J::dE23dQ<Float>(
            rotation, stiffness, n.head<3>(), b.head<3>(), qi, n.tail<3>(), b.tail<3>(), qj);
        gradient += rotation;
    }
    if(input.driving_active.size() && input.driving_active(i))
    {
        const Float target =
            input.passive(i) ? input.previous_coordinate(i) : input.targets(i);
        Vector24 driving;
        if constexpr(Revolute)
        {
            namespace J  = sym::affine_body_driving_revolute_joint;
            const auto a = input.a(i), b = input.b(i);
            Vector12   f, g;
            J::F01_q<Float>(f, a.head<3>(), a.tail<3>(), qi, b.head<3>(), b.tail<3>(), qj);
            const Float shifted = driving_theta_tilde(
                f, target, input.initial(i), input.previous_coordinate(i));
            J::dEdF01<Float>(g, input.driving_strength(i), f, shifted);
            J::J01T_G01<Float>(
                driving, g, a.head<3>(), a.tail<3>(), b.head<3>(), b.tail<3>());
        }
        else
        {
            namespace J  = sym::affine_body_driving_prismatic_joint;
            const auto c = input.a(i), t = input.b(i);
            Vector9    f, g;
            J::F01_q<Float>(f, c.head<3>(), t.head<3>(), qi, c.tail<3>(), t.tail<3>(), qj);
            J::dE01dF01<Float>(g, input.driving_strength(i), f, target - input.initial(i));
            J::J01T_G01<Float>(
                driving, g, c.head<3>(), t.head<3>(), c.tail<3>(), t.tail<3>());
        }
        gradient += driving;
    }
    // Both native stiffnesses scale with (mass_i + mass_j). Evaluate the native
    // gradient with that factor removed, then contract against the same adjoint.
    const Float sensitivity = -gradient.dot(output.pair_adjoint(bodies));
    cuda_tool::atomic_add(&weights(bodies(0)), sensitivity);
    cuda_tool::atomic_add(&weights(bodies(1)), sensitivity);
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

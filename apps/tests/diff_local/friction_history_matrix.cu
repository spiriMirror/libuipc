#include <catch2/catch_test_macros.hpp>
#include <contact_system/contact_models/friction_history_product.h>
#include <contact_system/contact_models/codim_ipc_simplex_frictional_contact_function.h>
#include <contact_system/contact_models/ipc_vertex_half_plane_contact_function.h>
#include <iostream>
#include <iomanip>
#include <vector>

using namespace uipc;
using namespace uipc::backend::cuda;
namespace ct = uipc::backend::cuda_tool;

struct Probe
{
    Matrix<Float, 3, 4> current, previous;
    Vector3             normal;
    Float               scale, mu, epsilon, step;
};
template <int Type>
inline constexpr int NV =
    Type == 4 ? 1 : friction_diff::VertexCount<static_cast<friction_diff::Kind>(Type)>;

template <int Type>
__device__ Vector<Float, 3 * NV<Type>> actual_gradient(const Probe& p,
                                                       const Matrix<Float, 3, NV<Type>>& old)
{
    namespace IPC = sym::codim_ipc_contact;
    Vector<Float, 3 * NV<Type>> g;
    const auto&                 x = p.current;
    const Float kappa = 30, dh = 0.3 * p.scale, thickness = 0.01 * p.scale;
    if constexpr(Type == 0)
        IPC::PP_friction_gradient(
            g, kappa, dh, thickness, p.mu, p.epsilon, old.col(0), old.col(1), x.col(0), x.col(1));
    else if constexpr(Type == 1)
        IPC::PE_friction_gradient(g,
                                  kappa,
                                  dh,
                                  thickness,
                                  p.mu,
                                  p.epsilon,
                                  old.col(0),
                                  old.col(1),
                                  old.col(2),
                                  x.col(0),
                                  x.col(1),
                                  x.col(2));
    else if constexpr(Type == 2)
        IPC::PT_friction_gradient(g,
                                  kappa,
                                  dh,
                                  thickness,
                                  p.mu,
                                  p.epsilon,
                                  old.col(0),
                                  old.col(1),
                                  old.col(2),
                                  old.col(3),
                                  x.col(0),
                                  x.col(1),
                                  x.col(2),
                                  x.col(3));
    else if constexpr(Type == 3)
        IPC::EE_friction_gradient(g,
                                  kappa,
                                  dh,
                                  thickness,
                                  p.mu,
                                  p.epsilon,
                                  old.col(0),
                                  old.col(1),
                                  old.col(2),
                                  old.col(3),
                                  x.col(0),
                                  x.col(1),
                                  x.col(2),
                                  x.col(3));
    else
        sym::ipc_vertex_half_contact::PH_friction_gradient(
            g, kappa, dh, thickness, p.mu, p.epsilon, old.col(0), x.col(0), Vector3::Zero(), p.normal);
    return g;
}

template <int Type>
__global__ void full_matrix_kernel(ct::CBufferView<Probe> inputs, ct::BufferView<Float> output)
{
    constexpr int W    = 3 * NV<Type>;
    const auto    work = blockIdx.x * blockDim.x + threadIdx.x;
    const auto    item = work / (W * W), row = work % W, col = (work / W) % W;
    if(item >= inputs.size())
        return;
    const auto& p = inputs(item);
    const Matrix<Float, 3, NV<Type>> x = p.current.template leftCols<NV<Type>>();
    const Matrix<Float, 3, NV<Type>> old = p.previous.template leftCols<NV<Type>>();
    Matrix<Float, 3, NV<Type>> seed = Matrix<Float, 3, NV<Type>>::Zero();
    seed(row % 3, row / 3)          = 1;
    Float analytic;
    if constexpr(Type == 4)
        analytic = friction_diff::plane_history_product(x.col(0),
                                                        old.col(0),
                                                        seed.col(0),
                                                        Vector3::Zero(),
                                                        p.normal,
                                                        col,
                                                        30,
                                                        p.mu,
                                                        0.3 * p.scale,
                                                        0.01 * p.scale,
                                                        p.epsilon);
    else
        analytic = friction_diff::history_product<static_cast<friction_diff::Kind>(Type)>(
            x, old, seed, col, 30, p.mu, 0.3 * p.scale, 0.01 * p.scale, p.epsilon);
    const Float shifts[] = {-2, -1, 1, 2}, weights[] = {1, -8, 8, -1};
    Float       fd = 0;
    for(int j = 0; j < 4; ++j)
    {
        auto perturbed = old;
        perturbed(col % 3, col / 3) += shifts[j] * p.step;
        fd += weights[j] * actual_gradient<Type>(p, perturbed)(row);
    }
    output(item * 2 * W * W + col * W + row)         = analytic;
    output(item * 2 * W * W + W * W + col * W + row) = fd / (12 * p.step);
}

template <int Type>
bool audit(bool negative_axis = false)
{
    std::vector<Probe> probes;
    for(Float scale : {0.3, 1.0, 1.7})
        for(Float mu : {0.0, 0.4})
            for(int slip_case : {0, 1, 2})
                for(Float step_factor : {1.0, 0.5})
                {
                    Probe p{};
                    p.previous.setZero();
                    if constexpr(Type == 0)
                    {
                        p.previous.col(0) = Vector3{0.2, 0.15, 0.1};
                        p.previous.col(1) = Vector3{0.05, 0.1, 0.02};
                    }
                    else if constexpr(Type == 1)
                    {
                        p.previous.col(0) = Vector3{0.35, 0.08, 0.1};
                        p.previous.col(2) = Vector3{1, 0.04, 0.02};
                    }
                    else if constexpr(Type == 2)
                    {
                        p.previous.col(0) = Vector3{0.3, 0.25, 0.12};
                        p.previous.col(2) = Vector3{1, 0, 0.02};
                        p.previous.col(3) = Vector3{0.1, 1, -0.03};
                    }
                    else if constexpr(Type == 3)
                    {
                        p.previous.col(0) = Vector3{-0.4, 0, 0};
                        p.previous.col(1) = Vector3{0.6, 0, 0.03};
                        p.previous.col(2) = Vector3{0.1, -0.4, 0.12};
                        p.previous.col(3) = Vector3{0.15, 0.5, 0.14};
                    }
                    else
                        p.previous.col(0) = negative_axis ?
                                                Vector3{-0.15, 0.1, 0.03} :
                                                Vector3{0.1, 0.15, 0.03};
                    p.previous *= scale;
                    p.current = p.previous;
                    p.current.col(0) += (slip_case == 0 ? 0 :
                                         slip_case == 1 ? 0.0007 * scale :
                                                          0.02 * scale)
                                        * Vector3{0.8, -0.3, 0.4};
                    p.normal  = negative_axis ? Vector3{-1, 0, 0} :
                                                Vector3{0.2, 1, 0.1}.normalized();
                    p.scale   = scale;
                    p.mu      = mu;
                    p.epsilon = (slip_case == 0 ? 0.03 : 0.003) * scale;
                    p.step = (slip_case == 0 ? 1e-8 : 1e-6) * scale * step_factor;
                    probes.push_back(p);
                }
    constexpr int           W = 3 * NV<Type>;
    ct::DeviceBuffer<Probe> input;
    input.copy_from(probes);
    ct::DeviceBuffer<Float> output(probes.size() * 2 * W * W);
    auto                    kernel = full_matrix_kernel<Type>;
    const auto              count  = probes.size() * W * W;
    kernel<<<ct::best_grid_dim(count, kernel), ct::best_block_dim(kernel)>>>(
        input.cview(), output.view());
    std::vector<Float> values;
    output.copy_to(values);
    Float max_error = 0, max_asymmetry = 0;
    bool  good = true;
    for(size_t i = 0; i < probes.size(); ++i)
    {
        Eigen::Map<const Matrix<Float, W, W>> analytic(values.data() + i * 2 * W * W);
        Eigen::Map<const Matrix<Float, W, W>> fd(values.data() + i * 2 * W * W + W * W);
        const Float error = (analytic - fd).norm()
                            / std::max(Float{1e-12}, analytic.norm() + fd.norm());
        good = good && analytic.allFinite() && fd.allFinite() && error < 5e-7;
        max_error = std::max(max_error, error);
        max_asymmetry =
            std::max(max_asymmetry, (analytic - analytic.transpose()).norm());
    }
    std::cout << std::setprecision(17) << "MATRIX type=" << Type
              << " negative_axis=" << negative_axis << " cases=" << probes.size()
              << " entries=" << probes.size() * W * W << " max_relative=" << max_error
              << " max_asymmetry=" << max_asymmetry << " passed=" << good << std::endl;
    return good;
}

__global__ void plane_basis_probe(ct::BufferView<Vector3> out)
{
    if(threadIdx.x != 0 || blockIdx.x != 0)
        return;
    Vector3 first, second;
    sym::ipc_vertex_half_contact::compute_tan_basis(first, second, Vector3{-1, 0, 0});
    out(0) = first;
    out(1) = second;
}

TEST_CASE("full_friction_history_matrices_match_forward_gradients", "[diff][fd][friction][gpu]")
{
    REQUIRE(audit<0>());
    REQUIRE(audit<1>());
    REQUIRE(audit<2>());
    REQUIRE(audit<3>());
    REQUIRE(audit<4>());
    REQUIRE(audit<4>(true));
    ct::DeviceBuffer<Vector3> basis(2);
    plane_basis_probe<<<1, 1>>>(basis.view());
    std::vector<Vector3> value;
    basis.copy_to(value);
    CHECK(std::abs(value[0].norm() - 1) < 1e-12);
    CHECK(std::abs(value[1].norm() - 1) < 1e-12);
    CHECK(std::abs(value[0].dot(value[1])) < 1e-12);
}

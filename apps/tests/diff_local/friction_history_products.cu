#include <catch2/catch_test_macros.hpp>
#include <contact_system/contact_models/friction_history_product.h>
#include <contact_system/contact_parameter_records.h>
#include <contact_system/contact_models/codim_ipc_simplex_frictional_contact_function.h>
#include <contact_system/contact_models/ipc_vertex_half_plane_contact_function.h>
#include <vector>

using namespace uipc;
using namespace uipc::backend::cuda;
namespace cuda_tool = uipc::backend::cuda_tool;

namespace
{
struct Input
{
    Matrix<Float, 3, 4> current;
    Matrix<Float, 3, 4> previous;
    Matrix<Float, 3, 4> adjoint;
    Vector3             plane_position;
    Vector3             plane_normal;
    Float               kappa, mu, d_hat, thickness, epsilon, step;
};

template <int Type>
inline constexpr int N =
    Type == 4 ? 1 : friction_diff::VertexCount<static_cast<friction_diff::Kind>(Type)>;

template <int Type>
__device__ Vector<Float, 3 * N<Type>> upstream_gradient(const Input& input,
                                                        const Matrix<Float, 3, N<Type>>& previous)
{
    namespace IPC = sym::codim_ipc_contact;
    Vector<Float, 3 * N<Type>> result;
    const auto&                x = input.current;
    if constexpr(Type == 0)
        IPC::PP_friction_gradient(result,
                                  input.kappa,
                                  input.d_hat,
                                  input.thickness,
                                  input.mu,
                                  input.epsilon,
                                  previous.col(0),
                                  previous.col(1),
                                  x.col(0),
                                  x.col(1));
    else if constexpr(Type == 1)
        IPC::PE_friction_gradient(result,
                                  input.kappa,
                                  input.d_hat,
                                  input.thickness,
                                  input.mu,
                                  input.epsilon,
                                  previous.col(0),
                                  previous.col(1),
                                  previous.col(2),
                                  x.col(0),
                                  x.col(1),
                                  x.col(2));
    else if constexpr(Type == 2)
        IPC::PT_friction_gradient(result,
                                  input.kappa,
                                  input.d_hat,
                                  input.thickness,
                                  input.mu,
                                  input.epsilon,
                                  previous.col(0),
                                  previous.col(1),
                                  previous.col(2),
                                  previous.col(3),
                                  x.col(0),
                                  x.col(1),
                                  x.col(2),
                                  x.col(3));
    else if constexpr(Type == 3)
        IPC::EE_friction_gradient(result,
                                  input.kappa,
                                  input.d_hat,
                                  input.thickness,
                                  input.mu,
                                  input.epsilon,
                                  previous.col(0),
                                  previous.col(1),
                                  previous.col(2),
                                  previous.col(3),
                                  x.col(0),
                                  x.col(1),
                                  x.col(2),
                                  x.col(3));
    else
        sym::ipc_vertex_half_contact::PH_friction_gradient(result,
                                                           input.kappa,
                                                           input.d_hat,
                                                           input.thickness,
                                                           input.mu,
                                                           input.epsilon,
                                                           previous.col(0),
                                                           x.col(0),
                                                           input.plane_position,
                                                           input.plane_normal);
    return result;
}

template <int Type>
__global__ void friction_history_fd_kernel(cuda_tool::CBufferView<Input> inputs,
                                           cuda_tool::BufferView<Float>  output)
{
    constexpr int Width  = 3 * N<Type>;
    const auto    task   = blockIdx.x * blockDim.x + threadIdx.x;
    const auto    item   = task / Width;
    const auto    column = task % Width;
    if(item >= inputs.size())
        return;
    const auto&                     input = inputs(item);
    const Matrix<Float, 3, N<Type>> current =
        input.current.template leftCols<N<Type>>();
    const Matrix<Float, 3, N<Type>> previous =
        input.previous.template leftCols<N<Type>>();
    const Matrix<Float, 3, N<Type>> adjoint =
        input.adjoint.template leftCols<N<Type>>();
    Float analytic;
    if constexpr(Type == 4)
        analytic = friction_diff::plane_history_product(current.col(0),
                                                        previous.col(0),
                                                        adjoint.col(0),
                                                        input.plane_position,
                                                        input.plane_normal,
                                                        column,
                                                        input.kappa,
                                                        input.mu,
                                                        input.d_hat,
                                                        input.thickness,
                                                        input.epsilon);
    else
        analytic = friction_diff::history_product<static_cast<friction_diff::Kind>(Type)>(
            current,
            previous,
            adjoint,
            column,
            input.kappa,
            input.mu,
            input.d_hat,
            input.thickness,
            input.epsilon);
    Vector<Float, Width> derivative = Vector<Float, Width>::Zero();
    const Float          offsets[]  = {-2, -1, 1, 2};
    const Float          weights[]  = {1, -8, 8, -1};
    for(int sample = 0; sample < 4; ++sample)
    {
        auto perturbed = previous;
        perturbed(column % 3, column / 3) += offsets[sample] * input.step;
        derivative += weights[sample] * upstream_gradient<Type>(input, perturbed);
    }
    derivative /= 12 * input.step;
    Float numerical = 0;
    for(int vertex = 0; vertex < N<Type>; ++vertex)
        numerical += adjoint.col(vertex).dot(derivative.template segment<3>(3 * vertex));
    output(item * 2 * Width + column)         = analytic;
    output(item * 2 * Width + Width + column) = numerical;
}

template <int Type>
void check_history()
{
    std::vector<Input> inputs;
    for(Float scale : {Float{0.3}, Float{1}, Float{1.7}})
        for(Float mu : {Float{0}, Float{0.4}})
            for(int slip_case : {0, 1, 2})
                for(Float step_factor : {Float{1}, Float{0.5}})
                {
                    Input input{};
                    input.previous.setZero();
                    if constexpr(Type == 0)
                    {
                        input.previous.col(0) = Vector3{0.2, 0.15, 0.1};
                        input.previous.col(1) = Vector3{0.05, 0.1, 0.02};
                    }
                    else if constexpr(Type == 1)
                    {
                        input.previous.col(0) = Vector3{0.35, 0.08, 0.1};
                        input.previous.col(1) = Vector3{0, 0, 0};
                        input.previous.col(2) = Vector3{1, 0.04, 0.02};
                    }
                    else if constexpr(Type == 2)
                    {
                        input.previous.col(0) = Vector3{0.3, 0.25, 0.12};
                        input.previous.col(1) = Vector3{0, 0, 0};
                        input.previous.col(2) = Vector3{1, 0, 0.02};
                        input.previous.col(3) = Vector3{0.1, 1, -0.03};
                    }
                    else if constexpr(Type == 3)
                    {
                        input.previous.col(0) = Vector3{-0.4, 0, 0};
                        input.previous.col(1) = Vector3{0.6, 0, 0.03};
                        input.previous.col(2) = Vector3{0.1, -0.4, 0.12};
                        input.previous.col(3) = Vector3{0.15, 0.5, 0.14};
                    }
                    else
                        input.previous.col(0) = Vector3{0.1, 0.15, 0.03};
                    input.previous *= scale;
                    input.current    = input.previous;
                    const Float slip = slip_case == 0 ? 0 :
                                       slip_case == 1 ? 0.0007 * scale :
                                                        0.02 * scale;
                    input.current.col(0) += slip * Vector3{0.8, -0.3, 0.4};
                    for(int vertex = 0; vertex < 4; ++vertex)
                        input.adjoint.col(vertex) = Vector3{0.2 + vertex * 0.13,
                                                            -0.7 + vertex * 0.21,
                                                            0.1 - vertex * 0.17};
                    input.plane_position = Vector3::Zero();
                    input.plane_normal   = Vector3{0.2, 1, 0.1}.normalized();
                    input.kappa          = 30;
                    input.mu             = mu;
                    input.d_hat          = 0.3 * scale;
                    input.thickness      = 0.01 * scale;
                    input.epsilon = (slip_case == 0 ? 0.03 : 0.003) * scale;
                    input.step = (slip_case == 0 ? 1e-8 : 1e-6) * scale * step_factor;
                    inputs.push_back(input);
                }
    cuda_tool::DeviceBuffer<Input> device_inputs;
    device_inputs.copy_from(inputs);
    constexpr int                  Width = 3 * N<Type>;
    cuda_tool::DeviceBuffer<Float> device_output(inputs.size() * 2 * Width);
    auto                           kernel = friction_history_fd_kernel<Type>;
    kernel<<<cuda_tool::best_grid_dim(inputs.size() * Width, kernel), cuda_tool::best_block_dim(kernel)>>>(
        device_inputs.cview(), device_output.view());
    std::vector<Float> values;
    device_output.copy_to(values);
    for(SizeT i = 0; i < inputs.size(); ++i)
    {
        const Eigen::Map<const Vector<Float, Width>> analytic(values.data() + i * 2 * Width);
        const Eigen::Map<const Vector<Float, Width>> numerical(
            values.data() + i * 2 * Width + Width);
        const Float error = (analytic - numerical).norm()
                            / std::max(Float{1e-12}, analytic.norm() + numerical.norm());
        INFO("contact type=" << Type << ", case=" << i << ", step=" << inputs[i].step);
        REQUIRE(analytic.allFinite());
        REQUIRE(numerical.allFinite());
        REQUIRE(error < 2e-6);
    }
}
}  // namespace

namespace
{
template <int L, int N, bool Friction>
__global__ void material_records_probe(cuda_tool::CDense2D<DiffContactCoeff> table,
                                       cuda_tool::TripletMatrixView<Float, 3, 1> output)
{
    const int            contact = threadIdx.x;
    Vector<IndexT, N>    ids, vertices;
    Vector<Float, 3 * N> dk, dm;
    for(int v = 0; v < N; ++v)
    {
        ids(v)      = v;
        vertices(v) = N * contact + v;
        dk.template segment<3>(3 * v).setConstant(1 + N * contact + v);
        dm.template segment<3>(3 * v).setConstant(-2 - N * contact - v);
    }
    if constexpr(Friction)
        diff_contact::write_averaged_parameters<L, N>(
            contact, 2, output, table, ids, vertices, dk, dm);
    else
        diff_contact::write_averaged_parameters<L, N>(contact, 2, output, table, ids, vertices, dk);
}

template <int L, int N, bool Friction>
void check_material_records()
{
    constexpr int                 pairs = L * (N - L), P = 3;
    std::vector<DiffContactCoeff> coefficients(N * N);
    for(int l = 0; l < L; ++l)
        for(int r = L; r < N; ++r)
        {
            // Repeat indices, leave a stiffness unbound, and share an index
            // between a friction coefficient and a resistance.
            auto& p      = coefficients[l * N + r];
            p.diff_kappa = r == N - 1 ? -1 : l % 2;
            p.diff_mu    = r % 2 == 0 ? 2 : 0;
        }
    cuda_tool::DeviceBuffer2D<DiffContactCoeff> table(cuda_tool::Extent2D{N, N});
    table.view().copy_from(coefficients.data());
    const int count = 2 * N * pairs * (Friction ? 2 : 1);
    cuda_tool::DeviceTripletMatrix<Float, 3, 1> records;
    records.resize(2 * N, P, count);
    material_records_probe<L, N, Friction><<<1, 2>>>(table.cviewer(), records.view());
    std::vector<int>     rows(count), cols(count);
    std::vector<Vector3> values(count);
    records.row_indices().copy_to(rows.data());
    records.col_indices().copy_to(cols.data());
    records.values().copy_to(values.data());
    std::vector<Vector3> assembled(2 * N * P, Vector3::Zero());
    for(int i = 0; i < count; ++i)
    {
        REQUIRE(rows[i] >= 0);
        REQUIRE(rows[i] < 2 * N);
        REQUIRE(cols[i] >= 0);
        REQUIRE(cols[i] < P);
        assembled[rows[i] * P + cols[i]] += values[i];
    }
    for(int row = 0; row < 2 * N; ++row)
        for(int p = 0; p < P; ++p)
        {
            Float expected = 0;
            for(int l = 0; l < L; ++l)
                for(int r = L; r < N; ++r)
                {
                    const auto& coeff = coefficients[l * N + r];
                    if(coeff.diff_kappa == p)
                        expected += 1 + row;
                    if(Friction && coeff.diff_mu == p)
                        expected -= 2 + row;
                }
            CHECK((assembled[row * P + p].array() - expected / pairs).abs().maxCoeff() < 1e-12);
        }
}
}  // namespace

TEST_CASE("mixed material parameter records match the forward pair average", "[diff][friction][gpu]")
{
    SECTION("point-edge")
    {
        check_material_records<1, 3, false>();
        check_material_records<1, 3, true>();
    }
    SECTION("point-triangle")
    {
        check_material_records<1, 4, false>();
        check_material_records<1, 4, true>();
    }
    SECTION("edge-edge")
    {
        check_material_records<2, 4, false>();
        check_material_records<2, 4, true>();
    }
}

TEST_CASE("friction_history_products_match_actual_forward_gradient", "[diff][fd][friction][gpu]")
{
    SECTION("point-point")
    {
        check_history<0>();
    }
    SECTION("point-edge")
    {
        check_history<1>();
    }
    SECTION("point-triangle")
    {
        check_history<2>();
    }
    SECTION("edge-edge")
    {
        check_history<3>();
    }
    SECTION("fixed plane")
    {
        check_history<4>();
    }
}

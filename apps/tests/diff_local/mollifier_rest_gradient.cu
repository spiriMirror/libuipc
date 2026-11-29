#include <catch2/catch_test_macros.hpp>
#include <uipc/common/vector.h>
#include <contact_system/contact_models/mollifier_rest_gradient.h>

using namespace uipc;
using namespace uipc::backend::cuda;
namespace ct = uipc::backend::cuda_tool;
namespace
{
struct Probe
{
    Vector12 current, rest, adjoint;
    Float    kappa, d_hat, thickness, step;
};
struct Result
{
    Vector12 analytic, finite_difference;
};

__device__ Float native_product(const Probe& p, const Vector12& rest)
{
    const Vector3 a0 = p.current.head<3>(), a1 = p.current.segment<3>(3),
                  b0 = p.current.segment<3>(6), b1 = p.current.tail<3>();
    const auto flag = distance::edge_edge_distance_flag(a0, a1, b0, b1);
    Vector12   g;
    sym::codim_ipc_simplex_contact::mollified_EE_barrier_gradient(g,
                                                                  flag,
                                                                  p.kappa,
                                                                  p.d_hat,
                                                                  p.thickness,
                                                                  rest.head<3>(),
                                                                  rest.segment<3>(3),
                                                                  rest.segment<3>(6),
                                                                  rest.tail<3>(),
                                                                  a0,
                                                                  a1,
                                                                  b0,
                                                                  b1);
    return -p.adjoint.dot(g);
}

__global__ void probe_kernel(ct::CBufferView<Probe> input, ct::BufferView<Result> output)
{
    const auto i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i >= input.size())
        return;
    const auto p = input(i);
    Result     r;
    r.analytic = contact_diff::mollifier_rest_gradient(
        p.current, p.rest, p.adjoint, p.kappa, p.d_hat, p.thickness);
    for(int k = 0; k < 12; ++k)
    {
        Vector12 a = p.rest, b = p.rest, c = p.rest, d = p.rest;
        a(k) -= 2 * p.step;
        b(k) -= p.step;
        c(k) += p.step;
        d(k) += 2 * p.step;
        r.finite_difference(k) = (native_product(p, a) - 8 * native_product(p, b)
                                  + 8 * native_product(p, c) - native_product(p, d))
                                 / (12 * p.step);
    }
    output(i) = r;
}
}  // namespace

TEST_CASE("mollified_normal_contact_rest_threshold_derivative", "[diff][fd][contact][gpu]")
{
    vector<Probe> probes;
    vector<bool>  nonzero;
    for(Float scale : {Float{.1}, Float{1}, Float{3}})
        for(Float angle : {Float{0}, Float{.02}, Float{.2}})
            for(Float thickness : {Float{0}, Float{.0001}})
                for(Float step : {Float{1e-5}, Float{3e-6}})
                {
                    Probe p;
                    p.current << 0, 0, 0, 1, 0, 0, .1, -angle / 2, .0005, 1.1,
                        angle / 2, .0005;
                    p.rest << 0, 0, 0, 1.2, .15, .05, 0, 0, 1, .9, .1, 1.1;
                    p.current *= scale;
                    p.rest *= scale;
                    p.adjoint   = Vector12::LinSpaced(-.6, .8);
                    p.kappa     = 1e6;
                    p.d_hat     = .002 * scale;
                    p.thickness = thickness * scale;
                    p.step      = step * scale;
                    probes.push_back(p);
                    nonzero.push_back(angle == Float{.02});
                }
    ct::DeviceBuffer<Probe> input;
    input.copy_from(probes);
    ct::DeviceBuffer<Result> output(probes.size());
    probe_kernel<<<(probes.size() + 31) / 32, 32>>>(input.cview(), output.view());
    vector<Result> results;
    output.copy_to(results);
    for(SizeT i = 0; i < results.size(); ++i)
    {
        const auto& r = results[i];
        INFO("probe=" << i << ", analytic=" << r.analytic.norm()
                      << ", FD=" << r.finite_difference.norm());
        REQUIRE(r.analytic.allFinite());
        REQUIRE(r.finite_difference.allFinite());
        CHECK((r.analytic - r.finite_difference).norm()
              < 1e-9 + 1e-5 * r.finite_difference.norm());
        if(nonzero[i])
            CHECK(r.finite_difference.norm() > 1e-7);
        else
            CHECK(r.analytic.norm() < 1e-12);
    }
}

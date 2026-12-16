/*
 * NVIDIA contributions: assembly and energy launches on the provided streams.
 *
 * The NVIDIA notice applies to the contributions described above, not to the
 * pre-existing libuipc or other contributors' code.
 */

/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <finite_element/fem_3d_constitution.h>
#include <finite_element/constitutions/arap_function.h>
#include <finite_element/constitutions/tet_diff_reporter.h>
#include <finite_element/fem_utils.h>
#include <kernel_cout.h>
#include <cuda_tool/cuda_tool.h>
#include <Eigen/Dense>
#include <utils/make_spd.h>
#include <utils/matrix_assembler.h>
#include <sim_engine.h>

namespace uipc::backend::cuda
{
namespace
{
    namespace ARAP = sym::arap_3d;

    constexpr SizeT StencilSize     = 4;
    constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    __global__ void ARAP3D_do_compute_energy_kernel(cuda_tool::CBufferView<Float> kappas,
                                                    cuda_tool::BufferView<Float> energies,
                                                    cuda_tool::CBufferView<Vector4i> indices,
                                                    cuda_tool::CBufferView<Vector3> xs,
                                                    cuda_tool::CBufferView<Matrix3x3> Dm_invs,
                                                    cuda_tool::CBufferView<Float> volumes,
                                                    Float dt,
                                                    int   n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        const Vector4i&  tet    = indices(I);
        const Matrix3x3& Dm_inv = Dm_invs(I);

        const Vector3& x0 = xs(tet(0));
        const Vector3& x1 = xs(tet(1));
        const Vector3& x2 = xs(tet(2));
        const Vector3& x3 = xs(tet(3));

        auto F = fem::F(x0, x1, x2, x3, Dm_inv);

        Float E;

        ARAP::E(E, kappas(I) * dt * dt, volumes(I), F);
        energies(I) = E;
    }

    template <bool ProjectHessian>
    __global__ void ARAP3D_do_compute_gradient_hessian_kernel(
        cuda_tool::CBufferView<Float>          kappas,
        cuda_tool::CBufferView<Vector4i>       indices,
        cuda_tool::CBufferView<Vector3>        xs,
        cuda_tool::CBufferView<Matrix3x3>      Dm_invs,
        cuda_tool::DoubletVectorView<Float, 3> G3s,
        cuda_tool::TripletMatrixView<Float, 3> H3x3s,
        cuda_tool::CBufferView<Float>          volumes,
        Float                                  dt,
        bool                                   gradient_only,
        int                                    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        const Vector4i&  tet    = indices(I);
        const Matrix3x3& Dm_inv = Dm_invs(I);

        const Vector3& x0 = xs(tet(0));
        const Vector3& x1 = xs(tet(1));
        const Vector3& x2 = xs(tet(2));
        const Vector3& x3 = xs(tet(3));

        auto F = fem::F(x0, x1, x2, x3, Dm_inv);

        auto kt2 = kappas(I) * dt * dt;
        auto v   = volumes(I);

        Vector9 dEdF;
        ARAP::dEdF(dEdF, kt2, v, F);

        Matrix9x12 dFdx = fem::dFdx(Dm_inv);
        Vector12   G12  = dFdx.transpose() * dEdF;

        DoubletVectorAssembler DVA{G3s};
        DVA.segment<StencilSize>(I * StencilSize).write(tet, G12);

        if(gradient_only)
            return;

        Matrix9x9 ddEddF;
        ARAP::ddEddF(ddEddF, kt2, v, F, ProjectHessian);
        Matrix12x12            H12x12 = dFdx.transpose() * ddEddF * dFdx;
        TripletMatrixAssembler TMA{H3x3s};
        TMA.half_block<StencilSize>(I * HalfHessianSize).write(tet, H12x12);
    }

    struct ArapTetLaw
    {
        static constexpr int         MaterialCount = 1;
        static constexpr const char* names[]       = {"diff/kappa"};

        template <class Constitution>
        static auto first_buffer(Constitution& model)
        {
            return model.kappas.view();
        }
        template <class Constitution>
        static cuda_tool::BufferView<Float> second_buffer(Constitution&)
        {
            return {};
        }
        template <class Constitution>
        static void validate(const Constitution&, SizeT, Vector2i indices, span<const Float> parameters)
        {
            if(indices(0) < 0)
                return;
            const Float kappa = parameters[indices(0)];
            UIPC_ASSERT_THROW(std::isfinite(kappa) && kappa >= 0,
                              "ARAP stiffness must be finite and nonnegative");
        }
        static __device__ Vector12 material_column(const Vector12& X, const Vector12& Y, int)
        {
            const Matrix3x3 Dm     = tet_diff::edges(Y);
            const Matrix3x3 B      = cuda_tool::eigen::inverse(Dm);
            const Matrix3x3 F      = tet_diff::edges(X) * B;
            const Float     volume = std::abs(Dm.determinant()) / 6;
            Vector9         gradient;
            // The forward gradient is exactly linear in kappa, even at kappa=0.
            ARAP::dEdF(gradient, Float{1}, volume, F);
            return fem::dFdx(B).transpose() * gradient;
        }
        static __device__ tet_diff::RestDerivative rest_column(
            const Vector12& X, const Vector12& Y, Float kappa, Float, int column)
        {
            const auto geometry = tet_diff::rest_geometry_derivative(X, Y, column);
            const Matrix3x3& F  = geometry.deformation;
            const Matrix3x3& dF = geometry.deformation_derivative;

            // Differentiate the same closest rotation as in the forward stress.
            // For F=U diag(s) V^T, dR=U Omega V^T. The denominator is a sum
            // of signed singular values, not their difference: repeated
            // positive singular values are regular.
            Matrix3x3 U, V;
            Vector3   s;
            svd(F, U, s, V);
            const Matrix3x3 M     = U.transpose() * dF * V;
            Matrix3x3       omega = Matrix3x3::Zero();
            for(int i = 0; i < 3; ++i)
                for(int j = i + 1; j < 3; ++j)
                {
                    const Float sum = s(i) + s(j);
                    omega(i, j)     = std::abs(sum) > Float(1e-12) ?
                                          (M(i, j) - M(j, i)) / sum :
                                          Float(0);
                    omega(j, i)     = -omega(i, j);
                }
            const Matrix3x3 P  = 2 * kappa * (F - U * V.transpose());
            const Matrix3x3 dP = 2 * kappa * (dF - U * omega * V.transpose());
            return tet_diff::map_rest_derivative(geometry, P, dP);
        }
    };
}  // namespace

class ARAP3D final : public FEM3DConstitution
{
  public:
    // Constitution UID by libuipc specification
    static constexpr U64   ConstitutionUID = 9;
    static constexpr SizeT StencilSize     = 4;
    static constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    using FEM3DConstitution::FEM3DConstitution;

    vector<Float> h_kappas;

    cuda_tool::DeviceBuffer<Float> kappas;

    virtual U64 get_uid() const noexcept override { return ConstitutionUID; }

    virtual void do_build(BuildInfo& info) override {}

    virtual void do_report_extent(ReportExtentInfo& info) override
    {
        info.energy_count(kappas.size());
        info.gradient_count(kappas.size() * StencilSize);
        if(info.gradient_only())
            return;
        info.hessian_count(kappas.size() * HalfHessianSize);
    }

    virtual void do_init(FiniteElementMethod::FilteredInfo& info) override
    {
        using ForEachInfo = FiniteElementMethod::ForEachInfo;

        auto geo_slots = world().scene().geometries();

        auto N = info.primitive_count();

        h_kappas.resize(N);

        info.for_each(
            geo_slots,
            [](geometry::SimplicialComplex& sc) -> auto
            {
                auto kappa = sc.tetrahedra().find<Float>("kappa");
                UIPC_ASSERT(kappa, "Can't find attribute `kappa` on tetrahedra, why can it happen?");
                return kappa->view();
            },
            [&](const ForEachInfo& I, Float kappa)
            { h_kappas[I.global_index()] = kappa; });

        kappas.resize(N);
        kappas.view().copy_from(h_kappas.data());
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        auto k = ARAP3D_do_compute_energy_kernel;
        int  n = (int)info.indices().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                kappas.cview(),
                info.energies(),
                info.indices(),
                info.xs(),
                info.Dm_invs(),
                info.rest_volumes(),
                info.dt(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        auto k = engine().is_backward() ?
                     ARAP3D_do_compute_gradient_hessian_kernel<false> :
                     ARAP3D_do_compute_gradient_hessian_kernel<true>;
        int  n = (int)info.indices().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                kappas.cview(),
                info.indices(),
                info.xs(),
                info.Dm_invs(),
                info.gradients(),
                info.hessians(),
                info.rest_volumes(),
                info.dt(),
                info.gradient_only(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
};

REGISTER_SIM_SYSTEM(ARAP3D);

class DiffARAP3D final : public TetDiffReporter<ARAP3D, ArapTetLaw>
{
  public:
    using TetDiffReporter::TetDiffReporter;
};

REGISTER_SIM_SYSTEM(DiffARAP3D);
}  // namespace uipc::backend::cuda

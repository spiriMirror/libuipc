/*
 * NVIDIA contributions: cached constant joint Hessians, side-stream launches
 * and one-warp launch shapes.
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

#include <affine_body/inter_affine_body_constitution.h>
#include <affine_body/constitutions/affine_body_fixed_joint_function.h>
#include <uipc/builtin/attribute_name.h>
#include <utils/make_spd.h>
#include <utils/matrix_assembler.h>
#include <affine_body/static_joint_mass_products.h>
#include <limits>

namespace uipc::backend::cuda
{
namespace
{
    namespace FJ = sym::affine_body_fixed_joint;

    using Vector24    = Vector<Float, 24>;
    using Matrix24x24 = Matrix<Float, 24, 24>;

    __global__ void affine_body_fixed_joint_compute_energy_kernel(
        cuda_tool::CBufferView<Vector2i>            body_ids,
        cuda_tool::CBufferView<Vector6>             rest_cs,
        cuda_tool::CBufferView<Vector6>             rest_ts,
        cuda_tool::CBufferView<Vector6>             rest_ns,
        cuda_tool::CBufferView<Vector6>             rest_bs,
        cuda_tool::CBufferView<Float>               strength_ratio,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> body_masses,
        cuda_tool::CBufferView<Vector12>            qs,
        cuda_tool::BufferView<Float>                Es,
        int                                         n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector2i bids  = body_ids(I);
        Float    kappa = strength_ratio(I)
                      * (body_masses(bids(0)).mass() + body_masses(bids(1)).mass());

        Vector12 qi = qs(bids(0));
        Vector12 qj = qs(bids(1));

        auto& rest_c = rest_cs(I);
        auto& rest_t = rest_ts(I);
        auto& rest_n = rest_ns(I);
        auto& rest_b = rest_bs(I);

        Vector9 Fr_val;
        FJ::Fr<Float>(Fr_val,
                      rest_t.segment<3>(0),
                      rest_n.segment<3>(0),
                      rest_b.segment<3>(0),
                      qi,
                      rest_t.segment<3>(3),
                      rest_n.segment<3>(3),
                      rest_b.segment<3>(3),
                      qj);
        Float Er_val;
        FJ::Er(Er_val, kappa, Fr_val);

        Vector3 Ft_val;
        FJ::Ft<Float>(Ft_val, rest_c.segment<3>(0), qi, rest_c.segment<3>(3), qj);
        Float Et_val;
        FJ::Et(Et_val, kappa, Ft_val);

        Es(I) = Er_val + Et_val;
    }

    __global__ void affine_body_fixed_joint_compute_gradient_hessian_kernel(
        cuda_tool::CBufferView<Vector2i>            body_ids,
        cuda_tool::CBufferView<Vector6>             rest_cs,
        cuda_tool::CBufferView<Vector6>             rest_ts,
        cuda_tool::CBufferView<Vector6>             rest_ns,
        cuda_tool::CBufferView<Vector6>             rest_bs,
        cuda_tool::CBufferView<Float>               strength_ratio,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> body_masses,
        cuda_tool::CBufferView<Vector12>            qs,
        cuda_tool::DoubletVectorView<Float, 12>     G12s,
        cuda_tool::TripletMatrixView<Float, 12>     H12x12s,
        cuda_tool::BufferView<Float>                cached_kappas,
        cuda_tool::BufferView<Matrix24x24>          cached_hessians,
        bool                                        gradient_only,
        SizeT                                       HalfHessianSize,
        int                                         n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector2i bids  = body_ids(I);
        Float    kappa = strength_ratio(I)
                      * (body_masses(bids(0)).mass() + body_masses(bids(1)).mass());

        Vector12 qi = qs(bids(0));
        Vector12 qj = qs(bids(1));

        auto& rest_c = rest_cs(I);
        auto& rest_t = rest_ts(I);
        auto& rest_n = rest_ns(I);
        auto& rest_b = rest_bs(I);

        // Rotation gradient
        Vector9 Fr_val;
        FJ::Fr<Float>(Fr_val,
                      rest_t.segment<3>(0),
                      rest_n.segment<3>(0),
                      rest_b.segment<3>(0),
                      qi,
                      rest_t.segment<3>(3),
                      rest_n.segment<3>(3),
                      rest_b.segment<3>(3),
                      qj);

        Vector9 dEdFr_val;
        FJ::dEdFr(dEdFr_val, kappa, Fr_val);

        Vector24 JrT_Gr_val;
        FJ::JrT_Gr<Float>(JrT_Gr_val,
                          dEdFr_val,
                          rest_t.segment<3>(0),
                          rest_n.segment<3>(0),
                          rest_b.segment<3>(0),
                          qi,
                          rest_t.segment<3>(3),
                          rest_n.segment<3>(3),
                          rest_b.segment<3>(3),
                          qj);

        // Translation gradient
        Vector3 Ft_val;
        FJ::Ft<Float>(Ft_val, rest_c.segment<3>(0), qi, rest_c.segment<3>(3), qj);

        Vector3 dEdFt_val;
        FJ::dEdFt(dEdFt_val, kappa, Ft_val);

        Vector24 JtT_Gt_val;
        FJ::JtT_Gt<Float>(JtT_Gt_val, dEdFt_val, rest_c.segment<3>(0), rest_c.segment<3>(3));

        Vector24               G = JrT_Gr_val + JtT_Gt_val;
        DoubletVectorAssembler DVA{G12s};
        Vector2i               indices = {bids(0), bids(1)};
        DVA.segment<2>(2 * I).write(indices, G);

        if(!gradient_only)
        {
            // Fr and Ft are linear in q and the energies quadratic in them, so
            // the Hessian depends only on kappa and the rest frames. It is
            // computed once and replayed while kappa is unchanged; do_init,
            // the only writer of the rest frames, clears the cache.
            Matrix24x24 H;
            if(cached_kappas(I) == kappa)
            {
                H = cached_hessians(I);
            }
            else
            {
                Matrix9x9 ddEdFr_val;
                FJ::ddEdFr(ddEdFr_val, kappa, Fr_val);
                make_spd(ddEdFr_val);

                Matrix24x24 JrT_Hr_Jr_val;
                FJ::JrT_Hr_Jr<Float>(JrT_Hr_Jr_val,
                                     ddEdFr_val,
                                     rest_t.segment<3>(0),
                                     rest_n.segment<3>(0),
                                     rest_b.segment<3>(0),
                                     qi,
                                     rest_t.segment<3>(3),
                                     rest_n.segment<3>(3),
                                     rest_b.segment<3>(3),
                                     qj);

                Matrix3x3 ddEdFt_val;
                FJ::ddEdFt(ddEdFt_val, kappa, Ft_val);
                make_spd(ddEdFt_val);

                Matrix24x24 JtT_Ht_Jt_val;
                FJ::JtT_Ht_Jt<Float>(JtT_Ht_Jt_val,
                                     ddEdFt_val,
                                     rest_c.segment<3>(0),
                                     rest_c.segment<3>(3));

                H                  = JrT_Hr_Jr_val + JtT_Ht_Jt_val;
                cached_hessians(I) = H;
                cached_kappas(I)   = kappa;
            }
            TripletMatrixAssembler TMA{H12x12s};
            TMA.half_block<2>(HalfHessianSize * I).write(indices, H);
        }
    }
}  // namespace

class AffineBodyFixedJoint final : public InterAffineBodyConstitution
{
  public:
    static constexpr U64   ConstitutionUID = 25;
    static constexpr SizeT HalfHessianSize = 2 * (2 + 1) / 2;
    using InterAffineBodyConstitution::InterAffineBodyConstitution;

    SimSystemSlot<AffineBodyDynamics> affine_body_dynamics;

    cuda_tool::DeviceBuffer<Vector2i> body_ids;
    cuda_tool::DeviceBuffer<Vector6> rest_cs;  // midpoint in body-local frame [ci_bar | cj_bar]
    cuda_tool::DeviceBuffer<Vector6> rest_ts;  // t_bar in body space
    cuda_tool::DeviceBuffer<Vector6> rest_ns;  // n_bar in body space
    cuda_tool::DeviceBuffer<Vector6> rest_bs;  // b_bar in body space
    cuda_tool::DeviceBuffer<Float>   strength_ratios;

    using Vector24    = Vector<Float, 24>;
    using Matrix24x24 = Matrix<Float, 24, 24>;

    // Hessian cache: the kappa each joint's Hessian was computed with (NaN
    // until the first Hessian evaluation) and that Hessian.
    cuda_tool::DeviceBuffer<Float>       cached_kappas;
    cuda_tool::DeviceBuffer<Matrix24x24> cached_hessians;

    vector<Vector2i> h_body_ids;
    vector<Vector6>  h_rest_cs;
    vector<Vector6>  h_rest_ts;
    vector<Vector6>  h_rest_ns;
    vector<Vector6>  h_rest_bs;
    vector<Float>    h_strength_ratios;

    void do_build(BuildInfo& info) override
    {
        affine_body_dynamics = require<AffineBodyDynamics>();
    }

    void do_init(FilteredInfo& info) override
    {
        auto geo_slots = world().scene().geometries();

        list<Vector2i> body_ids_list;
        list<Vector6>  rest_c_list;
        list<Vector6>  rest_t_list;
        list<Vector6>  rest_n_list;
        list<Vector6>  rest_b_list;
        list<Float>    strength_ratio_list;

        info.for_each(
            geo_slots,
            [&](geometry::Geometry& geo)
            {
                auto sc = geo.as<geometry::SimplicialComplex>();

                auto l_geo_id       = sc->vertices().find<IndexT>("l_geo_id");
                auto l_geo_id_view  = l_geo_id->view();
                auto r_geo_id       = sc->vertices().find<IndexT>("r_geo_id");
                auto r_geo_id_view  = r_geo_id->view();
                auto l_inst_id      = sc->vertices().find<IndexT>("l_inst_id");
                auto l_inst_id_view = l_inst_id->view();
                auto r_inst_id      = sc->vertices().find<IndexT>("r_inst_id");
                auto r_inst_id_view = r_inst_id->view();
                auto strength_ratio_view =
                    sc->vertices().find<Float>("strength_ratio")->view();

                auto pos0_attr = sc->vertices().find<Vector3>("l_position");
                auto pos1_attr = sc->vertices().find<Vector3>("r_position");
                const bool use_local_positions = pos0_attr && pos1_attr;

                auto        Ps       = sc->positions().view();
                const SizeT n_joints = sc->vertices().size();
                for(SizeT i = 0; i < n_joints; ++i)
                {
                    IndexT l_gid = l_geo_id_view[i];
                    IndexT r_gid = r_geo_id_view[i];
                    IndexT l_iid = l_inst_id_view[i];
                    IndexT r_iid = r_inst_id_view[i];

                    body_ids_list.push_back({info.body_id(l_gid, l_iid),
                                             info.body_id(r_gid, r_iid)});

                    Transform LT{info.body_geo(geo_slots, l_gid)->transforms().view()[l_iid]};
                    Transform RT{info.body_geo(geo_slots, r_gid)->transforms().view()[r_iid]};

                    // rest_cs: matching attachment points in each body's local frame
                    Vector6 rest_c;
                    if(use_local_positions)
                    {
                        rest_c.segment<3>(0) = pos0_attr->view()[i];
                        rest_c.segment<3>(3) = pos1_attr->view()[i];
                    }
                    else
                    {
                        Vector3 mid_point    = Ps[i];
                        rest_c.segment<3>(0) = LT.inverse() * mid_point;
                        rest_c.segment<3>(3) = RT.inverse() * mid_point;
                    }
                    rest_c_list.push_back(rest_c);

                    // t, n, b: coordinate axes in body space
                    Matrix3x3 LR = LT.rotation();
                    Matrix3x3 RR = RT.rotation();

                    Vector6 rest_t;
                    rest_t.segment<3>(0) = LR.inverse() * Vector3(1, 0, 0);
                    rest_t.segment<3>(3) = RR.inverse() * Vector3(1, 0, 0);
                    rest_t_list.push_back(rest_t);

                    Vector6 rest_n;
                    rest_n.segment<3>(0) = LR.inverse() * Vector3(0, 1, 0);
                    rest_n.segment<3>(3) = RR.inverse() * Vector3(0, 1, 0);
                    rest_n_list.push_back(rest_n);

                    Vector6 rest_b;
                    rest_b.segment<3>(0) = LR.inverse() * Vector3(0, 0, 1);
                    rest_b.segment<3>(3) = RR.inverse() * Vector3(0, 0, 1);
                    rest_b_list.push_back(rest_b);
                }

                std::ranges::copy(strength_ratio_view,
                                  std::back_inserter(strength_ratio_list));
            });

        auto move_to = [](auto& dst, auto& src)
        {
            dst.resize(src.size());
            std::ranges::move(src, dst.begin());
        };

        move_to(h_body_ids, body_ids_list);
        move_to(h_rest_cs, rest_c_list);
        move_to(h_rest_ts, rest_t_list);
        move_to(h_rest_ns, rest_n_list);
        move_to(h_rest_bs, rest_b_list);
        move_to(h_strength_ratios, strength_ratio_list);

        body_ids.copy_from(h_body_ids);
        rest_cs.copy_from(h_rest_cs);
        rest_ts.copy_from(h_rest_ts);
        rest_ns.copy_from(h_rest_ns);
        rest_bs.copy_from(h_rest_bs);
        strength_ratios.copy_from(h_strength_ratios);

        cached_kappas.resize_discard(h_body_ids.size());
        cached_kappas.fill(std::numeric_limits<Float>::quiet_NaN());
        cached_hessians.resize_discard(h_body_ids.size());
    }

    void do_report_energy_extent(EnergyExtentInfo& info) override
    {
        info.energy_count(body_ids.size());
    }

    void do_compute_energy(ComputeEnergyInfo& info) override
    {
        int n = (int)body_ids.size();
        if(n > 0)
        {
            auto k = affine_body_fixed_joint_compute_energy_kernel;
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                body_ids.cview(),
                rest_cs.cview(),
                rest_ts.cview(),
                rest_ns.cview(),
                rest_bs.cview(),
                strength_ratios.cview(),
                info.body_masses(),
                info.qs(),
                info.energies(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    void do_report_gradient_hessian_extent(GradientHessianExtentInfo& info) override
    {
        info.gradient_count(2 * body_ids.size());
        if(info.gradient_only())
            return;
        info.hessian_count(HalfHessianSize * body_ids.size());
    }

    void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        auto gradient_only = info.gradient_only();
        int  n             = (int)body_ids.size();
        if(n > 0)
        {
            auto k = affine_body_fixed_joint_compute_gradient_hessian_kernel;
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                body_ids.cview(),
                rest_cs.cview(),
                rest_ts.cview(),
                rest_ns.cview(),
                rest_bs.cview(),
                strength_ratios.cview(),
                info.body_masses(),
                info.qs(),
                info.gradients(),
                info.hessians(),
                cached_kappas.view(),
                cached_hessians.view(),
                gradient_only,
                HalfHessianSize,
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    };

    U64 get_uid() const noexcept override { return ConstitutionUID; }
};
REGISTER_SIM_SYSTEM(AffineBodyFixedJoint);
class FixedJointMassProducts final
    : public StaticJointMassProducts<AffineBodyFixedJoint, true>
{
    using Base = StaticJointMassProducts<AffineBodyFixedJoint, true>;

  public:
    using Base::Base;
};
REGISTER_SIM_SYSTEM(FixedJointMassProducts);
}  // namespace uipc::backend::cuda

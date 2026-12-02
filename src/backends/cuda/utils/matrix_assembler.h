/*
 * NVIDIA contributions: blockwise Hessian write-out and PSD reconstruction
 * directly into sparse blocks.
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

#pragma once
#include <type_define.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda
{
template <int M, int N>
UIPC_GENERIC void zero_out(Vector<Float, M>& Vec, const Vector<IndexT, N>& zero_out_flag)
    requires(M % N == 0)
{
    constexpr int Segment = M / N;
    for(int i = 0; i < N; ++i)
    {
        if(zero_out_flag(i))
            Vec.template segment<Segment>(i * Segment).setZero();
    }
}

template <int M, int N>
UIPC_GENERIC void zero_out(Matrix<Float, M, M>& Mat, const Vector<IndexT, N>& zero_out_flag)
    requires(M % N == 0)
{
    constexpr int Segment = M / N;
    for(int i = 0; i < N; ++i)
    {
        for(int j = 0; j < N; ++j)
        {
            if(zero_out_flag(i) || zero_out_flag(j))
                Mat.template block<Segment, Segment>(i * Segment, j * Segment).setZero();
        }
    }
}
template <typename T>
class DenseVectorAssembler
{
  public:
    UIPC_GENERIC DenseVectorAssembler(const cuda_tool::DenseVectorViewer<T>& dense)
        : m_dense(dense)
    {
    }

    template <int M, int N>
    UIPC_DEVICE void atomic_add(const Vector<IndexT, N>& indices,
                                const Vector<IndexT, N>& ignore,
                                const Vector<Float, M>&  G3N)
        requires(N >= 2 && M % N == 0)
    {
        constexpr int SegmentDim = M / N;
        using SegmentVector      = Vector<Float, SegmentDim>;
#pragma unroll
        for(int i = 0; i < N; ++i)
        {
            int dst = indices(i);
            if(ignore(i))
                continue;
            SegmentVector G = G3N.template segment<SegmentDim>(i * SegmentDim);

            m_dense
                .template segment<SegmentDim>(dst * SegmentDim)  //
                .template atomic_add<SegmentDim>(G);
        }
    }

    template <int M, int N>
    UIPC_DEVICE void atomic_add(const Vector<IndexT, N>& indices,
                                const Vector<Float, M>&  G3N)
        requires(N >= 2 && M % N == 0)
    {
        constexpr int SegmentDim = M / N;
        using SegmentVector      = Vector<Float, SegmentDim>;
#pragma unroll
        for(int i = 0; i < N; ++i)
        {
            int           dst = indices(i);
            SegmentVector G = G3N.template segment<SegmentDim>(i * SegmentDim);

            m_dense
                .template segment<SegmentDim>(dst * SegmentDim)  //
                .template atomic_add<SegmentDim>(G);
        }
    }

  private:
    const cuda_tool::DenseVectorViewer<T>& m_dense;
};

// CTAD
template <typename T>
DenseVectorAssembler(const cuda_tool::DenseVectorViewer<T>&) -> DenseVectorAssembler<T>;

template <typename T, int SegmentDim>
class DoubletVectorAssembler
{
  public:
    using ElementVector = Eigen::Matrix<T, SegmentDim, 1>;

    UIPC_GENERIC DoubletVectorAssembler(const cuda_tool::DoubletVectorViewer<T, SegmentDim>& doublet)
        : m_doublet(doublet)
    {
    }

    template <int N>
        requires(N >= 1)
    class ProxyRange
    {
      public:
        using SegmentVector = Eigen::Vector<T, N * SegmentDim>;

        UIPC_GENERIC ProxyRange(DoubletVectorAssembler& assembler, IndexT I)
            : m_assembler(assembler)
            , m_I(I)
        {
            UIPC_KERNEL_ASSERT(I + N <= m_assembler.m_doublet.doublet_count(),
                               "Doublet out of range, I = %d, Count=%d, total=%d. %s(%d)",
                               I,
                               N,
                               m_assembler.m_doublet.doublet_count(),
                               m_assembler.m_doublet.kernel_file(),
                               m_assembler.m_doublet.kernel_line());
        }

        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& indices,
                                const SegmentVector&            value)
            requires(N > 1)
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                ElementVector G = value.template segment<SegmentDim>(ii * SegmentDim);
                m_assembler.m_doublet(offset++).write(indices(ii), G);
            }
        }

        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& indices,
                                const Eigen::Vector<IndexT, N>& ignore,
                                const SegmentVector&            value)
            requires(N > 1)
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                ElementVector G = value.template segment<SegmentDim>(ii * SegmentDim);
                if(ignore(ii))
                    G.setZero();
                m_assembler.m_doublet(offset++).write(indices(ii), G);
            }
        }

        UIPC_GENERIC void write(IndexT indices, const ElementVector& value)
            requires(N == 1)
        {
            m_assembler.m_doublet(m_I).write(indices, value);
        }

        UIPC_GENERIC void write(IndexT indices, IndexT ignore, const ElementVector& value)
            requires(N == 1)
        {
            ElementVector G = value;
            if(ignore)
                G.setZero();
            m_assembler.m_doublet(m_I).write(indices, G);
        }

      private:
        const DoubletVectorAssembler& m_assembler;
        IndexT                        m_I;
    };


    /** 
     * @brief Take a range of [I, I + N) from the doublets.
     */
    template <int N>
    UIPC_GENERIC ProxyRange<N> segment(IndexT I)
    {
        return ProxyRange<N>(*this, I);
    }

    /** 
     * @brief Take a range of [I, I + 1) from the doublets.
     */
    UIPC_GENERIC ProxyRange<1> operator()(IndexT I)
    {
        return ProxyRange<1>(*this, I);
    }

  private:
    const cuda_tool::DoubletVectorViewer<T, SegmentDim>& m_doublet;
};

// CTAD
template <typename T, int SegmentDim>
DoubletVectorAssembler(cuda_tool::DoubletVectorViewer<T, SegmentDim>&)
    -> DoubletVectorAssembler<T, SegmentDim>;


template <typename T, int BlockDim>
class TripletMatrixAssembler
{
  public:
    using ElementMatrix = Eigen::Matrix<T, BlockDim, BlockDim>;


    UIPC_GENERIC TripletMatrixAssembler(const cuda_tool::TripletMatrixViewer<T, BlockDim>& triplet)
        : m_triplet(triplet)
    {
    }

    template <int N>
        requires(N >= 1)
    class ProxyRange
    {
      public:
        using BlockMatrix = Eigen::Matrix<T, N * BlockDim, N * BlockDim>;

        UIPC_GENERIC ProxyRange(TripletMatrixAssembler& assembler, IndexT I)
            : m_assembler(assembler)
            , m_I(I)
        {
            UIPC_KERNEL_ASSERT(I + (N * N) <= m_assembler.m_triplet.triplet_count(),
                               "Triplet out of range, I = %d, Count=%d * %d, total=%d. %s(%d)",
                               I,
                               N,
                               N,
                               m_assembler.m_triplet.triplet_count(),
                               m_assembler.m_triplet.kernel_file(),
                               m_assembler.m_triplet.kernel_line());
        }


        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& l_indices,
                                const Eigen::Vector<IndexT, N>& r_indices,
                                const BlockMatrix&              value)
            requires(N > 1)
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                for(IndexT jj = 0; jj < N; ++jj)
                {
                    ElementMatrix H =
                        value.template block<BlockDim, BlockDim>(ii * BlockDim, jj * BlockDim);

                    m_assembler.m_triplet(offset++).write(l_indices(ii), r_indices(jj), H);
                }
            }
        }

        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& l_indices,
                                const Eigen::Vector<int8_t, N>& l_ignore,
                                const Eigen::Vector<IndexT, N>& r_indices,
                                const Eigen::Vector<int8_t, N>& r_ignore,
                                const BlockMatrix&              value)
            requires(N > 1)
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                for(IndexT jj = 0; jj < N; ++jj)
                {
                    ElementMatrix H;
                    if(l_ignore(ii) || r_ignore(jj))
                        H.setZero();
                    else
                        H = value.template block<BlockDim, BlockDim>(ii * BlockDim,
                                                                     jj * BlockDim);


                    m_assembler.m_triplet(offset++).write(l_indices(ii), r_indices(jj), H);
                }
            }
        }


        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& indices, const BlockMatrix& value)
            requires(N > 1)
        {
            write(indices, indices, value);
        }


        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& indices,
                                const Eigen::Vector<int8_t, N>  ignore,
                                const BlockMatrix&              value)
            requires(N > 1)
        {
            write(indices, ignore, indices, ignore, value);
        }

        UIPC_GENERIC void write(IndexT indices, const ElementMatrix& value)
            requires(N == 1)
        {
            IndexT offset = m_I;
            m_assembler.m_triplet(offset).write(indices, indices, value);
        }

        UIPC_GENERIC void write(IndexT indices, IndexT ignore, const ElementMatrix& value)
            requires(N == 1)
        {
            IndexT        offset = m_I;
            ElementMatrix H      = value;
            if(ignore)
                H.setZero();
            m_assembler.m_triplet(offset).write(indices, indices, H);
        }

      private:
        const TripletMatrixAssembler& m_assembler;
        IndexT                        m_I;
    };

    template <int N>
        requires(N >= 1)
    class ProxyRangeHalf
    {
      public:
        struct UpperLR
        {
            IndexT L;
            IndexT R;
        };

        using BlockMatrix = Eigen::Matrix<T, N * BlockDim, N * BlockDim>;
        UIPC_GENERIC ProxyRangeHalf(const TripletMatrixAssembler& assembler, IndexT I)
            : m_assembler(assembler)
            , m_I(I)
        {
            UIPC_KERNEL_ASSERT(I + (N * (N + 1)) / 2 <= m_assembler.m_triplet.triplet_count(),
                               "Triplet out of range, I = %d, Count=%d * %d / 2, total=%d. %s(%d)",
                               I,
                               N,
                               N,
                               m_assembler.m_triplet.triplet_count(),
                               m_assembler.m_triplet.kernel_file(),
                               m_assembler.m_triplet.kernel_line());
        }

        /**
         * @brief Only write to the upper triangular part of the global matrix. (not the submatrix)
         */
        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& indices, const BlockMatrix& value)
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                for(IndexT jj = ii; jj < N; ++jj)
                {

                    auto [L, R] = upper_LR(indices, ii, jj);

                    ElementMatrix H =
                        value.template block<BlockDim, BlockDim>(L * BlockDim, R * BlockDim);

                    m_assembler.m_triplet(offset++).write(indices(L), indices(R), H);
                }
            }
        }

        // Write directly from an Eigen expression/map.  This is useful for
        // matrices backed by per-lane shared memory: binding such a map to the
        // BlockMatrix overload above first materializes the entire matrix in a
        // thread-local temporary and defeats the shared-workspace layout.
        template <typename Derived>
        UIPC_GENERIC void write_expression(const Eigen::Vector<IndexT, N>& indices,
                                           const Eigen::MatrixBase<Derived>& value)
        {
            static_assert(Derived::RowsAtCompileTime == N * BlockDim);
            static_assert(Derived::ColsAtCompileTime == N * BlockDim);

            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                for(IndexT jj = ii; jj < N; ++jj)
                {
                    auto [L, R] = upper_LR(indices, ii, jj);
                    ElementMatrix H = value.derived().template block<BlockDim, BlockDim>(
                        L * BlockDim, R * BlockDim);
                    m_assembler.m_triplet(offset++).write(indices(L), indices(R), H);
                }
            }
        }

        // Reconstruct one PSD block at a time from V*diag(lambda)*V^T and
        // immediately write it. This keeps the eigenvectors intact while
        // avoiding a second full local/shared Hessian.
        template <int ActiveCols = N * BlockDim, typename Eigenvectors, typename Eigenvalues>
        UIPC_GENERIC void write_psd_from_eigendecomposition(const Eigen::Vector<IndexT, N>& indices,
                                                            const Eigenvectors& eigenvectors,
                                                            const Eigenvalues& eigenvalues,
                                                            T post_scale = T(1))
        {
            static_assert(Eigenvectors::RowsAtCompileTime == N * BlockDim);
            static_assert(Eigenvectors::ColsAtCompileTime == N * BlockDim);
            static_assert(Eigenvalues::RowsAtCompileTime == N * BlockDim);
            static_assert(ActiveCols > 0 && ActiveCols <= N * BlockDim);

            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                for(IndexT jj = ii; jj < N; ++jj)
                {
                    auto [L, R] = upper_LR(indices, ii, jj);
                    ElementMatrix H;
#pragma unroll
                    for(int row = 0; row < BlockDim; ++row)
                    {
#pragma unroll
                        for(int col = 0; col < BlockDim; ++col)
                        {
                            T value = T(0);
#pragma unroll
                            for(int k = 0; k < ActiveCols; ++k)
                            {
                                const T weighted_col =
                                    eigenvalues(k) * eigenvectors(R * BlockDim + col, k);
                                value = fma(eigenvectors(L * BlockDim + row, k), weighted_col, value);
                            }
                            H(row, col) = value * post_scale;
                        }
                    }
                    m_assembler.m_triplet(offset++).write(indices(L), indices(R), H);
                }
            }
        }

        // Write a single upper-triangle block slot (0 <= slot < N*(N+1)/2) from a
        // column-major (N*BlockDim)x(N*BlockDim) matrix, allowing one lane per block.
        UIPC_GENERIC void write_slot_from_col_major(const Eigen::Vector<IndexT, N>& indices,
                                                    const T*                        col_major,
                                                    int                             slot)
        {
            constexpr int Dim = N * BlockDim;
            IndexT        ii  = 0;
            IndexT        jj  = 0;
            IndexT        rem = slot;
#pragma unroll
            for(IndexT r = 0; r < N; ++r)
            {
                const IndexT len = N - r;
                if(rem < len)
                {
                    ii = r;
                    jj = r + rem;
                    break;
                }
                rem -= len;
            }

            auto [L, R] = upper_LR(indices, ii, jj);
            ElementMatrix H;
#pragma unroll
            for(int col = 0; col < BlockDim; ++col)
            {
#pragma unroll
                for(int row = 0; row < BlockDim; ++row)
                {
                    H(row, col) =
                        col_major[(L * BlockDim + row) + (R * BlockDim + col) * Dim];
                }
            }
            m_assembler.m_triplet(m_I + slot).write(indices(L), indices(R), H);
        }

        /**
         * @brief Only write to the upper triangular part of the global matrix. (not the submatrix)
         */
        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& l_indices,
                                const Eigen::Vector<IndexT, N>& r_indices,
                                const BlockMatrix&              value)
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                for(IndexT jj = ii; jj < N; ++jj)
                {

                    auto [L, R] = upper_LR(l_indices, r_indices, ii, jj);

                    ElementMatrix H =
                        value.template block<BlockDim, BlockDim>(L * BlockDim, R * BlockDim);

                    m_assembler.m_triplet(offset++).write(l_indices(L), r_indices(R), H);
                }
            }
        }

        /**
         * @brief Only write to the upper triangular part of the global matrix. (not the submatrix)
         * 
         * Constraints: if either side is ignored, write zero.
         */
        UIPC_GENERIC void write(const Eigen::Vector<IndexT, N>& indices,
                                const Eigen::Vector<int8_t, N>  ignore,
                                const BlockMatrix&              value)
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < N; ++ii)
            {
                for(IndexT jj = ii; jj < N; ++jj)
                {
                    auto [L, R] = upper_LR(indices, ii, jj);

                    ElementMatrix H;
                    if(ignore(L) || ignore(R))
                    {
                        H.setZero();
                    }
                    else
                    {
                        H = value.template block<BlockDim, BlockDim>(L * BlockDim, R * BlockDim);
                    }
                    m_assembler.m_triplet(offset++).write(indices(L), indices(R), H);
                }
            }
        }

      private:
        UIPC_GENERIC UpperLR upper_LR(const Eigen::Vector<IndexT, N>& indices,
                                      const IndexT&                   I,
                                      const IndexT&                   J)
        {
            return upper_LR(indices, indices, I, J);
        }

        UIPC_GENERIC UpperLR upper_LR(const Eigen::Vector<IndexT, N>& l_indices,
                                      const Eigen::Vector<IndexT, N>& r_indices,
                                      const IndexT&                   I,
                                      const IndexT&                   J)
        {
            auto submatrix_offset = m_assembler.m_triplet.submatrix_offset();
            UIPC_KERNEL_ASSERT(submatrix_offset.x == submatrix_offset.y,
                               "Symmetric assembly requires a square submatrix view, but your submatrix offset.x=%d, submatrix_offset.y=%d",
                               submatrix_offset.x,
                               submatrix_offset.y);
            UpperLR ret;
            // keep it in upper triangular in the global matrix (not the submatrix)
            if(l_indices(I) + submatrix_offset.x
               < r_indices(J) + submatrix_offset.y)
            {
                ret.L = I;
                ret.R = J;
            }
            else
            {
                ret.L = J;
                ret.R = I;
            }
            return ret;
        }

        const TripletMatrixAssembler& m_assembler;
        IndexT                        m_I;
    };


    /** 
     * @brief Take a range of [I, I + N * N) from the triplets.
     */
    template <int M, int N>
    UIPC_GENERIC ProxyRange<N> block(IndexT I)
        requires(M == N)
    {
        return ProxyRange<N>(*this, I);
    }

    /** 
     * @brief Take a range of [I, I + N * (N + 1) / 2) from the triplets.
     */
    template <int N>
    UIPC_GENERIC ProxyRangeHalf<N> half_block(IndexT I)
    {
        return ProxyRangeHalf<N>(*this, I);
    }

    /** 
     * @brief Take a range of [I, I + 1) from the triplets.
     */
    UIPC_GENERIC ProxyRange<1> operator()(IndexT I)
    {
        return ProxyRange<1>(*this, I);
    }

  private:
    const cuda_tool::TripletMatrixViewer<T, BlockDim>& m_triplet;
};

// CTAD
template <typename T, int BlockDim>
TripletMatrixAssembler(const cuda_tool::TripletMatrixViewer<T, BlockDim>&)
    -> TripletMatrixAssembler<T, BlockDim>;

template <int N>
inline UIPC_GENERIC IndexT safe_diff_parm(const Vector<IndexT, N>& diff_parm)
{
    IndexT index = -1;
    for(int i = 0; i < N; ++i)
    {
        index = diff_parm(i);
        if(index >= 0)
            break;
    }
    UIPC_KERNEL_ASSERT(index >= 0, "No diff parameter has index >= 0, why can it happen?");
    return index;
}

template <int N>
inline UIPC_GENERIC IndexT max_diff_parm(const Vector<IndexT, N>& diff_parm)
{
    IndexT index = -1;
    for(int i = 0; i < N; ++i)
    {
        if(diff_parm(i) > index)
        {
            index = diff_parm(i);
        }
    }
    UIPC_KERNEL_ASSERT(index >= 0, "No diff parameter has index >= 0, why can it happen?");
    return index;
}
}  // namespace uipc::backend::cuda

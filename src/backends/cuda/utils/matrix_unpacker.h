#pragma once
#include <type_define.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda
{
template <typename T, int BlockDimM, int BlockDimN>
class TripletMatrixUnpacker
{
  public:
    UIPC_GENERIC TripletMatrixUnpacker(cuda_tool::TripletMatrixViewer<T, BlockDimM, BlockDimN>& triplet)
        : m_triplet(triplet)
    {
    }

    template <int M, int N>
        requires(M >= 1 && N >= 1)
    class ProxyRange
    {
      public:
        UIPC_GENERIC ProxyRange(TripletMatrixUnpacker& unpacker, IndexT I)
            : m_unpacker(unpacker)
            , m_I(I)
        {
            UIPC_KERNEL_ASSERT(I + (M * N) <= m_unpacker.m_triplet.triplet_count(),
                               "Triplet out of range, I = %d, Count=%d * %d, total=%d. %s(%d)",
                               I,
                               M,
                               N,
                               m_unpacker.m_triplet.triplet_count(),
                               m_unpacker.m_triplet.kernel_file(),
                               m_unpacker.m_triplet.kernel_line());
        }


        UIPC_GENERIC void write(IndexT i,
                                IndexT j,
                                const Eigen::Matrix<T, BlockDimM * M, BlockDimN * N>& value)
            requires((BlockDimM > 1 || BlockDimN > 1) && (M > 1 || N > 1))
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < M; ++ii)
            {
                for(IndexT jj = 0; jj < N; ++jj)
                {
                    m_unpacker.m_triplet(offset).write(
                        i + ii,
                        j + jj,
                        value.template block<BlockDimM, BlockDimN>(ii * BlockDimM, jj * BlockDimN));
                    ++offset;
                }
            }
        }

        UIPC_GENERIC void write(IndexT i, IndexT j, const Eigen::Matrix<T, M, N>& value)
            requires((BlockDimM == 1 && BlockDimN == 1) && (M > 1 || N > 1))
        {
            IndexT offset = m_I;
            for(IndexT ii = 0; ii < M; ++ii)
            {
                for(IndexT jj = 0; jj < N; ++jj)
                {
                    m_unpacker.m_triplet(offset).write(i + ii, j + jj, value(ii, jj));
                    ++offset;
                }
            }
        }


        UIPC_GENERIC void write(IndexT i, IndexT j, const Eigen::Matrix<T, BlockDimM, BlockDimN>& value)
            requires((BlockDimM > 1 || BlockDimN > 1) && (M == 1 && N == 1))
        {
            m_unpacker.m_triplet(m_I).write(i, j, value);
        }


        UIPC_GENERIC void write(IndexT i, IndexT j, const T& value)
            requires((BlockDimM == 1 && BlockDimN == 1) && (M == 1 && N == 1))
        {
            m_unpacker.m_triplet(m_I).write(i, j, value);
        }


      private:
        TripletMatrixUnpacker& m_unpacker;
        IndexT                 m_I;
    };

    /** 
     * @brief Take a range of [I, I + M * N) from the triplets.
     */
    template <int M, int N>
    UIPC_GENERIC ProxyRange<M, N> block(IndexT I)
    {
        return ProxyRange<M, N>(*this, I);
    }

    /**
     * @brief Take a range of [I, I + N) from the triplets.
     */
    template <int N>
    UIPC_GENERIC ProxyRange<N, 1> segment(IndexT I)
    {
        return ProxyRange<N, 1>(*this, I);
    }

    /** 
     * @brief Take a range of [I, I + 1) from the triplets.
     */
    UIPC_GENERIC ProxyRange<1, 1> operator()(IndexT I)
    {
        return ProxyRange<1, 1>(*this, I);
    }

  private:
    cuda_tool::TripletMatrixViewer<T, BlockDimM, BlockDimN>& m_triplet;
};

// CTAD
template <typename T, int BlockDimM, int BlockDimN>
TripletMatrixUnpacker(cuda_tool::TripletMatrixViewer<T, BlockDimM, BlockDimN>&)
    -> TripletMatrixUnpacker<T, BlockDimM, BlockDimN>;
}  // namespace uipc::backend::cuda
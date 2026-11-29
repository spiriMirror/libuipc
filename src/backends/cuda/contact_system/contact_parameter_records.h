#pragma once
#include <contact_system/contact_coeff.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda::diff_contact
{
template <int N>
__device__ void write_parameters(int contact,
                                 cuda_tool::TripletMatrixView<Float, 3, 1> output,
                                 const Vector<Float, 3 * N>& resistance_gradient,
                                 const Vector<Float, 3 * N>& friction_gradient,
                                 const DiffContactCoeff&     parameters,
                                 const Vector<IndexT, N>&    vertices)
{
    for(int v = 0; v < N; ++v)
    {
        Vector3 resistance = Vector3::Zero();
        Vector3 friction   = Vector3::Zero();
        if(parameters.diff_kappa >= 0)
            resistance = resistance_gradient.template segment<3>(3 * v);
        if(parameters.diff_mu >= 0)
            friction = friction_gradient.template segment<3>(3 * v);
        output(contact * 2 * N + 2 * v)
            .write(vertices(v), parameters.diff_kappa >= 0 ? parameters.diff_kappa : 0, resistance);
        output(contact * 2 * N + 2 * v + 1)
            .write(vertices(v), parameters.diff_mu >= 0 ? parameters.diff_mu : 0, friction);
    }
}

template <int N>
__device__ void write_parameters(int contact,
                                 cuda_tool::TripletMatrixView<Float, 3, 1> output,
                                 const Vector<Float, 3 * N>& resistance_gradient,
                                 const DiffContactCoeff&  parameters,
                                 const Vector<IndexT, N>& vertices)
{
    for(int v = 0; v < N; ++v)
    {
        Vector3 resistance = Vector3::Zero();
        if(parameters.diff_kappa >= 0)
            resistance = resistance_gradient.template segment<3>(3 * v);
        output(contact * N + v)
            .write(vertices(v), parameters.diff_kappa >= 0 ? parameters.diff_kappa : 0, resistance);
    }
}
// Differentiate the same arithmetic mean over the two sides that is used
// by the forward contact model. Repeated parameter indices naturally sum.
// When each simplex has one material per side, all pairs refer to one
// table entry and a single unscaled record per vertex suffices.
template <int Left, int N, class Table, class... Gradients>
__device__ void write_averaged_parameters(int contact,
                                          int count,
                                          cuda_tool::TripletMatrixView<Float, 3, 1> output,
                                          const Table&             table,
                                          const Vector<IndexT, N>& material_ids,
                                          const Vector<IndexT, N>& vertices,
                                          const Gradients&... gradients)
{
    constexpr int Right = N - Left;
    if(output.triplet_count() == static_cast<SizeT>(count) * N * sizeof...(Gradients))
    {
        write_parameters<N>(
            contact, output, gradients..., table(material_ids(0), material_ids(Left)), vertices);
        return;
    }
    constexpr int pairs = Left * Right;
    for(int l = 0; l < Left; ++l)
        for(int r = 0; r < Right; ++r)
            write_parameters<N>(contact * pairs + l * Right + r,
                                output,
                                (gradients / Float(pairs)).eval()...,
                                table(material_ids(l), material_ids(Left + r)),
                                vertices);
}
}  // namespace uipc::backend::cuda::diff_contact

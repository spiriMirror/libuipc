#pragma once

namespace uipc::backend
{
class SceneVisitor;
}

namespace uipc::backend::cuda
{
// CUDA model/attribute contract. Only run on differentiable initialization.
void validate_differentiable_bindings(SceneVisitor& scene);
}  // namespace uipc::backend::cuda

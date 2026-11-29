#include <app/app.h>
#include <backends/cuda/diff_sim/adjoint_index_extent.h>

TEST_CASE("adjoint index limits are checked before allocation", "[diff][index]")
{
    using namespace uipc;
    using backend::cuda::checked_adjoint_extent;
    constexpr SizeT limit = std::numeric_limits<IndexT>::max();
    REQUIRE(checked_adjoint_extent(0, 0, "test") == 0);
    REQUIRE(checked_adjoint_extent(0, 6, "test") == 6);
    REQUIRE(checked_adjoint_extent(limit - 3, 3, "test") == limit);
    REQUIRE(checked_adjoint_extent(limit, 0, "test") == limit);
    REQUIRE_THROWS_AS(checked_adjoint_extent(limit - 2, 3, "test"), Exception);
    REQUIRE_THROWS_AS(checked_adjoint_extent(0, limit + 1, "test"), Exception);
    REQUIRE_THROWS_AS(checked_adjoint_extent(std::numeric_limits<SizeT>::max(), 1, "test"),
                      Exception);
}

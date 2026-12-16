#include <app/app.h>
#include <uipc/common/timer.h>
#include <stdexcept>

TEST_CASE("timer cleanup preserves the original frame error", "[timer]")
{
    using namespace uipc;
    GlobalTimer timers;
    auto*       previous = GlobalTimer::current();
    timers.set_as_current();
    int calls = 0;
    Timer::set_sync_func(
        [&]
        {
            if(++calls == 2)
                throw std::runtime_error("device synchronization failed");
        });
    auto frame = []
    {
        Timer timer{"frame", true};
        throw std::runtime_error("frame failed");
    };
    CHECK_THROWS_WITH(frame(), "frame failed");
    Timer::set_sync_func(nullptr);
    {
        Timer timer{"next frame", true};
    }
    previous->set_as_current();
    CHECK(calls == 2);
    CHECK(timers.report_as_json().size() == 2);
}

// rg::wait_ticket_or_stop: the slice loop behind WorldTerrain::wait_ticket (cancel_waits on world teardown).
#include "rg/ticket_wait.h"

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <thread>

namespace {

// A ticket that finishes after `done_after` (or never, when zero), sleeping through each wait slice like a real one.
struct FakeTicket {
    std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
    std::chrono::milliseconds done_after{0};
    mutable int slices = 0;
    bool wait_for(std::chrono::milliseconds d) const {
        ++slices;
        const auto now = std::chrono::steady_clock::now();
        if (done_after.count() > 0 && now - start >= done_after) return true;
        std::this_thread::sleep_for(d);
        return done_after.count() > 0 && std::chrono::steady_clock::now() - start >= done_after;
    }
};

} // namespace

TEST_CASE("wait_ticket_or_stop: a finished ticket returns true without consulting stop", "[world][shutdown]") {
    FakeTicket t;
    t.done_after = std::chrono::milliseconds(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    int stop_calls = 0;
    CHECK(rg::wait_ticket_or_stop(t, [&] { ++stop_calls; return true; }));
    CHECK(stop_calls == 0);
}

TEST_CASE("wait_ticket_or_stop: a ticket finishing later is waited for while stop stays false", "[world][shutdown]") {
    FakeTicket t;
    t.done_after = std::chrono::milliseconds(60);
    CHECK(rg::wait_ticket_or_stop(t, [] { return false; }, std::chrono::milliseconds(10)));
    CHECK(t.slices >= 2);
}

TEST_CASE("wait_ticket_or_stop: a stop request ends the wait on a never-finishing ticket within one slice", "[world][shutdown]") {
    // Sabotage check: with the stop() test removed from the loop this case never returns (ctest timeout).
    FakeTicket t; // never finishes, like a tile derive still running at Alt+F4
    std::atomic<bool> cancelled{false};
    std::thread canceller([&] {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        cancelled.store(true);
    });
    const auto t0 = std::chrono::steady_clock::now();
    const bool done = rg::wait_ticket_or_stop(t, [&] { return cancelled.load(); }, std::chrono::milliseconds(50));
    const auto waited = std::chrono::steady_clock::now() - t0;
    canceller.join();
    CHECK_FALSE(done);
    CHECK(waited >= std::chrono::milliseconds(100));
    CHECK(waited < std::chrono::milliseconds(1000)); // one 50 ms slice after the cancel, generous for a loaded CI box
}

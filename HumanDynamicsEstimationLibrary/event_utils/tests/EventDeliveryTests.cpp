// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include <hde/event_utils/EventDelivery.h>

#include <catch2/catch_test_macros.hpp>

#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <thread>
#include <vector>

using namespace hde::event_utils;
using namespace std::chrono_literals;

namespace {

    // Waits until the condition holds or the timeout expires
    template <typename F>
    bool waitFor(F&& condition, std::chrono::milliseconds timeout = 2s)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (!condition()) {
            if (std::chrono::steady_clock::now() > deadline) {
                return false;
            }
            std::this_thread::sleep_for(1ms);
        }
        return true;
    }

    // Callback that blocks until released, to keep the worker busy
    class Gate
    {
    public:
        void wait()
        {
            m_entered = true;
            m_released.wait();
        }
        void release() { m_promise.set_value(); }
        bool entered() const { return m_entered; }

    private:
        std::atomic<bool> m_entered{false};
        std::promise<void> m_promise;
        std::shared_future<void> m_released{m_promise.get_future().share()};
    };

    class Recorder
    {
    public:
        void record(int event)
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_events.push_back(event);
        }
        std::vector<int> events() const
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            return m_events;
        }

    private:
        mutable std::mutex m_mutex;
        std::vector<int> m_events;
    };

    struct Observer
    {
        Recorder recorder;
        void onEvent(const int& event) { recorder.record(event); }
    };

    using Dispatcher = EventDispatcher<Observer, int, &Observer::onEvent>;

} // namespace

TEST_CASE("Blocking worker runs the callback on the calling thread")
{
    const auto caller = std::this_thread::get_id();
    std::thread::id callbackThread;
    EventWorker<int> worker([&](const int&) { callbackThread = std::this_thread::get_id(); },
                            DeliveryConfig::makeBlocking());

    worker.push(1);

    REQUIRE(callbackThread == caller);
}

TEST_CASE("Non-blocking worker delivers events in order on another thread")
{
    Recorder recorder;
    std::atomic<bool> otherThread{true};
    const auto caller = std::this_thread::get_id();
    EventWorker<int> worker(
        [&](const int& e) {
            otherThread = otherThread && std::this_thread::get_id() != caller;
            recorder.record(e);
        },
        DeliveryConfig::makeNonBlocking(10, DeliveryConfig::NoStopGracePeriod));

    for (int i = 0; i < 5; ++i) {
        worker.push(i);
    }

    REQUIRE(waitFor([&] { return recorder.events().size() == 5; }));
    REQUIRE(recorder.events() == std::vector<int>{0, 1, 2, 3, 4});
    REQUIRE(otherThread);
}

TEST_CASE("Non-blocking worker drops the oldest event when the queue is full")
{
    Gate gate;
    Recorder recorder;
    EventWorker<int> worker(
        [&](const int& e) {
            if (e == 0) {
                gate.wait();
            }
            recorder.record(e);
        },
        DeliveryConfig::makeNonBlocking(2, DeliveryConfig::NoStopGracePeriod));

    worker.push(0);
    REQUIRE(waitFor([&] { return gate.entered(); }));
    for (int i = 1; i <= 4; ++i) {
        worker.push(i);
    }
    gate.release();

    REQUIRE(waitFor([&] { return recorder.events().size() == 3; }));
    REQUIRE(recorder.events() == std::vector<int>{0, 3, 4});
}

TEST_CASE("Stop without grace period discards the pending events")
{
    Gate gate;
    Recorder recorder;
    EventWorker<int> worker(
        [&](const int& e) {
            if (e == 0) {
                gate.wait();
            }
            recorder.record(e);
        },
        DeliveryConfig::makeNonBlocking(10, DeliveryConfig::NoStopGracePeriod));

    worker.push(0);
    REQUIRE(waitFor([&] { return gate.entered(); }));
    worker.push(1);
    worker.push(2);

    auto stopped = std::async(std::launch::async, [&] { worker.stop(); });
    // stop() waits for the running callback
    REQUIRE(stopped.wait_for(50ms) == std::future_status::timeout);
    gate.release();
    stopped.get();

    REQUIRE(recorder.events() == std::vector<int>{0});
}

TEST_CASE("Stop with grace period delivers the pending events")
{
    Recorder recorder;
    EventWorker<int> worker(
        [&](const int& e) {
            std::this_thread::sleep_for(5ms);
            recorder.record(e);
        },
        DeliveryConfig::makeNonBlocking(10, 1000ms));

    for (int i = 0; i < 5; ++i) {
        worker.push(i);
    }
    worker.stop();

    REQUIRE(recorder.events() == std::vector<int>{0, 1, 2, 3, 4});
}

TEST_CASE("Grace period bounds the time spent delivering on stop")
{
    std::atomic<int> delivered{0};
    EventWorker<int> worker(
        [&](const int&) {
            std::this_thread::sleep_for(50ms);
            ++delivered;
        },
        DeliveryConfig::makeNonBlocking(100, 100ms));

    for (int i = 0; i < 100; ++i) {
        worker.push(i);
    }
    const auto start = std::chrono::steady_clock::now();
    worker.stop();
    const auto elapsed = std::chrono::steady_clock::now() - start;

    REQUIRE(elapsed < 1s);
    REQUIRE(delivered < 100);
}

TEST_CASE("Stopped worker ignores new events")
{
    for (const auto mode : {DeliveryMode::Blocking, DeliveryMode::NonBlocking}) {
        Recorder recorder;
        EventWorker<int> worker([&](const int& e) { recorder.record(e); },
                                DeliveryConfig(mode, 10, DeliveryConfig::NoStopGracePeriod));
        worker.stop();
        worker.push(1);
        std::this_thread::sleep_for(20ms);
        REQUIRE(recorder.events().empty());
    }
}

TEST_CASE("Dispatcher reports the registration results")
{
    Dispatcher dispatcher(DeliveryConfig::makeBlocking());
    Observer observer;

    REQUIRE(dispatcher.add(observer) == RegistrationResult::Registered);
    REQUIRE(dispatcher.add(observer) == RegistrationResult::AlreadyRegistered);
    REQUIRE(dispatcher.remove(observer) == RegistrationResult::Unregistered);
    REQUIRE(dispatcher.remove(observer) == RegistrationResult::NotRegistered);

    dispatcher.stop();
    REQUIRE(dispatcher.add(observer) == RegistrationResult::Stopped);
}

TEST_CASE("Dispatcher delivers to every observer, in both modes")
{
    for (const auto& config :
         {DeliveryConfig::makeBlocking(),
          DeliveryConfig::makeNonBlocking(10, DeliveryConfig::NoStopGracePeriod)}) {
        // Observers outlive the dispatcher, which stops their workers on destruction
        Observer a;
        Observer b;
        Dispatcher dispatcher(config);
        dispatcher.add(a);
        dispatcher.add(b);

        dispatcher.dispatch(1);
        dispatcher.dispatch(2);

        REQUIRE(waitFor(
            [&] { return a.recorder.events().size() == 2 && b.recorder.events().size() == 2; }));
        REQUIRE(a.recorder.events() == std::vector<int>{1, 2});
        REQUIRE(b.recorder.events() == std::vector<int>{1, 2});
    }
}

TEST_CASE("Dispatcher configuration is accepted only without observers")
{
    Dispatcher dispatcher(DeliveryConfig::makeBlocking());
    Observer observer;
    REQUIRE(dispatcher.configure(
        DeliveryConfig::makeNonBlocking(3, DeliveryConfig::NoStopGracePeriod)));
    dispatcher.add(observer);
    REQUIRE_FALSE(dispatcher.configure(DeliveryConfig::makeBlocking()));
}

TEST_CASE("Remove waits for the running callback and no callback follows")
{
    struct SlowObserver
    {
        Gate gate;
        std::atomic<int> calls{0};
        void onEvent(const int&)
        {
            ++calls;
            gate.wait();
        }
    };
    SlowObserver observer;
    EventDispatcher<SlowObserver, int, &SlowObserver::onEvent> dispatcher(
        DeliveryConfig::makeNonBlocking(10, DeliveryConfig::NoStopGracePeriod));
    dispatcher.add(observer);

    dispatcher.dispatch(1);
    REQUIRE(waitFor([&] { return observer.gate.entered(); }));
    dispatcher.dispatch(2);

    auto removed = std::async(std::launch::async, [&] { return dispatcher.remove(observer); });
    REQUIRE(removed.wait_for(50ms) == std::future_status::timeout);
    observer.gate.release();
    REQUIRE(removed.get() == RegistrationResult::Unregistered);

    dispatcher.dispatch(3);
    std::this_thread::sleep_for(20ms);
    REQUIRE(observer.calls == 1);
}

TEST_CASE("A slow observer does not block the dispatching thread in non-blocking mode")
{
    struct SlowObserver
    {
        Gate gate;
        void onEvent(const int&) { gate.wait(); }
    };
    SlowObserver observer;
    EventDispatcher<SlowObserver, int, &SlowObserver::onEvent> dispatcher(
        DeliveryConfig::makeNonBlocking(1, DeliveryConfig::NoStopGracePeriod));
    dispatcher.add(observer);

    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < 100; ++i) {
        dispatcher.dispatch(i);
    }
    REQUIRE(std::chrono::steady_clock::now() - start < 500ms);

    observer.gate.release();
    dispatcher.remove(observer);
}

TEST_CASE("Consumer registers on start and unregisters on stop")
{
    Recorder recorder;
    bool registered = false;
    EventConsumer<int> consumer([&](const int& e) { recorder.record(e); },
                                DeliveryConfig::makeBlocking());

    REQUIRE(consumer.start([&] { return registered = true; }, [&] { registered = false; }));
    REQUIRE(registered);
    REQUIRE_FALSE(consumer.start([] { return true; }, [] {}));

    consumer.consume(1);
    consumer.stop();
    REQUIRE_FALSE(registered);
    REQUIRE(consumer.isStopped());

    consumer.consume(2);
    REQUIRE(recorder.events() == std::vector<int>{1});
}

TEST_CASE("Consumer fails to start if the registration fails")
{
    EventConsumer<int> consumer([](const int&) {}, DeliveryConfig::makeBlocking());
    REQUIRE_FALSE(consumer.start([] { return false; }, [] {}));
}

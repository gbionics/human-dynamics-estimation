// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_EVENT_UTILS_EVENTDELIVERY_H
#define HDE_EVENT_UTILS_EVENTDELIVERY_H

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

namespace hde::event_utils {

    /**
     * @brief How events are delivered to a callback.
     */
    enum class DeliveryMode
    {
        /// The callback runs on the thread that delivers the event.
        Blocking,
        /// The callback runs on a dedicated thread; events wait in a bounded queue.
        NonBlocking
    };

    /**
     * @brief Result of adding or removing an observer.
     */
    enum class RegistrationResult
    {
        Registered,
        Unregistered,
        AlreadyRegistered,
        NotRegistered,
        Stopped
    };

    /**
     * @brief Delivery settings of an EventWorker.
     */
    struct DeliveryConfig
    {
        /// Stop grace period that discards pending events when stop() is called.
        static constexpr std::chrono::milliseconds NoStopGracePeriod{0};

        DeliveryMode mode;
        /// Maximum number of pending events in NonBlocking mode; the oldest is dropped when full.
        std::size_t queueSize;
        /// Time allowed to deliver pending events when stop() is called; zero discards them.
        std::chrono::milliseconds stopGracePeriod;

        explicit DeliveryConfig(DeliveryMode mode,
                                std::size_t queueSize,
                                std::chrono::milliseconds stopGracePeriod)
            : mode(mode)
            , queueSize(queueSize)
            , stopGracePeriod(stopGracePeriod)
        {}

        /// Callbacks run on the dispatching thread; queue size and grace period are unused.
        static DeliveryConfig makeBlocking()
        {
            return DeliveryConfig(DeliveryMode::Blocking, 1, NoStopGracePeriod);
        }

        /// Callbacks run on a dedicated thread, with a bounded queue of pending events.
        static DeliveryConfig makeNonBlocking(std::size_t queueSize,
                                              std::chrono::milliseconds stopGracePeriod)
        {
            return DeliveryConfig(DeliveryMode::NonBlocking, queueSize, stopGracePeriod);
        }
    };

    template <typename Event>
    class EventWorker;
    template <typename Observer, typename Event, void (Observer::*Callback)(const Event&)>
    class EventDispatcher;
    template <typename Event>
    class EventConsumer;

} // namespace hde::event_utils

/**
 * @brief Delivers events to a single callback, either inline or from its own thread.
 *
 * In Blocking mode, push() runs the callback on the calling thread, and calls from different
 * threads are serialized. In NonBlocking mode, push() only queues the event, and a dedicated thread
 * runs the callback; exceptions thrown by the callback are caught and ignored on that thread.
 *
 * After stop() returns, the callback is not running and will not be called anymore. The worker
 * cannot be restarted.
 */
template <typename Event>
class hde::event_utils::EventWorker
{
public:
    using Callback = std::function<void(const Event&)>;

    EventWorker(Callback callback, DeliveryConfig config)
        : m_callback(std::move(callback))
        , m_config(config)
    {
        m_config.queueSize = std::max<std::size_t>(m_config.queueSize, 1);
        if (m_config.mode == DeliveryMode::NonBlocking) {
            m_thread = std::thread([this] { run(); });
        }
    }

    ~EventWorker() { stop(); }

    EventWorker(const EventWorker&) = delete;
    EventWorker& operator=(const EventWorker&) = delete;

    /**
     * @brief Deliver an event.
     * @param event The event; in NonBlocking mode it is copied into the queue.
     */
    void push(const Event& event)
    {
        if (m_config.mode == DeliveryMode::Blocking) {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_stopped) {
                m_callback(event);
            }
            return;
        }
        push(std::make_shared<const Event>(event));
    }

    /**
     * @brief Deliver an event shared with other workers, without copying it.
     * @param event The event.
     */
    void push(std::shared_ptr<const Event> event)
    {
        if (m_config.mode == DeliveryMode::Blocking) {
            push(*event);
            return;
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_stopped) {
                return;
            }
            if (m_queue.size() >= m_config.queueSize) {
                m_queue.pop_front();
            }
            m_queue.push_back(std::move(event));
        }
        m_condition.notify_all();
    }

    /**
     * @brief Stop accepting events, deliver the pending ones within the grace period, discard the
     * rest and wait for the running callback, if any.
     */
    void stop()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        if (m_stopped) {
            return;
        }
        m_stopped = true;
        if (m_config.mode == DeliveryMode::Blocking) {
            return;
        }

        if (m_config.stopGracePeriod.count() > 0) {
            m_condition.wait_for(lock, m_config.stopGracePeriod, [this] {
                return m_queue.empty() && !m_delivering;
            });
        }
        m_queue.clear();
        m_exit = true;
        lock.unlock();
        m_condition.notify_all();
        if (m_thread.joinable()) {
            m_thread.join();
        }
    }

private:
    void run()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        while (true) {
            m_condition.wait(lock, [this] { return m_exit || !m_queue.empty(); });
            if (m_exit) {
                return;
            }
            std::shared_ptr<const Event> event = std::move(m_queue.front());
            m_queue.pop_front();
            m_delivering = true;
            lock.unlock();
            try {
                m_callback(*event);
            }
            catch (...) {
            }
            lock.lock();
            m_delivering = false;
            m_condition.notify_all();
        }
    }

    Callback m_callback;
    DeliveryConfig m_config;
    std::mutex m_mutex;
    std::condition_variable m_condition;
    std::deque<std::shared_ptr<const Event>> m_queue;
    bool m_stopped = false;
    bool m_exit = false;
    bool m_delivering = false;
    std::thread m_thread;
};

/**
 * @brief Delivers events to a set of observers, with one EventWorker per observer.
 *
 * Meant to implement the register/unregister methods of an observable interface. When remove()
 * returns, the removed observer is not being called and will not be called anymore. Observers must
 * not call add(), remove() or stop() from within their callback.
 */
template <typename Observer, typename Event, void (Observer::*Callback)(const Event&)>
class hde::event_utils::EventDispatcher
{
public:
    explicit EventDispatcher(DeliveryConfig config)
        : m_config(config)
    {}

    ~EventDispatcher() { stop(); }

    EventDispatcher(const EventDispatcher&) = delete;
    EventDispatcher& operator=(const EventDispatcher&) = delete;

    /**
     * @brief Change the delivery settings, used by the observers added afterwards.
     * @param config The delivery settings.
     * @return False if observers are already registered or the dispatcher is stopped.
     */
    bool configure(DeliveryConfig config)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_stopped || !m_entries.empty()) {
            return false;
        }
        m_config = config;
        return true;
    }

    /**
     * @brief Add an observer.
     * @return Registered, AlreadyRegistered or Stopped.
     */
    RegistrationResult add(Observer& observer)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_stopped) {
            return RegistrationResult::Stopped;
        }
        if (find(observer) != m_entries.end()) {
            return RegistrationResult::AlreadyRegistered;
        }
        auto worker = std::make_unique<EventWorker<Event>>(
            [&observer](const Event& event) { (observer.*Callback)(event); }, m_config);
        m_entries.push_back({&observer, std::move(worker)});
        return RegistrationResult::Registered;
    }

    /**
     * @brief Remove an observer, after delivering its pending events within the grace period.
     * @return Unregistered or NotRegistered.
     */
    RegistrationResult remove(Observer& observer)
    {
        std::unique_ptr<EventWorker<Event>> worker;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            auto it = find(observer);
            if (it == m_entries.end()) {
                return RegistrationResult::NotRegistered;
            }
            worker = std::move(it->worker);
            m_entries.erase(it);
        }
        worker->stop();
        return RegistrationResult::Unregistered;
    }

    /**
     * @brief Check whether any observer is registered.
     */
    bool hasObservers() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return !m_entries.empty();
    }

    /**
     * @brief Deliver an event to all the observers.
     */
    void dispatch(const Event& event)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_entries.empty()) {
            return;
        }
        if (m_config.mode == DeliveryMode::Blocking) {
            for (auto& entry : m_entries) {
                entry.worker->push(event);
            }
            return;
        }
        auto shared = std::make_shared<const Event>(event);
        for (auto& entry : m_entries) {
            entry.worker->push(shared);
        }
    }

    /**
     * @brief Remove all the observers and stop accepting new ones.
     */
    void stop()
    {
        std::vector<Entry> entries;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stopped = true;
            entries.swap(m_entries);
        }
        for (auto& entry : entries) {
            entry.worker->stop();
        }
    }

private:
    struct Entry
    {
        Observer* observer = nullptr;
        std::unique_ptr<EventWorker<Event>> worker;
    };

    typename std::vector<Entry>::iterator find(const Observer& observer)
    {
        return std::find_if(m_entries.begin(), m_entries.end(), [&observer](const Entry& entry) {
            return entry.observer == &observer;
        });
    }

    mutable std::mutex m_mutex;
    DeliveryConfig m_config;
    std::vector<Entry> m_entries;
    bool m_stopped = false;
};

/**
 * @brief Observer-side delivery: wraps a callback in an EventWorker and owns the registration.
 *
 * An observer class forwards its notification method to consume(). start() registers the observer,
 * stop() unregisters it and then stops the worker. The observable must outlive the registration.
 */
template <typename Event>
class hde::event_utils::EventConsumer
{
public:
    EventConsumer(std::function<void(const Event&)> callback, DeliveryConfig config)
        : m_worker(std::move(callback), config)
    {}

    ~EventConsumer() { stop(); }

    EventConsumer(const EventConsumer&) = delete;
    EventConsumer& operator=(const EventConsumer&) = delete;

    /**
     * @brief Register to an observable.
     * @param registerObserver Registers the observer, returns false on failure.
     * @param unregisterObserver Unregisters the observer; called by stop().
     * @return False if already started or if the registration failed.
     */
    bool start(const std::function<bool()>& registerObserver,
               std::function<void()> unregisterObserver)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_unregister || m_stopped || !registerObserver()) {
            return false;
        }
        m_unregister = std::move(unregisterObserver);
        return true;
    }

    /**
     * @brief Check whether stop() was called.
     */
    bool isStopped() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_stopped;
    }

    /**
     * @brief Deliver an event; called by the observer notification method.
     */
    void consume(const Event& event) { m_worker.push(event); }

    /**
     * @brief Unregister, then stop the worker as configured.
     */
    void stop()
    {
        std::function<void()> unregister;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stopped = true;
            unregister.swap(m_unregister);
        }
        if (unregister) {
            unregister();
        }
        m_worker.stop();
    }

private:
    EventWorker<Event> m_worker;
    mutable std::mutex m_mutex;
    std::function<void()> m_unregister;
    bool m_stopped = false;
};

#endif // HDE_EVENT_UTILS_EVENTDELIVERY_H

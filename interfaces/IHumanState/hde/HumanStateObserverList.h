// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_HUMANSTATEOBSERVERLIST
#define HDE_HUMANSTATEOBSERVERLIST

#include <hde/HumanState.h>
#include <hde/interfaces/IHumanStateObserver.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace hde {
    class HumanStateObserverList;
} // namespace hde

/**
 * @brief Thread-safe list of hde::interfaces::IHumanStateObserver, used to implement
 * hde::interfaces::IHumanStateObservable.
 *
 * In Sync mode observers are notified on the thread calling notify(). In Async mode each observer
 * has its own worker thread and a bounded queue that drops the oldest snapshot when full, so that
 * notify() never waits for the observers. In both modes, remove() blocks until an ongoing
 * notification of the removed observer ends.
 */
class hde::HumanStateObserverList
{
public:
    enum class Dispatch
    {
        Sync,
        Async
    };

    /**
     * @brief Construct the list.
     * @param dispatch The dispatch mode.
     * @param queueSize The maximum number of pending snapshots per observer in Async mode.
     */
    explicit HumanStateObserverList(Dispatch dispatch = Dispatch::Sync, std::size_t queueSize = 1)
        : m_dispatch(dispatch)
        , m_queueSize(std::max<std::size_t>(queueSize, 1))
    {}

    ~HumanStateObserverList() { clear(); }

    HumanStateObserverList(const HumanStateObserverList&) = delete;
    HumanStateObserverList& operator=(const HumanStateObserverList&) = delete;

    /**
     * @brief Change the dispatch mode and the queue size.
     * @param dispatch The dispatch mode.
     * @param queueSize The maximum number of pending snapshots per observer in Async mode.
     * @return True on success, false if queueSize is zero or the list is not empty.
     */
    bool configure(Dispatch dispatch, std::size_t queueSize)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (queueSize == 0 || !m_entries.empty()) {
            return false;
        }
        m_dispatch = dispatch;
        m_queueSize = queueSize;
        return true;
    }

    /**
     * @brief Add an observer to the list.
     * @param observer The observer to add.
     * @return True on success, false if the observer is already in the list.
     */
    bool add(hde::interfaces::IHumanStateObserver& observer)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (find(observer) != m_entries.end()) {
            return false;
        }
        Entry entry;
        entry.observer = &observer;
        if (m_dispatch == Dispatch::Async) {
            entry.worker = std::make_unique<Worker>(observer, m_queueSize, m_counters);
        }
        m_entries.push_back(std::move(entry));
        return true;
    }

    /**
     * @brief Remove an observer from the list. Pending snapshots of the observer are discarded.
     * @param observer The observer to remove.
     * @return True on success, false if the observer is not in the list.
     */
    bool remove(hde::interfaces::IHumanStateObserver& observer)
    {
        std::unique_ptr<Worker> worker;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            auto it = find(observer);
            if (it == m_entries.end()) {
                return false;
            }
            worker = std::move(it->worker);
            m_entries.erase(it);
        }
        // Destroying the worker joins its thread
        worker.reset();
        return true;
    }

    /**
     * @brief Remove all the observers from the list.
     */
    void clear()
    {
        std::vector<Entry> entries;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            entries.swap(m_entries);
        }
        entries.clear();
    }

    /**
     * @brief Notify all the observers with a new snapshot.
     * @param state The snapshot to forward.
     */
    void notify(const hde::HumanState& state)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_dispatch == Dispatch::Sync) {
            for (auto& entry : m_entries) {
                entry.observer->onHumanState(state);
            }
            return;
        }
        if (m_entries.empty()) {
            return;
        }
        auto shared = std::make_shared<const hde::HumanState>(state);
        for (auto& entry : m_entries) {
            entry.worker->push(shared);
        }
    }

    /**
     * @brief Get the number of snapshots dropped because an observer queue was full.
     * @return The number of dropped snapshots since construction.
     */
    std::size_t droppedCount() const { return m_counters.dropped; }

    /**
     * @brief Get the number of exceptions thrown by observers in Async mode.
     * @return The number of exceptions since construction.
     */
    std::size_t exceptionCount() const { return m_counters.exceptions; }

private:
    struct Counters
    {
        std::atomic<std::size_t> dropped{0};
        std::atomic<std::size_t> exceptions{0};
    };

    class Worker
    {
    public:
        Worker(hde::interfaces::IHumanStateObserver& observer,
               std::size_t queueSize,
               Counters& counters)
            : m_observer(observer)
            , m_queueSize(queueSize)
            , m_counters(counters)
            , m_thread([this] { run(); })
        {}

        ~Worker()
        {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_stopping = true;
            }
            m_condition.notify_one();
            m_thread.join();
        }

        Worker(const Worker&) = delete;
        Worker& operator=(const Worker&) = delete;

        void push(std::shared_ptr<const hde::HumanState> state)
        {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                if (m_queue.size() >= m_queueSize) {
                    m_queue.pop_front();
                    ++m_counters.dropped;
                }
                m_queue.push_back(std::move(state));
            }
            m_condition.notify_one();
        }

    private:
        void run()
        {
            while (true) {
                std::shared_ptr<const hde::HumanState> state;
                {
                    std::unique_lock<std::mutex> lock(m_mutex);
                    m_condition.wait(lock, [this] { return m_stopping || !m_queue.empty(); });
                    if (m_stopping) {
                        return;
                    }
                    state = std::move(m_queue.front());
                    m_queue.pop_front();
                }
                try {
                    m_observer.onHumanState(*state);
                }
                catch (...) {
                    ++m_counters.exceptions;
                }
            }
        }

        hde::interfaces::IHumanStateObserver& m_observer;
        const std::size_t m_queueSize;
        Counters& m_counters;
        std::mutex m_mutex;
        std::condition_variable m_condition;
        std::deque<std::shared_ptr<const hde::HumanState>> m_queue;
        bool m_stopping{false};
        // Last member, so that it starts after all the others are initialized
        std::thread m_thread;
    };

    struct Entry
    {
        hde::interfaces::IHumanStateObserver* observer{nullptr};
        std::unique_ptr<Worker> worker;
    };

    std::vector<Entry>::iterator find(const hde::interfaces::IHumanStateObserver& observer)
    {
        return std::find_if(m_entries.begin(), m_entries.end(), [&observer](const Entry& entry) {
            return entry.observer == &observer;
        });
    }

    std::mutex m_mutex;
    Dispatch m_dispatch;
    std::size_t m_queueSize;
    Counters m_counters;
    std::vector<Entry> m_entries;
};

#endif // HDE_HUMANSTATEOBSERVERLIST

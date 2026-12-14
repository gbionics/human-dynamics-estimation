// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_IWEAR_WEARABLEFRAMEUTILS_H
#define WEARABLE_IWEAR_WEARABLEFRAMEUTILS_H

#include "Wearable/IWear/WearableFrame.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace wearable {

    /// Number of lists of a SensorLists.
    constexpr std::size_t NumberOfSensorLists = 16;

    /**
     * @brief Get the sensor type of a frame list.
     * @param list The list, e.g. &WearableFrame::virtualLinkKinSensors.
     */
    template <typename T>
    sensor::SensorType sensorTypeOf(FrameList<T> list)
    {
        static const SensorLists<SensorSample> probe{};
        sensor::SensorType result = sensor::SensorType::Invalid;
        forEachSensorList(probe, [&](sensor::SensorType type, const auto& candidate) {
            using Candidate = std::decay_t<decltype(candidate)>;
            if constexpr (std::is_same_v<Candidate, std::vector<SensorSample<T>>>) {
                if (&(probe.*list) == &candidate) {
                    result = type;
                }
            }
        });
        return result;
    }

    /**
     * @brief Position of a sensor in a frame.
     */
    struct SensorIndex
    {
        sensor::SensorType type = sensor::SensorType::Invalid;
        std::size_t index = 0;
    };

    /**
     * @brief Typed position of a sensor in a frame, for O(1) access.
     */
    template <typename T>
    struct SensorHandle
    {
        FrameList<T> list = nullptr;
        std::size_t index = 0;

        const SensorSample<T>& operator()(const WearableFrame& frame) const
        {
            return (frame.*list)[index];
        }
    };

    class WearableFrameAccessor;
    template <typename T>
    class SensorSelection;
    class WearableFrameMerger;

} // namespace wearable

/**
 * @brief Name-based access to the frames of an observable, built once from its metadata.
 *
 * After build(), the accessor is only read, so it can be used from any thread.
 */
class wearable::WearableFrameAccessor
{
public:
    /**
     * @brief Build the name lookup.
     * @param metadata The metadata of the frames.
     * @return The repeated sensor names; the accessor is built only if empty.
     */
    std::vector<sensor::SensorName> build(const WearableMetadata& metadata)
    {
        m_indices.clear();
        std::vector<sensor::SensorName> duplicates;
        forEachSensorList(metadata, [&](sensor::SensorType type, const auto& list) {
            for (std::size_t i = 0; i < list.size(); ++i) {
                if (!m_indices.emplace(list[i].name, SensorIndex{type, i}).second) {
                    duplicates.push_back(list[i].name);
                }
            }
        });
        m_built = duplicates.empty();
        return duplicates;
    }

    bool isBuilt() const { return m_built; }

    /**
     * @brief Find a sensor of any type.
     */
    std::optional<SensorIndex> findAny(const sensor::SensorName& name) const
    {
        const auto it = m_indices.find(name);
        if (it == m_indices.end()) {
            return std::nullopt;
        }
        return it->second;
    }

    /**
     * @brief Get the handle of a sensor of a given list, to be resolved once and used many times.
     */
    template <typename T>
    std::optional<SensorHandle<T>> handle(FrameList<T> list, const sensor::SensorName& name) const
    {
        const auto index = findAny(name);
        if (!index || index->type != sensorTypeOf(list)) {
            return std::nullopt;
        }
        return SensorHandle<T>{list, index->index};
    }

    /**
     * @brief Find the sample of a sensor by name.
     * @return The sample, or nullptr if the list has no sensor with that name.
     */
    template <typename T>
    const SensorSample<T>*
    find(const WearableFrame& frame, FrameList<T> list, const sensor::SensorName& name) const
    {
        const auto sensorHandle = handle(list, name);
        if (!sensorHandle || sensorHandle->index >= (frame.*list).size()) {
            return nullptr;
        }
        return &(*sensorHandle)(frame);
    }

private:
    std::unordered_map<sensor::SensorName, SensorIndex> m_indices;
    bool m_built = false;
};

/**
 * @brief Subset of the sensors of one list, with detection of updates.
 */
template <typename T>
class wearable::SensorSelection
{
public:
    SensorSelection(FrameList<T> list, std::vector<sensor::SensorName> names)
        : m_list(list)
        , m_names(std::move(names))
    {}

    /**
     * @brief Resolve the names of the selection.
     * @return The names that are not sensors of the list; the selection is usable only if empty.
     */
    std::vector<sensor::SensorName> resolve(const WearableFrameAccessor& accessor)
    {
        m_indices.clear();
        std::vector<sensor::SensorName> missing;
        for (const auto& name : m_names) {
            const auto sensorHandle = accessor.handle(m_list, name);
            if (!sensorHandle) {
                missing.push_back(name);
                continue;
            }
            m_indices.push_back(sensorHandle->index);
        }
        if (!missing.empty()) {
            m_indices.clear();
        }
        m_lastSequenceNumbers.assign(m_indices.size(), 0);
        return missing;
    }

    std::size_t size() const { return m_indices.size(); }

    const sensor::SensorName& name(std::size_t i) const { return m_names[i]; }

    const SensorSample<T>& at(const WearableFrame& frame, std::size_t i) const
    {
        return (frame.*m_list)[m_indices[i]];
    }

    /**
     * @brief Check whether a selected sensor was updated since the previous call.
     */
    bool updated(const WearableFrame& frame)
    {
        bool any = false;
        for (std::size_t i = 0; i < m_indices.size(); ++i) {
            const auto sequenceNumber = at(frame, i).timestamp.sequenceNumber;
            any = any || sequenceNumber != m_lastSequenceNumbers[i];
            m_lastSequenceNumbers[i] = sequenceNumber;
        }
        return any;
    }

private:
    FrameList<T> m_list;
    std::vector<sensor::SensorName> m_names;
    std::vector<std::size_t> m_indices;
    std::vector<std::size_t> m_lastSequenceNumbers;
};

/**
 * @brief Merges the frames of several inputs into a single frame.
 *
 * The merged metadata concatenates, list by list, the metadata of the inputs. Not thread-safe.
 */
class wearable::WearableFrameMerger
{
public:
    /**
     * @brief Build the merged metadata.
     * @param inputs The metadata of the inputs.
     * @return The sensor names provided by more than one input; the merger is usable only if
     * empty.
     */
    std::vector<sensor::SensorName> configure(const std::vector<const WearableMetadata*>& inputs)
    {
        m_metadata = {};
        m_offsets.assign(inputs.size(), {});
        m_sizes.assign(inputs.size(), {});
        m_received.assign(inputs.size(), false);

        std::unordered_set<sensor::SensorName> names;
        std::vector<sensor::SensorName> clashes;
        for (std::size_t input = 0; input < inputs.size(); ++input) {
            std::size_t k = 0;
            forEachSensorList(
                *inputs[input], m_metadata, [&](sensor::SensorType, const auto& in, auto& merged) {
                    m_offsets[input][k] = merged.size();
                    m_sizes[input][k] = in.size();
                    ++k;
                    for (const auto& info : in) {
                        if (!names.insert(info.name).second) {
                            clashes.push_back(info.name);
                        }
                        merged.push_back(info);
                    }
                });
        }
        m_frame = makeFrame(m_metadata);
        return clashes;
    }

    const WearableMetadata& metadata() const { return m_metadata; }

    /// The merged frame; its timestamp is set by the caller.
    WearableFrame& frame() { return m_frame; }
    const WearableFrame& frame() const { return m_frame; }

    /**
     * @brief Copy the samples of an input into the merged frame.
     * @return False if the input frame does not match the input metadata.
     */
    bool update(std::size_t input, const WearableFrame& inputFrame)
    {
        if (input >= m_offsets.size()) {
            return false;
        }
        bool ok = true;
        std::size_t k = 0;
        forEachSensorList(inputFrame, [&](sensor::SensorType, const auto& in) {
            ok = ok && in.size() == m_sizes[input][k];
            ++k;
        });
        if (!ok) {
            return false;
        }
        k = 0;
        forEachSensorList(
            inputFrame, m_frame, [&](sensor::SensorType, const auto& in, auto& merged) {
                std::copy(in.begin(), in.end(), merged.begin() + m_offsets[input][k]);
                ++k;
            });
        m_received[input] = true;
        return true;
    }

    /**
     * @brief Check whether an input was updated at least once.
     */
    bool inputReceived(std::size_t input) const
    {
        return input < m_received.size() && m_received[input];
    }

    /**
     * @brief Check whether every input was updated at least once.
     */
    bool hasAllInputs() const
    {
        return std::all_of(m_received.begin(), m_received.end(), [](bool r) { return r; });
    }

private:
    WearableMetadata m_metadata;
    WearableFrame m_frame;
    std::vector<std::array<std::size_t, NumberOfSensorLists>> m_offsets;
    std::vector<std::array<std::size_t, NumberOfSensorLists>> m_sizes;
    std::vector<bool> m_received;
};

#endif // WEARABLE_IWEAR_WEARABLEFRAMEUTILS_H

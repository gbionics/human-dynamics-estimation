// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_HUMANSTATE
#define HDE_HUMANSTATE

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace hde {
    struct HumanState;
} // namespace hde

/**
 * @brief Coherent snapshot of the human state produced at a single point in time.
 *
 * Optional fields are empty when the measurement is not available in this snapshot.
 */
struct hde::HumanState
{
    /// Production time of the snapshot in seconds; producers and consumers must agree on the clock.
    double timestamp = 0.0;
    /// Monotonically increasing counter of the produced snapshots.
    std::size_t sequenceNumber = 0;

    std::vector<std::string> jointNames;
    std::string baseName;

    std::vector<double> jointPositions;
    std::array<double, 3> basePosition{};
    /// Base orientation quaternion in the order [w, x, y, z].
    std::array<double, 4> baseOrientation{1.0, 0.0, 0.0, 0.0};

    std::optional<std::vector<double>> jointVelocities;
    /// Base velocity in the order [linear(3), angular(3)].
    std::optional<std::array<double, 6>> baseVelocity;
    std::optional<std::array<double, 3>> comPosition;
    std::optional<std::array<double, 3>> comVelocity;

    /**
     * @brief Get the number of joints of the snapshot.
     * @return The number of joint names.
     */
    std::size_t numberOfJoints() const { return jointNames.size(); }
};

#endif // HDE_HUMANSTATE

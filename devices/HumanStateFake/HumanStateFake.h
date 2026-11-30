// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HDE_DEVICES_HUMANSTATEFAKE
#define HDE_DEVICES_HUMANSTATEFAKE

#include <hde/interfaces/IHumanState.h>
#include <hde/interfaces/IHumanStateObservable.h>

#include <yarp/dev/DeviceDriver.h>
#include <yarp/os/PeriodicThread.h>

#include <memory>

namespace hde::devices {
    class HumanStateFake;
} // namespace hde::devices

/**
 * @brief Device producing a synthetic human state, to test the human state pipeline without
 * sensors.
 *
 * The joints are the 1-DoF joints of the model. Each joint follows
 * amplitude * sin(2 * pi * frequency * t + phase), with a different phase per joint, and its
 * velocity is the exact derivative. The base is fixed at basePosition, or moves on a horizontal
 * circle of radius 0.5 m around it if moveBase is true. The CoM is computed from the model.
 *
 * Parameters:
 * | Name              | Type   | Default       | Description                                    |
 * |-------------------|--------|---------------|------------------------------------------------|
 * | urdf              | string | -             | Model file, found with the ResourceFinder      |
 * | baseLink          | string | model default | Base link                                      |
 * | period            | double | 0.01          | Publishing period in seconds                   |
 * | amplitude         | double | 0.3           | Amplitude of the joint motion in rad           |
 * | frequency         | double | 0.2           | Frequency of the joint and base motion in Hz   |
 * | basePosition      | list   | (0.0 0.0 0.0) | Base position, or centre of the base circle    |
 * | moveBase          | bool   | false         | Move the base on a circle                      |
 * | dropSnapshotEvery | int    | 0             | Skip one snapshot every N (0 never), keeping   |
 * |                   |        |               | the sequence number, to produce gaps           |
 * | observerDispatch  | string | async         | sync or async                                  |
 * | observerQueueSize | int    | 1             | Snapshots queued per observer in async mode    |
 *
 * The getters return the last published snapshot.
 */
class hde::devices::HumanStateFake final
    : public yarp::dev::DeviceDriver
    , private yarp::os::PeriodicThread
    , public hde::interfaces::IHumanState
    , public hde::interfaces::IHumanStateObservable
{
private:
    class impl;
    std::unique_ptr<impl> pImpl;

public:
    HumanStateFake();
    ~HumanStateFake() override;

    // DeviceDriver interface
    bool open(yarp::os::Searchable& config) override;
    bool close() override;

    // PeriodicThread
    void run() override;

    // IHumanState interface
    std::vector<std::string> getJointNames() const override;
    std::string getBaseName() const override;
    size_t getNumberOfJoints() const override;
    std::vector<double> getJointPositions() const override;
    std::vector<double> getJointVelocities() const override;
    std::array<double, 3> getBasePosition() const override;
    std::array<double, 4> getBaseOrientation() const override;
    std::array<double, 6> getBaseVelocity() const override;
    std::array<double, 3> getCoMPosition() const override;
    std::array<double, 3> getCoMVelocity() const override;

    // IHumanStateObservable interface
    bool registerHumanStateObserver(hde::interfaces::IHumanStateObserver& observer) override;
    bool unregisterHumanStateObserver(hde::interfaces::IHumanStateObserver& observer) override;
};

#endif // HDE_DEVICES_HUMANSTATEFAKE

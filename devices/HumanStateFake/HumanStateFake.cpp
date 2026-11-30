// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "HumanStateFake.h"

#include <hde/HumanState.h>
#include <hde/HumanStateObserverList.h>
#include <hde/yarp_utils/HumanStateYarpUtils.h>

#include <iDynTree/KinDynComputations.h>
#include <iDynTree/ModelLoader.h>

#include <yarp/os/Bottle.h>
#include <yarp/os/LogStream.h>
#include <yarp/os/ResourceFinder.h>
#include <yarp/os/Time.h>

#include <cmath>
#include <mutex>
#include <string>
#include <vector>

const std::string DeviceName = "HumanStateFake";
const std::string LogPrefix = DeviceName + " :";

namespace {
    constexpr double DefaultPeriod = 0.01;
    constexpr double DefaultAmplitude = 0.3;
    constexpr double DefaultFrequency = 0.2;
    constexpr double BaseCircleRadius = 0.5;
    constexpr double Pi = 3.14159265358979323846;
} // namespace

using namespace hde::devices;

class HumanStateFake::impl
{
public:
    iDynTree::KinDynComputations kinDyn;
    // Offset of each published joint in the model DoFs
    std::vector<std::size_t> dofOffsets;

    double amplitude = DefaultAmplitude;
    double frequency = DefaultFrequency;
    std::array<double, 3> basePosition{};
    bool moveBase = false;
    std::size_t dropSnapshotEvery = 0;

    double startTime = 0.0;
    // Snapshot under construction, accessed only by the periodic thread
    hde::HumanState state;

    hde::HumanStateObserverList observers;
    std::size_t reportedDroppedStates = 0;

    // Last published snapshot, returned by the getters
    mutable std::mutex mutex;
    hde::HumanState published;

    /**
     * @brief Parse the motion and testing options.
     * @param config The device configuration.
     * @return True on success, false if an option is not valid.
     */
    bool parseOptions(const yarp::os::Searchable& config);

    /**
     * @brief Load the model and select the published joints and the base link.
     * @param config The device configuration.
     * @return True on success, false otherwise.
     */
    bool loadModel(const yarp::os::Searchable& config);

    /**
     * @brief Fill the snapshot for the given time since the start.
     * @param time The time since the start in seconds.
     */
    void computeState(double time);
};

bool HumanStateFake::impl::parseOptions(const yarp::os::Searchable& config)
{
    amplitude = config.check("amplitude", yarp::os::Value(DefaultAmplitude)).asFloat64();
    frequency = config.check("frequency", yarp::os::Value(DefaultFrequency)).asFloat64();
    moveBase = config.check("moveBase", yarp::os::Value(false)).asBool();

    if (config.check("basePosition")) {
        const yarp::os::Bottle* list = config.find("basePosition").asList();
        if (!list || list->size() != 3) {
            yError() << LogPrefix << "basePosition must be a list of 3 numbers";
            return false;
        }
        for (std::size_t i = 0; i < 3; ++i) {
            basePosition[i] = list->get(i).asFloat64();
        }
    }

    if (config.check("dropSnapshotEvery")) {
        const yarp::os::Value& value = config.find("dropSnapshotEvery");
        if (!value.isInt32() || value.asInt32() < 0) {
            yError() << LogPrefix << "dropSnapshotEvery must be a non-negative integer";
            return false;
        }
        dropSnapshotEvery = static_cast<std::size_t>(value.asInt32());
    }

    return true;
}

bool HumanStateFake::impl::loadModel(const yarp::os::Searchable& config)
{
    if (!(config.check("urdf") && config.find("urdf").isString())) {
        yError() << LogPrefix << "urdf option not found or not valid";
        return false;
    }

    const std::string urdfFileName = config.find("urdf").asString();
    const std::string urdfFilePath =
        yarp::os::ResourceFinder::getResourceFinderSingleton().findFile(urdfFileName);
    if (urdfFilePath.empty()) {
        yError() << LogPrefix << "Failed to find file" << urdfFileName;
        return false;
    }

    iDynTree::ModelLoader modelLoader;
    if (!modelLoader.loadModelFromFile(urdfFilePath) || !modelLoader.isValid()) {
        yError() << LogPrefix << "Failed to load model" << urdfFilePath;
        return false;
    }
    const iDynTree::Model& model = modelLoader.model();

    if (!kinDyn.loadRobotModel(model)) {
        yError() << LogPrefix << "Failed to load the model in KinDynComputations";
        return false;
    }

    const std::string baseLink =
        config.check("baseLink", yarp::os::Value(model.getLinkName(model.getDefaultBaseLink())))
            .asString();
    if (!kinDyn.setFloatingBase(baseLink)) {
        yError() << LogPrefix << "Failed to set the base link" << baseLink;
        return false;
    }
    state.baseName = baseLink;

    for (std::size_t jointIndex = 0; jointIndex < model.getNrOfJoints(); ++jointIndex) {
        const iDynTree::IJointConstPtr joint = model.getJoint(jointIndex);
        if (joint->getNrOfDOFs() == 1) {
            state.jointNames.emplace_back(model.getJointName(jointIndex));
            dofOffsets.push_back(joint->getDOFsOffset());
        }
    }

    yInfo() << LogPrefix << "Publishing" << state.jointNames.size() << "joints, base link"
            << baseLink;
    return true;
}

void HumanStateFake::impl::computeState(double time)
{
    const std::size_t numberOfJoints = state.jointNames.size();
    const double omega = 2.0 * Pi * frequency;

    std::vector<double> jointVelocities(numberOfJoints);
    state.jointPositions.resize(numberOfJoints);
    iDynTree::VectorDynSize s(kinDyn.getNrOfDegreesOfFreedom());
    iDynTree::VectorDynSize sDot(kinDyn.getNrOfDegreesOfFreedom());
    s.zero();
    sDot.zero();
    for (std::size_t i = 0; i < numberOfJoints; ++i) {
        const double phase = 2.0 * Pi * static_cast<double>(i) / static_cast<double>(numberOfJoints);
        state.jointPositions[i] = amplitude * std::sin(omega * time + phase);
        jointVelocities[i] = amplitude * omega * std::cos(omega * time + phase);
        s(dofOffsets[i]) = state.jointPositions[i];
        sDot(dofOffsets[i]) = jointVelocities[i];
    }

    std::array<double, 3> baseLinearVelocity{};
    state.basePosition = basePosition;
    if (moveBase) {
        state.basePosition[0] += BaseCircleRadius * std::cos(omega * time);
        state.basePosition[1] += BaseCircleRadius * std::sin(omega * time);
        baseLinearVelocity = {-BaseCircleRadius * omega * std::sin(omega * time),
                              BaseCircleRadius * omega * std::cos(omega * time),
                              0.0};
    }
    state.baseOrientation = {1.0, 0.0, 0.0, 0.0};

    const iDynTree::Transform worldTBase(
        iDynTree::Rotation::Identity(),
        iDynTree::Position(state.basePosition[0], state.basePosition[1], state.basePosition[2]));
    iDynTree::Twist baseTwist = iDynTree::Twist::Zero();
    for (unsigned int i = 0; i < 3; ++i) {
        baseTwist.getLinearVec3().setVal(i, baseLinearVelocity[i]);
    }
    iDynTree::Vector3 gravity;
    gravity.zero();
    gravity(2) = -9.81;
    kinDyn.setRobotState(worldTBase, s, baseTwist, sDot, gravity);

    const iDynTree::Position comPosition = kinDyn.getCenterOfMassPosition();
    const iDynTree::Vector3 comVelocity = kinDyn.getCenterOfMassVelocity();

    state.jointVelocities = std::move(jointVelocities);
    state.baseVelocity = std::array<double, 6>{
        baseLinearVelocity[0], baseLinearVelocity[1], baseLinearVelocity[2], 0.0, 0.0, 0.0};
    state.comPosition = std::array<double, 3>{comPosition(0), comPosition(1), comPosition(2)};
    state.comVelocity = std::array<double, 3>{comVelocity(0), comVelocity(1), comVelocity(2)};
}

HumanStateFake::HumanStateFake()
    : PeriodicThread(DefaultPeriod)
    , pImpl{new impl()}
{}

HumanStateFake::~HumanStateFake()
{
    close();
}

bool HumanStateFake::open(yarp::os::Searchable& config)
{
    hde::yarp_utils::ObserverDispatchConfig dispatchConfig;
    dispatchConfig.dispatch = hde::HumanStateObserverList::Dispatch::Async;
    if (!hde::yarp_utils::parseObserverDispatchConfig(config, dispatchConfig, LogPrefix)
        || !pImpl->observers.configure(dispatchConfig.dispatch, dispatchConfig.queueSize)) {
        yError() << LogPrefix << "Failed to configure the observer dispatch";
        return false;
    }

    if (!pImpl->parseOptions(config) || !pImpl->loadModel(config)) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(pImpl->mutex);
        pImpl->published.jointNames = pImpl->state.jointNames;
        pImpl->published.baseName = pImpl->state.baseName;
    }

    setPeriod(config.check("period", yarp::os::Value(DefaultPeriod)).asFloat64());
    pImpl->startTime = yarp::os::Time::now();
    if (!start()) {
        yError() << LogPrefix << "Failed to start the thread";
        return false;
    }
    return true;
}

bool HumanStateFake::close()
{
    if (isRunning()) {
        stop();
    }
    pImpl->observers.clear();
    return true;
}

void HumanStateFake::run()
{
    const double now = yarp::os::Time::now();
    ++pImpl->state.sequenceNumber;
    if (pImpl->dropSnapshotEvery != 0
        && pImpl->state.sequenceNumber % pImpl->dropSnapshotEvery == 0) {
        return;
    }

    pImpl->state.timestamp = now;
    pImpl->computeState(now - pImpl->startTime);

    {
        std::lock_guard<std::mutex> lock(pImpl->mutex);
        pImpl->published = pImpl->state;
    }

    // The snapshot is written only by this thread, so it can be read without holding the mutex
    pImpl->observers.notify(pImpl->state);

    const std::size_t droppedStates = pImpl->observers.droppedCount();
    if (droppedStates != pImpl->reportedDroppedStates) {
        yWarningThrottle(5.0) << LogPrefix << droppedStates
                              << "human states dropped so far because observers are slower than"
                              << "the producer";
        pImpl->reportedDroppedStates = droppedStates;
    }
}

std::vector<std::string> HumanStateFake::getJointNames() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.jointNames;
}

std::string HumanStateFake::getBaseName() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.baseName;
}

size_t HumanStateFake::getNumberOfJoints() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.jointNames.size();
}

std::vector<double> HumanStateFake::getJointPositions() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.jointPositions;
}

std::vector<double> HumanStateFake::getJointVelocities() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.jointVelocities.value_or(std::vector<double>{});
}

std::array<double, 3> HumanStateFake::getBasePosition() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.basePosition;
}

std::array<double, 4> HumanStateFake::getBaseOrientation() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.baseOrientation;
}

std::array<double, 6> HumanStateFake::getBaseVelocity() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.baseVelocity.value_or(std::array<double, 6>{});
}

std::array<double, 3> HumanStateFake::getCoMPosition() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.comPosition.value_or(std::array<double, 3>{});
}

std::array<double, 3> HumanStateFake::getCoMVelocity() const
{
    std::lock_guard<std::mutex> lock(pImpl->mutex);
    return pImpl->published.comVelocity.value_or(std::array<double, 3>{});
}

bool HumanStateFake::registerHumanStateObserver(hde::interfaces::IHumanStateObserver& observer)
{
    return pImpl->observers.add(observer);
}

bool HumanStateFake::unregisterHumanStateObserver(
    hde::interfaces::IHumanStateObserver& observer)
{
    return pImpl->observers.remove(observer);
}

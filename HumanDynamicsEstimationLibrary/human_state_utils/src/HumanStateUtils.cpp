// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include <hde/human_state_utils/HumanStateUtils.h>

#include <trintrin/msgs/HumanState.h>

#include <yarp/os/LogStream.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <vector>

namespace {
    constexpr double NotAvailable = std::numeric_limits<double>::quiet_NaN();
    constexpr std::array<double, 3> MissingArray3{NotAvailable, NotAvailable, NotAvailable};
    constexpr std::array<double, 6> MissingArray6{
        NotAvailable, NotAvailable, NotAvailable, NotAvailable, NotAvailable, NotAvailable};

    bool containsNaN(const double* begin, const double* end)
    {
        return std::any_of(begin, end, [](double v) { return std::isnan(v); });
    }

    template <std::size_t N>
    std::optional<std::array<double, N>> toOptional(const std::array<double, N>& values)
    {
        if (containsNaN(values.data(), values.data() + N)) {
            return std::nullopt;
        }
        return values;
    }
} // namespace

namespace hde::utils::human_state {

    bool parseObserverDispatchConfig(const yarp::os::Searchable& config,
                                     ObserverDispatchConfig& dispatchConfig,
                                     const std::string& logPrefix)
    {
        if (config.check("observerDispatch")) {
            const yarp::os::Value& value = config.find("observerDispatch");
            const std::string dispatch = value.isString() ? value.asString() : "";
            if (dispatch == "sync") {
                dispatchConfig.dispatch = hde::HumanStateObserverList::Dispatch::Sync;
            }
            else if (dispatch == "async") {
                dispatchConfig.dispatch = hde::HumanStateObserverList::Dispatch::Async;
            }
            else {
                yError() << logPrefix << "observerDispatch must be either \"sync\" or \"async\"";
                return false;
            }
        }

        if (config.check("observerQueueSize")) {
            const yarp::os::Value& value = config.find("observerQueueSize");
            if (!value.isInt32() || value.asInt32() < 1) {
                yError() << logPrefix << "observerQueueSize must be an integer greater than 0";
                return false;
            }
            dispatchConfig.queueSize = static_cast<std::size_t>(value.asInt32());
        }

        const bool isAsync = dispatchConfig.dispatch == hde::HumanStateObserverList::Dispatch::Async;
        yInfo() << logPrefix << "Observer dispatch:" << (isAsync ? "async" : "sync")
                << "- queue size:" << dispatchConfig.queueSize;
        return true;
    }

    void toMessage(const hde::HumanState& state,
                   trintrin::msgs::HumanState& message,
                   yarp::os::Stamp& stamp)
    {
        message.jointNames = state.jointNames;
        message.baseName = state.baseName;
        message.positions = state.jointPositions;
        message.velocities = state.jointVelocities
                                 ? *state.jointVelocities
                                 : std::vector<double>(state.jointPositions.size(), NotAvailable);

        message.baseOriginWRTGlobal = {
            state.basePosition[0], state.basePosition[1], state.basePosition[2]};
        message.baseOrientationWRTGlobal = {
            state.baseOrientation[0],
            {state.baseOrientation[1], state.baseOrientation[2], state.baseOrientation[3]}};

        const auto baseVelocity = state.baseVelocity.value_or(MissingArray6);
        message.baseVelocityWRTGlobal.assign(baseVelocity.begin(), baseVelocity.end());

        const auto comPosition = state.comPosition.value_or(MissingArray3);
        const auto comVelocity = state.comVelocity.value_or(MissingArray3);
        message.CoMPositionWRTGlobal = {comPosition[0], comPosition[1], comPosition[2]};
        message.CoMVelocityWRTGlobal = {comVelocity[0], comVelocity[1], comVelocity[2]};

        // yarp::os::Stamp holds a non-negative int counter
        const auto count = static_cast<int>(
            state.sequenceNumber % (static_cast<std::size_t>(std::numeric_limits<int>::max()) + 1));
        stamp = yarp::os::Stamp(count, state.timestamp);
    }

    bool fromMessage(const trintrin::msgs::HumanState& message,
                     const yarp::os::Stamp& stamp,
                     hde::HumanState& state)
    {
        const bool hasStamp = stamp.isValid();
        if (hasStamp) {
            state.timestamp = stamp.getTime();
            state.sequenceNumber = static_cast<std::size_t>(stamp.getCount());
        }

        state.jointNames = message.jointNames;
        state.baseName = message.baseName;
        state.jointPositions = message.positions;
        state.basePosition = {message.baseOriginWRTGlobal.x,
                              message.baseOriginWRTGlobal.y,
                              message.baseOriginWRTGlobal.z};
        state.baseOrientation = {message.baseOrientationWRTGlobal.w,
                                 message.baseOrientationWRTGlobal.imaginary.x,
                                 message.baseOrientationWRTGlobal.imaginary.y,
                                 message.baseOrientationWRTGlobal.imaginary.z};

        const auto& velocities = message.velocities;
        state.jointVelocities.reset();
        if (!velocities.empty()
            && !containsNaN(velocities.data(), velocities.data() + velocities.size())) {
            state.jointVelocities = velocities;
        }

        const auto& baseVelocity = message.baseVelocityWRTGlobal;
        state.baseVelocity.reset();
        if (baseVelocity.size() == 6) {
            state.baseVelocity = toOptional<6>({baseVelocity[0],
                                                baseVelocity[1],
                                                baseVelocity[2],
                                                baseVelocity[3],
                                                baseVelocity[4],
                                                baseVelocity[5]});
        }

        state.comPosition = toOptional<3>({message.CoMPositionWRTGlobal.x,
                                           message.CoMPositionWRTGlobal.y,
                                           message.CoMPositionWRTGlobal.z});
        state.comVelocity = toOptional<3>({message.CoMVelocityWRTGlobal.x,
                                           message.CoMVelocityWRTGlobal.y,
                                           message.CoMVelocityWRTGlobal.z});

        return hasStamp;
    }

    hde::HumanState readHumanState(const hde::interfaces::IHumanState& iHumanState,
                                   double timestamp,
                                   bool includeNames)
    {
        hde::HumanState state;
        state.timestamp = timestamp;
        if (includeNames) {
            state.jointNames = iHumanState.getJointNames();
            state.baseName = iHumanState.getBaseName();
        }
        state.jointPositions = iHumanState.getJointPositions();
        state.basePosition = iHumanState.getBasePosition();
        state.baseOrientation = iHumanState.getBaseOrientation();
        state.jointVelocities = iHumanState.getJointVelocities();
        state.baseVelocity = iHumanState.getBaseVelocity();
        state.comPosition = iHumanState.getCoMPosition();
        state.comVelocity = iHumanState.getCoMVelocity();
        return state;
    }

    bool viewHumanStateSource(yarp::dev::PolyDriver* poly,
                              hde::interfaces::IHumanStateObservable*& observable,
                              hde::interfaces::IHumanState*& iHumanState)
    {
        observable = nullptr;
        iHumanState = nullptr;
        if (!poly) {
            return false;
        }
        if (!poly->view(observable)) {
            observable = nullptr;
        }
        if (!poly->view(iHumanState)) {
            iHumanState = nullptr;
        }
        return observable || iHumanState;
    }

} // namespace hde::utils::human_state

// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include "FakeIWear.h"

#include <Wearable/IWear/IWear.h>
#include <hde/wearable_utils/WearableFrameConsumer.h>
#include <hde/yarp_utils/WearableYarpUtils.h>

#include <yarp/os/LogStream.h>
#include <yarp/os/Time.h>

#include <cmath>
#include <mutex>
#include <string>

namespace {
    constexpr char DeviceName[] = "FakeIWear";
    constexpr char LogPrefix[] = "FakeIWear :";
    constexpr double DefaultPeriod = 0.01;
} // namespace

using namespace wearable;
using namespace wearable::devices;

namespace {
    template <typename T>
    struct SensorSchedule
    {
        double period = 0.0;
        double nextUpdate = 0.0;
        double phase = 0.0;
        std::size_t updates = 0;
    };

    std::string prefixOf(sensor::SensorType type)
    {
        using T = sensor::SensorType;
        switch (type) {
            case T::Accelerometer:
                return sensor::IAccelerometer::getPrefix();
            case T::EmgSensor:
                return sensor::IEmgSensor::getPrefix();
            case T::Force3DSensor:
                return sensor::IForce3DSensor::getPrefix();
            case T::ForceTorque6DSensor:
                return sensor::IForceTorque6DSensor::getPrefix();
            case T::FreeBodyAccelerationSensor:
                return sensor::IFreeBodyAccelerationSensor::getPrefix();
            case T::Gyroscope:
                return sensor::IGyroscope::getPrefix();
            case T::Magnetometer:
                return sensor::IMagnetometer::getPrefix();
            case T::OrientationSensor:
                return sensor::IOrientationSensor::getPrefix();
            case T::PoseSensor:
                return sensor::IPoseSensor::getPrefix();
            case T::PositionSensor:
                return sensor::IPositionSensor::getPrefix();
            case T::SkinSensor:
                return sensor::ISkinSensor::getPrefix();
            case T::TemperatureSensor:
                return sensor::ITemperatureSensor::getPrefix();
            case T::Torque3DSensor:
                return sensor::ITorque3DSensor::getPrefix();
            case T::VirtualLinkKinSensor:
                return sensor::IVirtualLinkKinSensor::getPrefix();
            case T::VirtualJointKinSensor:
                return sensor::IVirtualJointKinSensor::getPrefix();
            case T::VirtualSphericalJointKinSensor:
                return sensor::IVirtualSphericalJointKinSensor::getPrefix();
            default:
                return {};
        }
    }

    // Deterministic signals; a is the angle of the main sine
    Vector3 vector(double a)
    {
        return {std::sin(a), std::cos(a), 0.5 * std::sin(2 * a)};
    }
    Quaternion rotationZ(double a)
    {
        const double half = 0.25 * std::sin(a);
        return {std::cos(half), 0.0, 0.0, std::sin(half)};
    }

    struct Generator
    {
        double a = 0.0;
        double omega = 0.0;
        std::size_t skinSize = 0;

        void operator()(Vector3& v) const { v = vector(a); }
        void operator()(Quaternion& v) const { v = rotationZ(a); }
        void operator()(double& v) const { v = 25.0 + std::sin(a); }
        void operator()(std::vector<double>& v) const
        {
            v.resize(skinSize);
            for (std::size_t k = 0; k < skinSize; ++k) {
                v[k] = 0.5 + 0.5 * std::sin(a + static_cast<double>(k));
            }
        }
        void operator()(EmgValue& v) const { v = {0.5 + 0.5 * std::sin(a), 1.0}; }
        void operator()(ForceTorque6DValue& v) const
        {
            v.force = vector(a);
            v.torque = vector(a + 1.0);
        }
        void operator()(PoseValue& v) const
        {
            v.orientation = rotationZ(a);
            v.position = vector(a);
        }
        void operator()(VirtualLinkKinValue& v) const
        {
            v.position = vector(a);
            v.orientation = rotationZ(a);
            v.linearVelocity = vector(a + 0.5);
            v.angularVelocity = vector(a + 1.0);
            v.linearAcceleration = vector(a + 1.5);
            v.angularAcceleration = vector(a + 2.0);
        }
        void operator()(VirtualJointKinValue& v) const
        {
            v = {std::sin(a), omega * std::cos(a), -omega * omega * std::sin(a)};
        }
        void operator()(VirtualSphericalJointKinValue& v) const
        {
            v.angleAsRPY = vector(a);
            v.velocity = vector(a + 0.5);
            v.acceleration = vector(a + 1.0);
        }
    };
} // namespace

class FakeIWear::Impl
{
public:
    std::string wearableName;
    double frequency = 0.5;
    std::size_t skinSize = 4;
    std::size_t dropSampleEvery = 0;
    std::size_t errorStatusEvery = 0;

    WearableMetadata metadata;
    SensorLists<SensorSchedule> schedules;
    WearableFrame frame;
    std::size_t sequenceNumber = 0;
    // Configured in open()
    WearableFrameDispatcher dispatcher{hde::event_utils::DeliveryConfig::makeBlocking()};

    std::mutex stampMutex;
    yarp::os::Stamp lastStamp;

    bool parseSensors(const yarp::os::Bottle& sensors);
};

bool FakeIWear::Impl::parseSensors(const yarp::os::Bottle& sensors)
{
    for (std::size_t i = 0; i < sensors.size(); ++i) {
        const yarp::os::Bottle* entry = sensors.get(i).asList();
        if (!entry || entry->size() != 3 || !entry->get(0).isString() || !entry->get(1).isString()
            || !(entry->get(2).isFloat64() || entry->get(2).isInt32())
            || entry->get(2).asFloat64() <= 0) {
            yError() << LogPrefix
                     << "Each element of sensors must be (name type rate), with rate > 0";
            return false;
        }
        const std::string type = entry->get(1).asString();
        const sensor::SensorType sensorType = sensor::sensorTypeFromString(type);
        if (sensorType == sensor::SensorType::Invalid) {
            yError() << LogPrefix << "Invalid sensor type" << type;
            return false;
        }
        const std::string name =
            wearableName + Separator + prefixOf(sensorType) + entry->get(0).asString();
        const double period = 1.0 / entry->get(2).asFloat64();

        forEachSensorList(
            metadata, schedules, [&](sensor::SensorType listType, auto& infos, auto& schedule) {
                if (listType == sensorType) {
                    infos.push_back({name});
                    schedule.push_back({period, 0.0, static_cast<double>(i), 0});
                }
            });
    }
    return true;
}

FakeIWear::FakeIWear()
    : PeriodicThread(DefaultPeriod)
    , m_pImpl(std::make_unique<Impl>())
{}

FakeIWear::~FakeIWear()
{
    close();
}

bool FakeIWear::open(yarp::os::Searchable& config)
{
    m_pImpl->wearableName =
        config.check("wearableName", yarp::os::Value(std::string(DeviceName))).asString();
    m_pImpl->frequency = config.check("frequency", yarp::os::Value(0.5)).asFloat64();
    m_pImpl->skinSize = static_cast<std::size_t>(
        std::max(config.check("skinSize", yarp::os::Value(4)).asInt32(), 0));
    m_pImpl->dropSampleEvery = static_cast<std::size_t>(
        std::max(config.check("dropSampleEvery", yarp::os::Value(0)).asInt32(), 0));
    m_pImpl->errorStatusEvery = static_cast<std::size_t>(
        std::max(config.check("errorStatusEvery", yarp::os::Value(0)).asInt32(), 0));
    const double period = config.check("period", yarp::os::Value(DefaultPeriod)).asFloat64();

    if (!(config.check("sensors") && config.find("sensors").isList())) {
        yError() << LogPrefix << "sensors option not found or not valid";
        return false;
    }
    if (!m_pImpl->parseSensors(*config.find("sensors").asList())) {
        return false;
    }

    auto deliveryConfig = hde::event_utils::DeliveryConfig::makeNonBlocking(
        1, hde::event_utils::DeliveryConfig::NoStopGracePeriod);
    if (!hde::yarp_utils::parseDeliveryConfig(config, deliveryConfig, LogPrefix)
        || !m_pImpl->dispatcher.configure(deliveryConfig)) {
        yError() << LogPrefix << "Failed to configure the delivery";
        return false;
    }

    configureFrameBackedIWear(m_pImpl->wearableName + Separator, m_pImpl->metadata);
    m_pImpl->frame = makeFrame(m_pImpl->metadata);

    setPeriod(period);
    if (!start()) {
        yError() << LogPrefix << "Failed to start the thread";
        return false;
    }
    return true;
}

bool FakeIWear::close()
{
    if (isRunning()) {
        stop();
    }
    m_pImpl->dispatcher.stop();
    return true;
}

void FakeIWear::run()
{
    const double now = yarp::os::Time::now();
    const double omega = 2.0 * M_PI * m_pImpl->frequency;
    Impl& impl = *m_pImpl;

    bool updated = false;
    forEachSensorList(
        impl.schedules, impl.frame, [&](sensor::SensorType, auto& schedule, auto& samples) {
            for (std::size_t i = 0; i < schedule.size(); ++i) {
                auto& s = schedule[i];
                if (now < s.nextUpdate) {
                    continue;
                }
                s.nextUpdate = s.nextUpdate == 0.0 ? now + s.period : s.nextUpdate + s.period;
                ++s.updates;
                if (impl.dropSampleEvery > 0 && s.updates % impl.dropSampleEvery == 0) {
                    continue;
                }
                auto& sample = samples[i];
                Generator{omega * now + s.phase, omega, impl.skinSize}(sample.value);
                sample.status = impl.errorStatusEvery > 0 && s.updates % impl.errorStatusEvery == 0
                                    ? sensor::SensorStatus::Error
                                    : sensor::SensorStatus::Ok;
                sample.timestamp = {now, s.updates};
                updated = true;
            }
        });
    if (!updated) {
        return;
    }

    impl.frame.timestamp = {now, ++impl.sequenceNumber};
    updateFrameBackedIWear(impl.frame);
    {
        std::lock_guard<std::mutex> lock(impl.stampMutex);
        impl.lastStamp = yarp::os::Stamp(static_cast<int>(impl.sequenceNumber % 0x7FFFFFFF), now);
    }
    impl.dispatcher.dispatch(impl.frame);
}

yarp::os::Stamp FakeIWear::getLastInputStamp()
{
    std::lock_guard<std::mutex> lock(m_pImpl->stampMutex);
    return m_pImpl->lastStamp;
}

const WearableMetadata& FakeIWear::getWearableMetadata() const
{
    return m_pImpl->metadata;
}

RegistrationResult FakeIWear::registerWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.registerObserver(observer);
}

RegistrationResult FakeIWear::unregisterWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.unregisterObserver(observer);
}

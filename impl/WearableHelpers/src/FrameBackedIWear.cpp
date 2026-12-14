// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include <Wearable/IWear/FrameBackedIWear.h>
#include <Wearable/IWear/Sensors/impl/SensorsImpl.h>

#include <mutex>
#include <unordered_map>

using namespace wearable;
namespace impl = wearable::sensor::impl;

namespace {
    // Sensor objects with the same list names of SensorLists, to be used with forEachSensorList
    struct Sensors
    {
        std::vector<std::shared_ptr<impl::Accelerometer>> accelerometers;
        std::vector<std::shared_ptr<impl::EmgSensor>> emgSensors;
        std::vector<std::shared_ptr<impl::Force3DSensor>> force3DSensors;
        std::vector<std::shared_ptr<impl::ForceTorque6DSensor>> forceTorque6DSensors;
        std::vector<std::shared_ptr<impl::FreeBodyAccelerationSensor>> freeBodyAccelerationSensors;
        std::vector<std::shared_ptr<impl::Gyroscope>> gyroscopes;
        std::vector<std::shared_ptr<impl::Magnetometer>> magnetometers;
        std::vector<std::shared_ptr<impl::OrientationSensor>> orientationSensors;
        std::vector<std::shared_ptr<impl::PoseSensor>> poseSensors;
        std::vector<std::shared_ptr<impl::PositionSensor>> positionSensors;
        std::vector<std::shared_ptr<impl::SkinSensor>> skinSensors;
        std::vector<std::shared_ptr<impl::TemperatureSensor>> temperatureSensors;
        std::vector<std::shared_ptr<impl::Torque3DSensor>> torque3DSensors;
        std::vector<std::shared_ptr<impl::VirtualLinkKinSensor>> virtualLinkKinSensors;
        std::vector<std::shared_ptr<impl::VirtualJointKinSensor>> virtualJointKinSensors;
        std::vector<std::shared_ptr<impl::VirtualSphericalJointKinSensor>>
            virtualSphericalJointKinSensors;
    };

    template <typename S>
    void set(S& s, const Vector3& v)
    {
        s.setBuffer(v);
    }
    void set(impl::EmgSensor& s, const EmgValue& v)
    {
        s.setBuffer(v.value, v.normalization);
    }
    void set(impl::ForceTorque6DSensor& s, const ForceTorque6DValue& v)
    {
        s.setBuffer(v.force, v.torque);
    }
    void set(impl::OrientationSensor& s, const Quaternion& v)
    {
        s.setBuffer(v);
    }
    void set(impl::PoseSensor& s, const PoseValue& v)
    {
        s.setBuffer(v.orientation, v.position);
    }
    void set(impl::SkinSensor& s, const std::vector<double>& v)
    {
        s.setBuffer(v);
    }
    void set(impl::TemperatureSensor& s, double v)
    {
        s.setBuffer(v);
    }
    void set(impl::VirtualLinkKinSensor& s, const VirtualLinkKinValue& v)
    {
        s.setBuffer(v.linearAcceleration,
                    v.angularAcceleration,
                    v.linearVelocity,
                    v.angularVelocity,
                    v.position,
                    v.orientation);
    }
    void set(impl::VirtualJointKinSensor& s, const VirtualJointKinValue& v)
    {
        s.setBuffer(v.position, v.velocity, v.acceleration);
    }
    void set(impl::VirtualSphericalJointKinSensor& s, const VirtualSphericalJointKinValue& v)
    {
        s.setBuffer(v.angleAsRPY, v.velocity, v.acceleration);
    }

    // Lower values have higher priority when combining the sensor statuses
    int priority(sensor::SensorStatus status)
    {
        switch (status) {
            case sensor::SensorStatus::Overflow:
                return 1;
            case sensor::SensorStatus::Timeout:
                return 2;
            case sensor::SensorStatus::Calibrating:
                return 3;
            case sensor::SensorStatus::WaitingForFirstRead:
                return 4;
            case sensor::SensorStatus::Ok:
                return 5;
            default:
                return 0;
        }
    }
} // namespace

class FrameBackedIWear::Impl
{
public:
    WearableName wearableName;
    Sensors sensors;
    std::unordered_map<sensor::SensorName, SensorPtr<const sensor::ISensor>> sensorsByName;

    mutable std::mutex mutex;
    WearStatus status = WearStatus::WaitingForFirstRead;
    TimeStamp timestamp;

    template <typename Interface>
    SensorPtr<const Interface> find(const sensor::SensorName& name) const
    {
        const auto it = sensorsByName.find(name);
        if (it == sensorsByName.end()) {
            return nullptr;
        }
        return std::dynamic_pointer_cast<const Interface>(it->second);
    }
};

FrameBackedIWear::FrameBackedIWear()
    : m_pImpl(std::make_unique<Impl>())
{}

FrameBackedIWear::~FrameBackedIWear() = default;

void FrameBackedIWear::configureFrameBackedIWear(const WearableName& wearableName,
                                                 const WearableMetadata& metadata)
{
    m_pImpl->wearableName = wearableName;
    m_pImpl->sensors = {};
    m_pImpl->sensorsByName.clear();
    forEachSensorList(
        metadata, m_pImpl->sensors, [this](sensor::SensorType, const auto& infos, auto& sensors) {
            using Sensor = typename std::decay_t<decltype(sensors)>::value_type::element_type;
            for (const auto& info : infos) {
                auto s =
                    std::make_shared<Sensor>(info.name, sensor::SensorStatus::WaitingForFirstRead);
                m_pImpl->sensorsByName.emplace(info.name, s);
                sensors.push_back(std::move(s));
            }
        });
}

void FrameBackedIWear::updateFrameBackedIWear(const WearableFrame& frame)
{
    std::lock_guard<std::mutex> lock(m_pImpl->mutex);
    WearStatus status = WearStatus::Ok;
    forEachSensorList(
        frame, m_pImpl->sensors, [&status](sensor::SensorType, const auto& samples, auto& sensors) {
            for (std::size_t i = 0; i < samples.size() && i < sensors.size(); ++i) {
                if (samples[i].status != sensor::SensorStatus::WaitingForFirstRead) {
                    set(*sensors[i], samples[i].value);
                }
                sensors[i]->setStatus(samples[i].status);
                if (priority(samples[i].status) < priority(status)) {
                    status = samples[i].status;
                }
            }
        });
    m_pImpl->status = status;
    m_pImpl->timestamp = frame.timestamp;
}

WearableName FrameBackedIWear::getWearableName() const
{
    return m_pImpl->wearableName;
}

WearStatus FrameBackedIWear::getStatus() const
{
    std::lock_guard<std::mutex> lock(m_pImpl->mutex);
    return m_pImpl->status;
}

TimeStamp FrameBackedIWear::getTimeStamp() const
{
    std::lock_guard<std::mutex> lock(m_pImpl->mutex);
    return m_pImpl->timestamp;
}

SensorPtr<const sensor::ISensor> FrameBackedIWear::getSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::ISensor>(name);
}

VectorOfSensorPtr<const sensor::ISensor>
FrameBackedIWear::getSensors(const sensor::SensorType type) const
{
    VectorOfSensorPtr<const sensor::ISensor> result;
    forEachSensorList(m_pImpl->sensors, [&](sensor::SensorType listType, const auto& sensors) {
        if (listType == type) {
            result.assign(sensors.begin(), sensors.end());
        }
    });
    return result;
}

ElementPtr<const actuator::IActuator>
FrameBackedIWear::getActuator(const actuator::ActuatorName) const
{
    return nullptr;
}

VectorOfElementPtr<const actuator::IActuator>
FrameBackedIWear::getActuators(const actuator::ActuatorType) const
{
    return {};
}

SensorPtr<const sensor::IAccelerometer>
FrameBackedIWear::getAccelerometer(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IAccelerometer>(name);
}

SensorPtr<const sensor::IEmgSensor>
FrameBackedIWear::getEmgSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IEmgSensor>(name);
}

SensorPtr<const sensor::IForce3DSensor>
FrameBackedIWear::getForce3DSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IForce3DSensor>(name);
}

SensorPtr<const sensor::IForceTorque6DSensor>
FrameBackedIWear::getForceTorque6DSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IForceTorque6DSensor>(name);
}

SensorPtr<const sensor::IFreeBodyAccelerationSensor>
FrameBackedIWear::getFreeBodyAccelerationSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IFreeBodyAccelerationSensor>(name);
}

SensorPtr<const sensor::IGyroscope>
FrameBackedIWear::getGyroscope(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IGyroscope>(name);
}

SensorPtr<const sensor::IMagnetometer>
FrameBackedIWear::getMagnetometer(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IMagnetometer>(name);
}

SensorPtr<const sensor::IOrientationSensor>
FrameBackedIWear::getOrientationSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IOrientationSensor>(name);
}

SensorPtr<const sensor::IPoseSensor>
FrameBackedIWear::getPoseSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IPoseSensor>(name);
}

SensorPtr<const sensor::IPositionSensor>
FrameBackedIWear::getPositionSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IPositionSensor>(name);
}

SensorPtr<const sensor::ISkinSensor>
FrameBackedIWear::getSkinSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::ISkinSensor>(name);
}

SensorPtr<const sensor::ITemperatureSensor>
FrameBackedIWear::getTemperatureSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::ITemperatureSensor>(name);
}

SensorPtr<const sensor::ITorque3DSensor>
FrameBackedIWear::getTorque3DSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::ITorque3DSensor>(name);
}

SensorPtr<const sensor::IVirtualLinkKinSensor>
FrameBackedIWear::getVirtualLinkKinSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IVirtualLinkKinSensor>(name);
}

SensorPtr<const sensor::IVirtualJointKinSensor>
FrameBackedIWear::getVirtualJointKinSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IVirtualJointKinSensor>(name);
}

SensorPtr<const sensor::IVirtualSphericalJointKinSensor>
FrameBackedIWear::getVirtualSphericalJointKinSensor(const sensor::SensorName name) const
{
    return m_pImpl->find<sensor::IVirtualSphericalJointKinSensor>(name);
}

ElementPtr<const actuator::IHaptic>
FrameBackedIWear::getHapticActuator(const actuator::ActuatorName) const
{
    return nullptr;
}

ElementPtr<const actuator::IMotor>
FrameBackedIWear::getMotorActuator(const actuator::ActuatorName) const
{
    return nullptr;
}

ElementPtr<const actuator::IHeater>
FrameBackedIWear::getHeaterActuator(const actuator::ActuatorName) const
{
    return nullptr;
}

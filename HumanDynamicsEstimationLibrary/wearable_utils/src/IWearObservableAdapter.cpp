// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#include <hde/wearable_utils/IWearObservableAdapter.h>
#include <hde/wearable_utils/WearableFrameConsumer.h>

#include <mutex>
#include <thread>

using namespace wearable;

namespace {
    // Sensor pointers with the same list names of SensorLists, to be used with forEachSensorList
    struct SensorPointers
    {
        VectorOfSensorPtr<const sensor::IAccelerometer> accelerometers;
        VectorOfSensorPtr<const sensor::IEmgSensor> emgSensors;
        VectorOfSensorPtr<const sensor::IForce3DSensor> force3DSensors;
        VectorOfSensorPtr<const sensor::IForceTorque6DSensor> forceTorque6DSensors;
        VectorOfSensorPtr<const sensor::IFreeBodyAccelerationSensor> freeBodyAccelerationSensors;
        VectorOfSensorPtr<const sensor::IGyroscope> gyroscopes;
        VectorOfSensorPtr<const sensor::IMagnetometer> magnetometers;
        VectorOfSensorPtr<const sensor::IOrientationSensor> orientationSensors;
        VectorOfSensorPtr<const sensor::IPoseSensor> poseSensors;
        VectorOfSensorPtr<const sensor::IPositionSensor> positionSensors;
        VectorOfSensorPtr<const sensor::ISkinSensor> skinSensors;
        VectorOfSensorPtr<const sensor::ITemperatureSensor> temperatureSensors;
        VectorOfSensorPtr<const sensor::ITorque3DSensor> torque3DSensors;
        VectorOfSensorPtr<const sensor::IVirtualLinkKinSensor> virtualLinkKinSensors;
        VectorOfSensorPtr<const sensor::IVirtualJointKinSensor> virtualJointKinSensors;
        VectorOfSensorPtr<const sensor::IVirtualSphericalJointKinSensor>
            virtualSphericalJointKinSensors;
    };

    SensorPointers getSensorPointers(const IWear& iWear)
    {
        SensorPointers s;
        s.accelerometers = iWear.getAccelerometers();
        s.emgSensors = iWear.getEmgSensors();
        s.force3DSensors = iWear.getForce3DSensors();
        s.forceTorque6DSensors = iWear.getForceTorque6DSensors();
        s.freeBodyAccelerationSensors = iWear.getFreeBodyAccelerationSensors();
        s.gyroscopes = iWear.getGyroscopes();
        s.magnetometers = iWear.getMagnetometers();
        s.orientationSensors = iWear.getOrientationSensors();
        s.poseSensors = iWear.getPoseSensors();
        s.positionSensors = iWear.getPositionSensors();
        s.skinSensors = iWear.getSkinSensors();
        s.temperatureSensors = iWear.getTemperatureSensors();
        s.torque3DSensors = iWear.getTorque3DSensors();
        s.virtualLinkKinSensors = iWear.getVirtualLinkKinSensors();
        s.virtualJointKinSensors = iWear.getVirtualJointKinSensors();
        s.virtualSphericalJointKinSensors = iWear.getVirtualSphericalJointKinSensors();
        return s;
    }

    bool read(const sensor::IAccelerometer& s, Vector3& v)
    {
        return s.getLinearAcceleration(v);
    }
    bool read(const sensor::IEmgSensor& s, EmgValue& v)
    {
        return s.getEmgSignal(v.value) && s.getNormalizationValue(v.normalization);
    }
    bool read(const sensor::IForce3DSensor& s, Vector3& v)
    {
        return s.getForce3D(v);
    }
    bool read(const sensor::IForceTorque6DSensor& s, ForceTorque6DValue& v)
    {
        return s.getForceTorque6D(v.force, v.torque);
    }
    bool read(const sensor::IFreeBodyAccelerationSensor& s, Vector3& v)
    {
        return s.getFreeBodyAcceleration(v);
    }
    bool read(const sensor::IGyroscope& s, Vector3& v)
    {
        return s.getAngularRate(v);
    }
    bool read(const sensor::IMagnetometer& s, Vector3& v)
    {
        return s.getMagneticField(v);
    }
    bool read(const sensor::IOrientationSensor& s, Quaternion& v)
    {
        return s.getOrientationAsQuaternion(v);
    }
    bool read(const sensor::IPoseSensor& s, PoseValue& v)
    {
        return s.getPose(v.orientation, v.position);
    }
    bool read(const sensor::IPositionSensor& s, Vector3& v)
    {
        return s.getPosition(v);
    }
    bool read(const sensor::ISkinSensor& s, std::vector<double>& v)
    {
        return s.getPressure(v);
    }
    bool read(const sensor::ITemperatureSensor& s, double& v)
    {
        return s.getTemperature(v);
    }
    bool read(const sensor::ITorque3DSensor& s, Vector3& v)
    {
        return s.getTorque3D(v);
    }
    bool read(const sensor::IVirtualLinkKinSensor& s, VirtualLinkKinValue& v)
    {
        return s.getLinkPose(v.position, v.orientation)
               && s.getLinkVelocity(v.linearVelocity, v.angularVelocity)
               && s.getLinkAcceleration(v.linearAcceleration, v.angularAcceleration);
    }
    bool read(const sensor::IVirtualJointKinSensor& s, VirtualJointKinValue& v)
    {
        return s.getJointPosition(v.position) && s.getJointVelocity(v.velocity)
               && s.getJointAcceleration(v.acceleration);
    }
    bool read(const sensor::IVirtualSphericalJointKinSensor& s, VirtualSphericalJointKinValue& v)
    {
        return s.getJointAnglesAsRPY(v.angleAsRPY) && s.getJointVelocities(v.velocity)
               && s.getJointAccelerations(v.acceleration);
    }
} // namespace

class IWearObservableAdapter::Impl
{
public:
    Impl(const IWear& iWear, std::function<double()> clock, hde::event_utils::DeliveryConfig config)
        : iWear(iWear)
        , clock(std::move(clock))
        , dispatcher(config)
    {}

    void poll()
    {
        if (!started || stopped || !dispatcher.hasObservers()) {
            return;
        }

        const TimeStamp deviceTimestamp = iWear.getTimeStamp();
        if (deviceTimestamp.sequenceNumber != 0
            && deviceTimestamp.sequenceNumber == lastDeviceSequenceNumber) {
            return;
        }
        lastDeviceSequenceNumber = deviceTimestamp.sequenceNumber;

        TimeStamp sampleTimestamp;
        sampleTimestamp.time = deviceTimestamp.time > 0 ? deviceTimestamp.time : clock();
        sampleTimestamp.sequenceNumber = deviceTimestamp.sequenceNumber != 0
                                             ? deviceTimestamp.sequenceNumber
                                             : ++localSequenceNumber;

        forEachSensorList(sensors, frame, [&](sensor::SensorType, const auto& in, auto& samples) {
            for (std::size_t i = 0; i < in.size(); ++i) {
                auto& sample = samples[i];
                sample.status = in[i]->getSensorStatus();
                if (read(*in[i], sample.value)) {
                    sample.timestamp = sampleTimestamp;
                }
            }
        });
        frame.timestamp = {clock(), ++frameSequenceNumber};
        dispatcher.dispatch(frame);
    }

    const IWear& iWear;
    const std::function<double()> clock;

    SensorPointers sensors;
    WearableMetadata metadata;
    WearableFrame frame;
    WearableFrameDispatcher dispatcher;

    std::size_t lastDeviceSequenceNumber = 0;
    std::size_t localSequenceNumber = 0;
    std::size_t frameSequenceNumber = 0;

    // Serializes update() and stop()
    std::mutex mutex;
    bool started = false;
    bool stopped = false;
};

IWearObservableAdapter::IWearObservableAdapter(const IWear& iWear,
                                               std::function<double()> clock,
                                               hde::event_utils::DeliveryConfig config)
    : m_pImpl(std::make_unique<Impl>(iWear, std::move(clock), config))
{}

IWearObservableAdapter::~IWearObservableAdapter()
{
    stop();
}

IWearObservableAdapter::StartResult
IWearObservableAdapter::start(std::chrono::duration<double> timeout)
{
    {
        std::lock_guard<std::mutex> lock(m_pImpl->mutex);
        if (m_pImpl->started) {
            return StartResult::AlreadyStarted;
        }
    }

    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (m_pImpl->iWear.getStatus() == WearStatus::WaitingForFirstRead) {
        if (std::chrono::steady_clock::now() > deadline) {
            return StartResult::Timeout;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    m_pImpl->sensors = getSensorPointers(m_pImpl->iWear);
    bool hasSensors = false;
    forEachSensorList(
        m_pImpl->sensors, m_pImpl->metadata, [&](sensor::SensorType, const auto& in, auto& infos) {
            for (const auto& s : in) {
                infos.push_back({s->getSensorName()});
            }
            hasSensors = hasSensors || !in.empty();
        });
    if (!hasSensors) {
        return StartResult::NoSensors;
    }
    std::lock_guard<std::mutex> lock(m_pImpl->mutex);
    m_pImpl->frame = makeFrame(m_pImpl->metadata);
    m_pImpl->started = true;
    return StartResult::Started;
}

void IWearObservableAdapter::update()
{
    std::lock_guard<std::mutex> lock(m_pImpl->mutex);
    m_pImpl->poll();
}

void IWearObservableAdapter::stop()
{
    {
        std::lock_guard<std::mutex> lock(m_pImpl->mutex);
        m_pImpl->stopped = true;
    }
    m_pImpl->dispatcher.stop();
}

const WearableMetadata& IWearObservableAdapter::getWearableMetadata() const
{
    return m_pImpl->metadata;
}

RegistrationResult IWearObservableAdapter::registerWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.registerObserver(observer);
}

RegistrationResult IWearObservableAdapter::unregisterWearObserver(IWearObserver& observer)
{
    return m_pImpl->dispatcher.unregisterObserver(observer);
}

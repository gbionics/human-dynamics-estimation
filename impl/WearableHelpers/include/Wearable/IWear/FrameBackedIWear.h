// SPDX-FileCopyrightText: Fondazione Istituto Italiano di Tecnologia (IIT)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef WEARABLE_FRAMEBACKEDIWEAR_H
#define WEARABLE_FRAMEBACKEDIWEAR_H

#include <Wearable/IWear/IWear.h>
#include <Wearable/IWear/WearableFrame.h>

#include <memory>

namespace wearable {
    class FrameBackedIWear;
} // namespace wearable

/**
 * @brief IWear implementation whose sensors are updated from wearable frames.
 *
 * Meant as a base class of the devices that produce or receive frames and also expose the classic
 * IWear interface. The sensors are created by configureFrameBackedIWear() and updated by
 * updateFrameBackedIWear(), under a single lock.
 */
class wearable::FrameBackedIWear : public wearable::IWear
{
public:
    FrameBackedIWear();
    ~FrameBackedIWear() override;

    // IWear
    WearableName getWearableName() const override;
    WearStatus getStatus() const override;
    TimeStamp getTimeStamp() const override;

    SensorPtr<const sensor::ISensor> getSensor(const sensor::SensorName name) const override;
    VectorOfSensorPtr<const sensor::ISensor>
    getSensors(const sensor::SensorType type) const override;

    ElementPtr<const actuator::IActuator>
    getActuator(const actuator::ActuatorName name) const override;
    VectorOfElementPtr<const actuator::IActuator>
    getActuators(const actuator::ActuatorType type) const override;

    SensorPtr<const sensor::IAccelerometer>
    getAccelerometer(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IEmgSensor> getEmgSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IForce3DSensor>
    getForce3DSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IForceTorque6DSensor>
    getForceTorque6DSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IFreeBodyAccelerationSensor>
    getFreeBodyAccelerationSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IGyroscope> getGyroscope(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IMagnetometer>
    getMagnetometer(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IOrientationSensor>
    getOrientationSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IPoseSensor>
    getPoseSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IPositionSensor>
    getPositionSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::ISkinSensor>
    getSkinSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::ITemperatureSensor>
    getTemperatureSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::ITorque3DSensor>
    getTorque3DSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IVirtualLinkKinSensor>
    getVirtualLinkKinSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IVirtualJointKinSensor>
    getVirtualJointKinSensor(const sensor::SensorName name) const override;
    SensorPtr<const sensor::IVirtualSphericalJointKinSensor>
    getVirtualSphericalJointKinSensor(const sensor::SensorName name) const override;

    ElementPtr<const actuator::IHaptic>
    getHapticActuator(const actuator::ActuatorName name) const override;
    ElementPtr<const actuator::IMotor>
    getMotorActuator(const actuator::ActuatorName name) const override;
    ElementPtr<const actuator::IHeater>
    getHeaterActuator(const actuator::ActuatorName name) const override;

protected:
    /**
     * @brief Create the sensors. Must be called once, before any concurrent access.
     * @param wearableName The name returned by getWearableName().
     * @param metadata The sensors of the frames.
     */
    void configureFrameBackedIWear(const WearableName& wearableName,
                                   const WearableMetadata& metadata);

    /**
     * @brief Update the sensors from a frame with the configured metadata.
     */
    void updateFrameBackedIWear(const WearableFrame& frame);

private:
    class Impl;
    std::unique_ptr<Impl> m_pImpl;
};

#endif // WEARABLE_FRAMEBACKEDIWEAR_H

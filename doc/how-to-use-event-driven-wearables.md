# How to use event-driven wearable data

Besides the polling `IWear` interface, wearable devices can publish their data as **frames**: a
consistent snapshot of all their sensors, delivered to registered observers as soon as it is
produced. Each sensor sample carries its status and its own timestamp and sequence number, so
consumers can tell valid, stale and missing data apart.

```
producer (IWearObservable) ──▶ iwear_wrapper ══▶ iwear_observer_nwc_yarp ──▶ consumers
                                                                │
local devices ──▶ iwear_observer_remapper ◀─────────────────────┘
```

| Device | Role |
|---|---|
| `fake_iwear` | Synthetic data with configurable sensors and rates, for tests |
| `iframetransform_to_iwear_observable` | Frame transforms as observable pose sensors |
| `iwear_wrapper` | Publishes the frames of an observable device (`inputMode` `auto`, the default, or `observer`); otherwise polls `IWear` as before |
| `iwear_observer_nwc_yarp` | Receives the frames of one server |
| `iwear_observer_remapper` | Merges several devices (observable or classic `IWear`), also exposes `IWear` |
| `iwear_logger_observer` | Logs every sample once, with its timestamp and sequence number |

The parameters of each device are documented in its header.

### Try it

With a [`yarpserver`](https://www.yarp.it/yarpserver.html) running:
```
yarprobotinterface --config FakeIWear_wrapper.xml
wearable-monitor --dataPort /FakeIWear/frames:o
```
The parameters of the example files can be overridden from the command line, e.g.
`yarprobotinterface --config FakeIWear_wrapper.xml --dataPortName /MyFake/frames:o`.

`wearable-monitor` prints, once per second and per sensor type, the received frames, the updates,
the sequence gaps and the sensors that are not `Ok`. `IWear_observer_nwc_logger.xml` logs the same
data. An example of merging it with a second, local producer with `iwear_observer_remapper` is
in [`devices/IWearObserverRemapper/conf`](../devices/IWearObserverRemapper/conf/iwear_observer_remapper_example.xml).

### Consume frames in C++

Link `HumanDynamicsEstimation::wearable_utils`, then resolve the sensors once from the metadata and
read them by index:
```cpp
wearable::WearableFrameAccessor accessor;
accessor.build(observable.getWearableMetadata());
auto pelvis = accessor.handle(&wearable::WearableFrame::virtualLinkKinSensors, "Fake::vLink::Pelvis");

wearable::WearableFrameConsumer consumer([&](const wearable::WearableFrame& frame) {
    const auto& sample = (*pelvis)(frame);
    if (sample.status == wearable::sensor::SensorStatus::Ok) { /* sample.value, sample.timestamp */ }
});
consumer.start(observable);
```

OpenKNX - SensorDevices
===

This project is used by other OpenKNX modules. It provides non-blocking sensor access for various sensors.

Currently used by

* [OpenKNX - LogicModule](https://github.com/OpenKNX/OAM-LogicModule)
* [OpenKNX - OneWireModule](https://github.com/OpenKNX/OAM-OneWireModule)
* [OpenKNX - SensorModule](https://github.com/OpenKNX/OAM-SensorModule)

Any further documentation can be found there.

For SCD40/SCD41 sensors, the configured temperature adjustment is applied in
software to the sensor's temperature output. Relative humidity is adjusted
accordingly; the sensor's stored temperature offset is not modified.

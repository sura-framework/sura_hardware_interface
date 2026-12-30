# sura_hardware_interface

`ros2_control` hardware plugins of the SURA robots. They connect the controllers with the
thrusters, the lights and the sensors, both in the real robot and in the Stonefish simulator.

| Plugin | Description |
| --- | --- |
| `ThrustersSystem` | Receives a force in newtons per thruster and converts it. |
| `SensorsSystem` | Reads the sensors, each one with its own interface. |
| `ActuatorsSystem` | Lights and other actuators. |

The parameter `environment` of each plugin selects `real` or `sim`.

## Thrusters

The force of each `<joint>/effort` command is converted with the table of the `lookup_csv`
parameter, stored in `config/`:

- `real`: PWM signal, through the Blue Robotics Navigator. Only available when it is built on a
  Raspberry Pi.
- `sim`: value published in `stonefish_topic`.

| Hardware parameter | Default | Description |
| --- | --- | --- |
| `thruster_lpf_alpha` | `1.0` | Low-pass filter. `1.0` disables it. |
| `thruster_pwm_ramp_rate_us_per_s` | `0.0` | Maximum change of the PWM signal. `0.0` disables it. |
| `thruster_pwm_min_us`, `thruster_pwm_max_us` | `1100`, `1900` | Limits of the PWM signal. |
| `pwm_frequency_hz` | `50` | Frequency of the PWM signal, from 50 to 400. Shared with the lights. |

If a command is not a valid number, the thruster goes to neutral and a warning is shown.

The PWM signals of the thrusters and the lights are written from their own thread, and only when
they change, so the control loop never waits for the I2C bus. If the control loop stops for more
than 0.5 s, the thrusters go to neutral.

Before raising `pwm_frequency_hz`, check on the bench that the speed controllers and the lights
accept it.

## Sensors

Each sensor of the URDF chooses its driver with the parameter `interface`:

| Interface | Sensor |
| --- | --- |
| `ImuInterface`, `MagnetometerInterface` | IMU and magnetometer of the Navigator |
| `PressureInterface` | Blue Robotics pressure sensor (MS5837) |
| `LeakInterface`, `BatteryInterface` | Leak and battery of the Navigator |
| `GpsInterface`, `HolybroInterface` | Serial GPS and Holybro H-RTK |
| `DvlInterface` | DVL-75 |
| `DvlA50Interface` | Water Linked DVL A50 |
| `AltimeterBlueboatInterface` | Ping1D altimeter |
| `MultibeamInterface` | Multibeam sonar |

With `read_rate_hz`, the sensor is read in its own thread and the control loop never waits for it.

In simulation, each sensor reads the topic of its `stonefish_topic` parameter. Two exceptions:

- `HolybroInterface` uses `stonefish_gps_topic`, or `stonefish_topic` if it is not defined.
- `BatteryInterface` without `stonefish_topic` reports a charged battery (16 V), because Stonefish
  does not simulate it.

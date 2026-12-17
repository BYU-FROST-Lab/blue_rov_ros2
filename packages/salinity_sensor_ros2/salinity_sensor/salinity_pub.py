#!/usr/bin/python3
import time
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Temperature
from salinity_sensor_msgs.msg import WaterQuality
from salinity_sensor import AtlasI2C


class SalinityPublisher(Node):
    def __init__(self):
        super().__init__('salinity_pub')

        self.declare_parameter('sensor_type', 0)
        self.sensor_type = self.get_parameter('sensor_type').get_parameter_value().integer_value

        self.declare_parameter('i2c_bus', 1)
        self.i2c_bus = self.get_parameter('i2c_bus').get_parameter_value().integer_value

        self.declare_parameter('i2c_address', 0x64)
        self.i2c_address = self.get_parameter('i2c_address').get_parameter_value().integer_value

        self.declare_parameter('frame_id', 'salinity_link')
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value

        self.declare_parameter('temperature_topic', 'temperature/data')
        self.temperature_topic = self.get_parameter('temperature_topic').get_parameter_value().string_value
        self.declare_parameter('temperature_timeout', 5.0)
        self.temperature_timeout = self.get_parameter('temperature_timeout').get_parameter_value().double_value
        self.temperature_timeout = max(self.temperature_timeout, 0.1)

        # Oversampling rate. Lower = faster conversion + shorter I2C exposure window.
        # OSR_1024 (=2) is a good balance; downstream handles variance.
        # Valid range 0 (OSR_256) .. 5 (OSR_8192).
        # self.declare_parameter('oversampling', ms5837.OSR_1024)
        # osr = self.get_parameter('oversampling').get_parameter_value().integer_value
        # self.oversampling = max(min(osr, ms5837.OSR_8192), ms5837.OSR_256)

        # Max attempts per re-init burst before giving up (node stays alive, stops publishing).
        self.declare_parameter('init_max_attempts', 5)
        self.init_max_attempts = self.get_parameter('init_max_attempts').get_parameter_value().integer_value

        # How many consecutive identical readings before we treat the sensor as frozen.
        # self.declare_parameter('frozen_threshold', 5)
        # self.frozen_threshold = self.get_parameter('frozen_threshold').get_parameter_value().integer_value

        # self.pressure_publisher_ = self.create_publisher(FluidPressure, 'pressure/data', 10)
        # self.temperature_publisher_ = self.create_publisher(Temperature, 'temperature/data', 10)

        self.salinity_publisher_ = self.create_publisher(WaterQuality, 'salinity/data', 10)


        self._last_conductivity = None
        self._last_tds_ppm = None
        self._last_salinity_psu = None
        self._last_specific_gravity = None
        self._temperature_c = None
        self._temperature_received_at = None
        self._applied_temperature_c = None
        self.temperature_subscriber = self.create_subscription(
            Temperature, self.temperature_topic, self._temperature_callback, 10)
        # self._identical_count = 0
        self.sensor = None
        self._sensor_ok = False

        self._sensor_ok = self._init_sensor()

        self.declare_parameter('publish_frequency', 1.0)
        freq = self.get_parameter('publish_frequency').get_parameter_value().double_value
        freq = max(min(freq, 1.0), 0.1)  # EZO-EC reading cycle supports up to 1 Hz
        period = 1.0 / freq
        self.get_logger().info(f"Publishing salinity at {1/period:.2f} Hz")

        self.timer = self.create_timer(period, self.timer_callback)

    def _temperature_callback(self, msg):
        temp_c = msg.temperature
        if math.isfinite(temp_c):
            self._temperature_c = temp_c
            self._temperature_received_at = time.monotonic()

    def _close_bus(self):
        """Close the Atlas driver's I2C file handles, if open."""
        if self.sensor is not None:
            try:
                self.sensor.close()
            except Exception:
                pass
            self.sensor = None

    def _init_sensor(self):
        """(Re)initialize the sensor with a bounded number of attempts.

        Returns True on success, False if all attempts exhausted. Does NOT
        recurse and does NOT loop forever — on total failure the node stays
        alive but flags itself not-ok so the timer keeps retrying gently.
        """
        # Always release any prior handle before grabbing a new one.
        self._close_bus()

        for attempt in range(1, self.init_max_attempts + 1):
            try:
                self.sensor = AtlasI2C.AtlasI2C(
                    address=self.i2c_address, bus=self.i2c_bus,
                    moduletype="EZO-EC", name="Salinity")
                # Recent EZO-EC firmware may default to outputting only EC.
                # Enable all fields consumed by WaterQuality; these settings
                # are stored by the EZO circuit.
                for output in ("EC", "TDS", "S", "SG"):
                    self.sensor.query(f"O,{output},1")
                # EZO-EC defaults to 25 C; explicitly establish that baseline.
                self.sensor.query("T,25")
                self._applied_temperature_c = 25.0
                self.get_logger().info(
                    f"Atlas EZO-EC opened on I2C bus {self.i2c_bus} at 0x{self.i2c_address:02x}")
                self._last_conductivity = None
                self._last_tds_ppm = None
                self._last_salinity_psu = None
                self._last_specific_gravity = None
                return True
            except OSError as e:
                self._close_bus()
                self.get_logger().warn(
                    f"I2C init error: {e} (attempt {attempt}/{self.init_max_attempts})")

            time.sleep(1.0)

        self.get_logger().error(
            f"Sensor init failed after {self.init_max_attempts} attempts; "
            "will keep retrying on the timer.")
        return False

    def timer_callback(self):
        # If we're not in a good state, attempt a bounded re-init and bail
        # for this cycle. This keeps retries on the timer rather than blocking
        # forever in a recursive init.
        if not self._sensor_ok:
            self._sensor_ok = self._init_sensor()
            return

        try:
            temperature_is_fresh = (
                self._temperature_received_at is not None
                and time.monotonic() - self._temperature_received_at <= self.temperature_timeout
            )
            target_temperature_c = self._temperature_c if temperature_is_fresh else 25.0
            # Temperature compensation is processed by the EZO in 300 ms.
            # Avoid adding that delay unless the target changed by >= 0.1 C.
            if (self._applied_temperature_c is None or
                    abs(target_temperature_c - self._applied_temperature_c) >= 0.1):
                self.sensor.query(f"T,{target_temperature_c:.2f}")
                self._applied_temperature_c = target_temperature_c

            response = self.sensor.query("R")
            # AtlasI2C.read() prefixes successful responses with device info.
            # The EZO-EC measurement payload contains EC,TDS,salinity,SG.
            payload = response.rsplit(":", 1)[-1].strip(" \t\r\n\x00")
            values = [float(value.strip()) for value in payload.split(",")]
            if len(values) != 4:
                raise ValueError(f"Expected four EZO-EC values, got: {response!r}")

            (self._last_conductivity, self._last_tds_ppm,
             self._last_salinity_psu, self._last_specific_gravity) = values

            msg = WaterQuality()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.conductivity_us_cm = self._last_conductivity
            msg.tds_ppm = self._last_tds_ppm
            msg.salinity_psu = self._last_salinity_psu
            msg.specific_gravity = self._last_specific_gravity
            self.salinity_publisher_.publish(msg)



        except OSError as e:
            self.get_logger().warn(f"I2C read error: {e}; resetting sensor")
            self._sensor_ok = self._init_sensor()
        except (ValueError, TypeError) as e:
            self.get_logger().warn(f"Invalid EZO-EC response: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = SalinityPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # ROS context may already be shutting down when Ctrl+C is handled;
        # avoid sending a final log through the ROS logger in that state.
        print('Keyboard interrupt, shutting down.')
    finally:
        node._close_bus()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()

import time
import math
from pyfirmata2 import Arduino, util

CONFIG_TUPLE = ("a:0:i", "d:3:p", "d:5:p")
CONFIG_DICT = {"sensor": CONFIG_TUPLE[0], "led1": CONFIG_TUPLE[1], "led2": CONFIG_TUPLE[2]}
VALID_MODES = ["auto", "manual", "calibration", "diagnostic", "idle", "test", "maintenance", "safe"]
SUPPORTED_DATA_TYPES = [int, float, str, bool, list, tuple, dict, bytes]


class HardwareError(Exception):
    def __init__(self, message="Hardware communication failure"):
        super().__init__(message)


class SensorReadError(HardwareError):
    def __init__(self, message="Failed to read sensor value"):
        super().__init__(message)


class LEDWriteError(HardwareError):
    def __init__(self, message="Failed to write LED brightness"):
        super().__init__(message)


class ConfigError(Exception):
    def __init__(self, message="Configuration error detected"):
        super().__init__(message)


class DataValidationError(Exception):
    def __init__(self, message="Data validation failed"):
        super().__init__(message)


class BaseEntity:
    def __init__(self, entity_id=0, name="Base"):
        self.entity_id = int(entity_id)
        self.name = str(name)
        self.is_active = bool(True)
        self.attributes = {}

    def set_attribute(self, key, value):
        if not isinstance(key, str):
            raise DataValidationError("Key must be string")
        self.attributes[key] = value

    def get_attribute(self, key):
        return self.attributes.get(key, None)

    def serialize(self):
        return {
            "id": self.entity_id,
            "name": self.name,
            "active": self.is_active,
            "attrs": self.attributes
        }


class SensorRecord(BaseEntity):
    def __init__(self, entity_id, name, raw_value, timestamp):
        super().__init__(entity_id, name)
        self.raw_value = float(raw_value)
        self.timestamp = float(timestamp)
        self.tags_list = []
        self.metadata_tuple = ()

    def add_tag(self, tag):
        if tag not in self.tags_list:
            self.tags_list.append(str(tag))
            self.metadata_tuple = tuple(self.tags_list)

    def remove_tag(self, tag):
        if tag in self.tags_list:
            self.tags_list.remove(str(tag))
            self.metadata_tuple = tuple(self.tags_list)


class StatisticsAnalyzer:
    def __init__(self):
        self.cache_dict = {}

    def calculate_median(self, data_list):
        if not data_list:
            return 0.0
        sorted_list = sorted(data_list)
        n = len(sorted_list)
        mid = n // 2
        if n % 2 == 0:
            return (sorted_list[mid - 1] + sorted_list[mid]) / 2.0
        else:
            return sorted_list[mid]

    def calculate_std_dev(self, data_list, mean_val):
        if not data_list:
            return 0.0
        n = len(data_list)
        if n <= 1:
            return 0.0
        variance = sum((x - mean_val) ** 2 for x in data_list) / (n - 1)
        return math.sqrt(variance)

    def calculate_percentile(self, data_list, percentile):
        if not data_list:
            return 0.0
        sorted_list = sorted(data_list)
        k = (len(sorted_list) - 1) * (percentile / 100.0)
        f = math.floor(k)
        c = math.ceil(k)
        if f == c:
            return sorted_list[int(k)]
        d0 = sorted_list[int(f)] * (c - k)
        d1 = sorted_list[int(c)] * (k - f)
        return d0 + d1


class SensorDataProcessor:
    def __init__(self, raw_data_list=None):
        if raw_data_list is None:
            self.raw_data_list = []
        else:
            self.raw_data_list = raw_data_list
        self.history_tuple = ()
        self.metrics_dict = {"min": 0.0, "max": 1.0, "avg": 0.5, "count": 0, "variance": 0.0, "median": 0.5,
                             "std_dev": 0.0}
        self.byte_buffer = b""
        self.analyzer = StatisticsAnalyzer()

    def append_reading(self, val):
        if not isinstance(val, (int, float)):
            raise TypeError("Value must be numeric")
        val_float = float(val)
        self.raw_data_list.append(val_float)
        self.history_tuple = tuple(self.raw_data_list)
        self.update_metrics()
        self.update_byte_buffer(val_float)

    def update_byte_buffer(self, val):
        int_val = int(val * 255) & 0xFF
        self.byte_buffer += bytes([int_val])
        if len(self.byte_buffer) > 200:
            self.byte_buffer = self.byte_buffer[-200:]

    def update_metrics(self):
        if not self.raw_data_list:
            return
        n = len(self.raw_data_list)
        min_v = min(self.raw_data_list)
        max_v = max(self.raw_data_list)
        avg_v = sum(self.raw_data_list) / n
        variance_v = sum((x - avg_v) ** 2 for x in self.raw_data_list) / n if n > 0 else 0.0
        median_v = self.analyzer.calculate_median(self.raw_data_list)
        std_dev_v = self.analyzer.calculate_std_dev(self.raw_data_list, avg_v)

        self.metrics_dict["min"] = min_v
        self.metrics_dict["max"] = max_v
        self.metrics_dict["avg"] = avg_v
        self.metrics_dict["count"] = n
        self.metrics_dict["variance"] = variance_v
        self.metrics_dict["median"] = median_v
        self.metrics_dict["std_dev"] = std_dev_v

    def get_summary(self):
        return {
            "metrics": self.metrics_dict,
            "latest": self.history_tuple[-1] if self.history_tuple else None,
            "total_samples": len(self.history_tuple),
            "buffer_length": len(self.byte_buffer)
        }

    def clear_data(self):
        self.raw_data_list.clear()
        self.history_tuple = ()
        self.metrics_dict = {"min": 0.0, "max": 1.0, "avg": 0.5, "count": 0, "variance": 0.0, "median": 0.5,
                             "std_dev": 0.0}
        self.byte_buffer = b""


class LEDBrightnessCalculator:
    def __init__(self, base_multiplier=1.0, offset=0.0):
        self.base_multiplier = float(base_multiplier)
        self.offset = float(offset)
        self.calibration_table = {0: 0.0, 1: 0.2, 2: 0.4, 3: 0.6, 4: 0.8, 5: 1.0}
        self.mode_factors = {"auto": 1.0, "manual": 0.8, "calibration": 0.5, "diagnostic": 0.3}

    def compute(self, sensor_val, mode="auto"):
        if sensor_val is None:
            return 0.0
        factor = self.mode_factors.get(mode, 1.0)
        val = (1.0 - float(sensor_val)) * self.base_multiplier * factor + self.offset
        return max(0.0, min(1.0, val))

    def get_calibrated_value(self, index):
        if not isinstance(index, int):
            raise TypeError("Index must be integer")
        return self.calibration_table.get(index, 0.5)

    def set_calibration(self, index, value):
        if not isinstance(index, int) or not isinstance(value, (int, float)):
            raise TypeError("Invalid types for calibration")
        self.calibration_table[index] = float(value)


class ConfigManager:
    def __init__(self):
        self.settings = CONFIG_DICT.copy()
        self.allowed_modes_tuple = tuple(VALID_MODES)
        self.config_history = []

    def update_setting(self, key, value):
        if key not in self.settings:
            raise ConfigError(f"Invalid config key: {key}")
        self.settings[key] = value
        self.config_history.append((time.time(), key, value))

    def get_setting(self, key):
        return self.settings.get(key, None)

    def validate_mode(self, mode_str):
        if mode_str not in self.allowed_modes_tuple:
            return False
        return True


class SystemState:
    def __init__(self):
        self.running = True
        self.mode = "auto"
        self.error_count = 0
        self.active_bytes = b"\x01\x02\x03\x04\x05\x06\x07\x08"
        self.metadata = {"version": 1.0, "status": "active", "boot_time": time.time()}
        self.state_history_list = []
        self.config_tuple = ("default", "stable", "v1")
        self.config_manager = ConfigManager()

    def toggle_mode(self):
        if self.mode == "auto":
            self.mode = "manual"
        elif self.mode == "manual":
            self.mode = "calibration"
        elif self.mode == "calibration":
            self.mode = "diagnostic"
        else:
            self.mode = "auto"
        if not self.config_manager.validate_mode(self.mode):
            self.mode = "auto"
        self.state_history_list.append((time.time(), self.mode))

    def set_error_flag(self):
        self.error_count += 1
        if self.error_count > 15:
            self.running = False

    def reset_errors(self):
        self.error_count = 0


class DataExporter:
    def __init__(self, export_format="json"):
        self.export_format = str(export_format)
        self.export_count = int(0)

    def format_data(self, data_dict):
        if not isinstance(data_dict, dict):
            raise TypeError("Data must be a dictionary")
        self.export_count += 1
        formatted_str = ""
        for k, v in data_dict.items():
            formatted_str += f"{k}:{v},"
        return formatted_str.strip(",")

    def export_to_list(self, data_dict):
        result_list = []
        for key, val in data_dict.items():
            result_list.append((key, val))
        return result_list


class DiagnosticTool:
    def __init__(self):
        self.diagnostic_log = []
        self.status_dict = {"cpu": "ok", "memory": "ok", "sensor": "unknown", "leds": "unknown"}

    def run_diagnostics(self, sensor_ok, leds_ok):
        self.status_dict["sensor"] = "ok" if sensor_ok else "error"
        self.status_dict["leds"] = "ok" if leds_ok else "error"
        timestamp = time.time()
        self.diagnostic_log.append((timestamp, self.status_dict.copy()))
        return all(v == "ok" for v in self.status_dict.values())

    def get_latest_status(self):
        if not self.diagnostic_log:
            return self.status_dict
        return self.diagnostic_log[-1][1]


class ReportGenerator:
    def __init__(self, title="System Report"):
        self.title = str(title)
        self.generation_timestamp = time.time()
        self.metrics_snapshot = {}

    def capture_snapshot(self, metrics_dict):
        if not isinstance(metrics_dict, dict):
            raise TypeError("Metrics must be dictionary")
        self.metrics_snapshot = metrics_dict.copy()

    def generate_text_report(self):
        report_lines = [
            f"Report: {self.title}",
            f"Timestamp: {self.generation_timestamp}",
            f"Metrics: {self.metrics_snapshot}"
        ]
        return "\n".join(report_lines)

    def get_summary_tuple(self):
        return (self.title, self.generation_timestamp, len(self.metrics_snapshot))


class ArduinoController:
    def __init__(self, port=Arduino.AUTODETECT):
        self.port = port
        self.board = None
        self.sensor = None
        self.led3 = None
        self.led5 = None
        self.iterator = None
        self.connected = False
        self.pins_tuple = (CONFIG_DICT["sensor"], CONFIG_DICT["led1"], CONFIG_DICT["led2"])

    def initialize_board(self):
        try:
            self.board = Arduino(self.port)
            self.iterator = util.Iterator(self.board)
            self.iterator.start()
            self.sensor = self.board.get_pin(self.pins_tuple[0])
            self.sensor.enable_reporting()
            self.led3 = self.board.get_pin(self.pins_tuple[1])
            self.led5 = self.board.get_pin(self.pins_tuple[2])
            time.sleep(1.0)
            self.connected = True
        except Exception as e:
            self.connected = False
            raise HardwareError(f"Failed to initialize board: {e}")

    def read_sensor(self):
        if not self.connected or not self.sensor:
            raise SensorReadError("Sensor not connected")
        val = self.sensor.value
        return val

    def write_leds(self, brightness):
        if not self.connected or not self.led3 or not self.led5:
            raise LEDWriteError("LEDs not connected")
        float_val = float(brightness)
        self.led3.write(float_val)
        self.led5.write(float_val)

    def test_connection(self):
        try:
            val = self.read_sensor()
            self.write_leds(0.0)
            return True
        except Exception:
            return False

    def shutdown(self):
        if self.connected and self.board:
            try:
                self.board.exit()
            except Exception:
                pass
            self.connected = False


class ApplicationOrchestrator:
    def __init__(self):
        self.controller = ArduinoController()
        self.processor = SensorDataProcessor()
        self.calculator = LEDBrightnessCalculator()
        self.state = SystemState()
        self.exporter = DataExporter()
        self.diagnostic = DiagnosticTool()
        self.reporter = ReportGenerator()
        self.log_list = []
        self.cycle_counter = int(0)

    def setup(self):
        try:
            self.controller.initialize_board()
            sensor_ok = self.controller.sensor is not None
            leds_ok = (self.controller.led3 is not None) and (self.controller.led5 is not None)
            self.diagnostic.run_diagnostics(sensor_ok, leds_ok)
        except HardwareError as he:
            self.state.set_error_flag()
            raise he

    def process_control_loop_iteration(self):
        try:
            self.cycle_counter += 1
            val = self.controller.read_sensor()
            if val is not None:
                self.processor.append_reading(val)
                brightness = self.calculator.compute(val, mode=self.state.mode)
                self.controller.write_leds(brightness)
                summary = self.processor.get_summary()
                record = SensorRecord(self.cycle_counter, "reading", val, time.time())
                record.add_tag(self.state.mode)
                serialized = record.serialize()
                self.log_list.append((record.timestamp, val, brightness, serialized))

                if self.cycle_counter % 50 == 0:
                    self.state.toggle_mode()
                    self.reporter.capture_snapshot(summary["metrics"])

                print(
                    f"Cycle: {self.cycle_counter} | Mode: {self.state.mode} | "
                    f"Sensor Reading: {val:.2f} | LED Brightness: {brightness:.2f} | "
                    f"Summary Min: {summary['metrics']['min']:.2f} | "
                    f"Summary Max: {summary['metrics']['max']:.2f} | "
                    f"Average: {summary['metrics']['avg']:.2f} | "
                    f"Median: {summary['metrics']['median']:.2f} | "
                    f"StdDev: {summary['metrics']['std_dev']:.2f}"
                )
            time.sleep(0.1)
        except SensorReadError as sre:
            self.state.set_error_flag()
        except LEDWriteError as lwe:
            self.state.set_error_flag()
        except TypeError as te:
            self.state.set_error_flag()
        except Exception as e:
            self.state.set_error_flag()

    def execute(self):
        try:
            self.setup()
        except Exception as e:
            print(f"Initialization failed: {e}")
            return

        try:
            while self.state.running:
                self.process_control_loop_iteration()
                if self.cycle_counter >= 1000:
                    self.state.running = False
        except KeyboardInterrupt:
            pass
        finally:
            self.controller.shutdown()
            print("Clean shutdown.")


if __name__ == "__main__":
    app = ApplicationOrchestrator()
    app.execute()
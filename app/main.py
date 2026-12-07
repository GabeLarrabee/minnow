
import os
import time
import threading

from dotenv import load_dotenv

from fastapi import FastAPI, HTTPException
from adafruit_extended_bus import ExtendedI2C
from gpiozero import Servo, DigitalOutputDevice

import adafruit_ina219
import adafruit_tmp117
import adafruit_ahtx0


# ============================================================
# CONFIGURATION
# ============================================================

load_dotenv()

I2C_BUS = int(os.getenv("I2C_BUS", "10"))

SERVO_PWM_PIN = int(os.getenv("SERVO_PWM_PIN", "18"))
SERVO_POWER_PIN = int(os.getenv("SERVO_POWER_PIN", "23"))

SERVO_START_US = int(os.getenv("SERVO_START_US", "1100"))
SERVO_END_US = int(os.getenv("SERVO_END_US", "1900"))

SERVO_FREQUENCY = int(os.getenv("SERVO_FREQUENCY", "333"))

OVERCURRENT_LIMIT_MA = float(
    os.getenv("OVERCURRENT_LIMIT_MA", "0")
)

INA219_SHUNT_OHMS = float(
    os.getenv("INA219_SHUNT_OHMS", "0")
)

# Current sampling configuration
CURRENT_SAMPLE_INTERVAL = 0.05
OVERCURRENT_CONSECUTIVE_SAMPLES = 3

# Servo movement configuration
MOVEMENT_STEP_US = 20
MOVEMENT_STEP_DELAY = 0.02
POSITION_HOLD_TIME = 0.15

# Fixed number of complete back-and-forth brushes
CLEANING_BRUSHES = 3


# ============================================================
# EXCEPTIONS
# ============================================================

class OvercurrentError(Exception):
    pass


class StopRequested(Exception):
    pass


# ============================================================
# HARDWARE CONTROLLER
# ============================================================

class HardwareController:

    def __init__(self):

        self.i2c_lock = threading.RLock()
        self.state_lock = threading.Lock()

        self.stop_event = threading.Event()
        self.worker = None

        self.state = {
            "status": "initializing",
            "cleaning": False,
            "brush": 0,
            "current_ma": None,
            "fault": None
        }

        self.current_pulse = SERVO_START_US

        # ----------------------------------------------------
        # I2C
        # ----------------------------------------------------

        print("Initializing I2C bus", I2C_BUS)

        self.i2c = ExtendedI2C(I2C_BUS)

        # ----------------------------------------------------
        # INA219
        # ----------------------------------------------------

        self.ina219 = None

        try:
            self.ina219 = adafruit_ina219.INA219(
                self.i2c
            )

            if INA219_SHUNT_OHMS == 0.02:
                self.ina219.set_calibration_16V_5A()
                print("[OK] INA219 configured for R020")

            elif INA219_SHUNT_OHMS == 0.1:
                self.ina219.set_calibration_32V_2A()
                print("[OK] INA219 configured for R100")

            else:
                print(
                    "[WARNING] INA219 shunt resistance "
                    "not configured."
                )

        except Exception as e:
            print("[ERROR] INA219:", e)

        # ----------------------------------------------------
        # TMP117
        # ----------------------------------------------------

        self.tmp117 = None

        try:
            self.tmp117 = adafruit_tmp117.TMP117(
                self.i2c
            )
            print("[OK] TMP117 initialized")

        except Exception as e:
            print("[ERROR] TMP117:", e)

        # ----------------------------------------------------
        # AHT20
        # ----------------------------------------------------

        self.aht20 = None

        try:
            self.aht20 = adafruit_ahtx0.AHTx0(
                self.i2c
            )
            print("[OK] AHT20 initialized")

        except Exception as e:
            print("[ERROR] AHT20:", e)

        # ----------------------------------------------------
        # Servo PWM
        # ----------------------------------------------------

        self.servo = Servo(
            SERVO_PWM_PIN,
            min_pulse_width=0.0005,
            max_pulse_width=0.0025,
            frame_width=1.0 / SERVO_FREQUENCY
        )

        self.servo.value = None

        # ----------------------------------------------------
        # Servo power switch
        # ----------------------------------------------------

        self.power_switch = DigitalOutputDevice(
            SERVO_POWER_PIN,
            active_high=True,
            initial_value=False
        )

        # Always initialize with servo power disconnected.
        self.power_switch.off()

        # ----------------------------------------------------
        # Safety configuration
        # ----------------------------------------------------

        self.safety_ready = (
            self.ina219 is not None
            and INA219_SHUNT_OHMS == 0.1
            and OVERCURRENT_LIMIT_MA > 0
        )

        if not self.safety_ready:
            print(
                "[WARNING] Cleaning disabled. "
                "Verify R020 shunt and configure "
                "OVERCURRENT_LIMIT_MA."
            )

        self._set_status("idle")

        print("Hardware controller initialized.")

    # ========================================================
    # STATE MANAGEMENT
    # ========================================================

    def _set_status(self, status):

        with self.state_lock:
            self.state["status"] = status
            self.state["cleaning"] = (
                status == "cleaning"
            )

    def get_status(self):

        with self.state_lock:
            return dict(self.state)

    # ========================================================
    # SENSOR READINGS
    # ========================================================

    def read_tmp117(self):

        if self.tmp117 is None:
            raise RuntimeError("TMP117 unavailable")

        with self.i2c_lock:

            temp_c = self.tmp117.temperature

        return {
            "temperature_c": round(temp_c, 2),
            "temperature_f": round(
                temp_c * 9 / 5 + 32, 2
            )
        }

    def read_aht20(self):

        if self.aht20 is None:
            raise RuntimeError("AHT20 unavailable")

        with self.i2c_lock:

            temp_c = self.aht20.temperature
            humidity = self.aht20.relative_humidity

        return {
            "temperature_c": round(temp_c, 2),
            "temperature_f": round(
                temp_c * 9 / 5 + 32, 2
            ),
            "relative_humidity": round(humidity, 2)
        }

    def read_ina219(self):

        if self.ina219 is None:
            raise RuntimeError("INA219 unavailable")

        with self.i2c_lock:

            current = self.ina219.current
            voltage = self.ina219.bus_voltage
            shunt_voltage = self.ina219.shunt_voltage
            power = self.ina219.power

        return {
            "current_ma": round(current, 2),
            "voltage_v": round(voltage, 3),
            "shunt_voltage_v": round(shunt_voltage, 6),
            "power_w": round(power, 3)
        }

    # ========================================================
    # CURRENT MONITORING
    # ========================================================

    def _check_current(self, monitor_state):

        if self.stop_event.is_set():
            raise StopRequested()

        now = time.monotonic()

        if now - monitor_state["last_sample"] < \
                CURRENT_SAMPLE_INTERVAL:
            return

        monitor_state["last_sample"] = now

        try:
            readings = self.read_ina219()
            current = readings["current_ma"]

        except Exception as e:
            raise RuntimeError(
                f"INA219 monitoring failure: {e}"
            )

        with self.state_lock:
            self.state["current_ma"] = current

        if current > OVERCURRENT_LIMIT_MA:

            monitor_state["over_count"] += 1

            print(
                f"[WARNING] High servo current: "
                f"{current:.2f} mA"
            )

        else:
            monitor_state["over_count"] = 0

        if monitor_state["over_count"] >= \
                OVERCURRENT_CONSECUTIVE_SAMPLES:

            raise OvercurrentError(
                f"Servo overcurrent: {current:.2f} mA "
                f"(limit: {OVERCURRENT_LIMIT_MA:.2f} mA)"
            )

    # ========================================================
    # SERVO POSITION CONTROL
    # ========================================================

    def _pulse_to_value(self, pulse_us):

        # gpiozero Servo uses -1 to +1.
        return (
            2.0 * (pulse_us - 500) / 2000.0
        ) - 1.0

    def _move_to(self, target_us, monitor_state):

        start_us = self.current_pulse

        distance = target_us - start_us

        if distance == 0:
            return

        direction = 1 if distance > 0 else -1

        steps = max(
            1,
            abs(distance) // MOVEMENT_STEP_US
        )

        for _ in range(steps):

            self._check_current(monitor_state)

            next_us = (
                self.current_pulse
                + direction * MOVEMENT_STEP_US
            )

            if (
                direction > 0
                and next_us > target_us
            ):
                next_us = target_us

            elif (
                direction < 0
                and next_us < target_us
            ):
                next_us = target_us

            self.servo.value = self._pulse_to_value(
                next_us
            )

            self.current_pulse = next_us

            time.sleep(MOVEMENT_STEP_DELAY)

        self.servo.value = self._pulse_to_value(
            target_us
        )

        self.current_pulse = target_us

    def _hold_position(self, duration, monitor_state):

        end_time = time.monotonic() + duration

        while time.monotonic() < end_time:

            self._check_current(monitor_state)

            time.sleep(0.01)

    # ========================================================
    # CLEANING CYCLE
    # ========================================================

    def start_cleaning(self):

        if not self.safety_ready:
            raise RuntimeError(
                "Safety monitoring is not configured. "
                "Verify INA219 R020 shunt and "
                "set OVERCURRENT_LIMIT_MA."
            )

        with self.state_lock:

            if self.state["cleaning"]:
                raise ValueError(
                    "Cleaning cycle already running"
                )

            if self.state["fault"] is not None:
                raise ValueError(
                    "Safety fault is latched. "
                    "Inspect and reset before retrying."
                )

            self.state["status"] = "cleaning"
            self.state["cleaning"] = True
            self.state["brush"] = 0

        self.stop_event.clear()

        self.worker = threading.Thread(
            target=self._cleaning_worker,
            daemon=True
        )

        self.worker.start()

    def _cleaning_worker(self):

        monitor_state = {
            "last_sample": 0.0,
            "over_count": 0
        }

        try:

            print("\nStarting cleaning cycle")

            # Set starting position before powering servo.
            self.current_pulse = SERVO_START_US

            self.servo.value = self._pulse_to_value(
                SERVO_START_US
            )

            self.power_switch.on()

            # Allow startup current transient to settle.
            self._hold_position(
                0.30,
                monitor_state
            )

            # Three complete back-and-forth brushes.
            for brush in range(1, CLEANING_BRUSHES + 1):

                with self.state_lock:
                    self.state["brush"] = brush

                print(f"Starting brush {brush}")

                # Move A -> B
                self._move_to(
                    SERVO_END_US,
                    monitor_state
                )

                self._hold_position(
                    POSITION_HOLD_TIME,
                    monitor_state
                )

                # Move B -> A
                self._move_to(
                    SERVO_START_US,
                    monitor_state
                )

                self._hold_position(
                    POSITION_HOLD_TIME,
                    monitor_state
                )

                print(f"Completed brush {brush}")

            self._set_status("completed")

            print("Cleaning cycle completed successfully.")

        except StopRequested:

            self._set_status("stopped")
            print("Cleaning cycle manually stopped.")

        except OvercurrentError as e:

            with self.state_lock:
                self.state["fault"] = str(e)
                self.state["status"] = "fault"
                self.state["cleaning"] = False

            print("[SAFETY SHUTDOWN]", e)

        except Exception as e:

            with self.state_lock:
                self.state["fault"] = str(e)
                self.state["status"] = "fault"
                self.state["cleaning"] = False

            print("[HARDWARE ERROR]", e)

        finally:

            # Disable PWM and disconnect servo power.
            try:
                self.servo.value = None
            finally:
                self.power_switch.off()

            with self.state_lock:
                self.state["cleaning"] = False

                if self.state["status"] == "cleaning":
                    self.state["status"] = "idle"

    # ========================================================
    # EMERGENCY STOP
    # ========================================================

    def stop_cleaning(self):

        self.stop_event.set()

        # Disconnect power immediately, without waiting
        # for the worker thread to finish.
        self.servo.value = None
        self.power_switch.off()

        if self.state["status"] == "cleaning":
            self._set_status("stopped")

    # ========================================================
    # FAULT RESET
    # ========================================================

    def reset_fault(self):

        if self.worker and self.worker.is_alive():
            raise ValueError(
                "Cannot reset fault while worker is active"
            )

        self.servo.value = None
        self.power_switch.off()

        with self.state_lock:

            self.state["fault"] = None
            self.state["brush"] = 0
            self.state["current_ma"] = None
            self.state["status"] = "idle"
            self.state["cleaning"] = False


# ============================================================
# FASTAPI
# ============================================================

app = FastAPI(
    title="Angler Hardware API",
    description="CM4 sensor and servo control service",
    version="1.0.0"
)

hardware = HardwareController()


@app.get("/health")
def health():

    return {
        "status": "online",
        "hardware": hardware.get_status()
    }


@app.get("/sensors")
def get_all_sensors():

    result = {}

    for name, function in [
        ("tmp117", hardware.read_tmp117),
        ("aht20", hardware.read_aht20),
        ("ina219", hardware.read_ina219)
    ]:

        try:
            result[name] = function()

        except Exception as e:
            result[name] = {"error": str(e)}

    return result


@app.get("/sensors/tmp117")
def get_tmp117():

    try:
        return hardware.read_tmp117()

    except Exception as e:
        raise HTTPException(503, str(e))


@app.get("/sensors/aht20")
def get_aht20():

    try:
        return hardware.read_aht20()

    except Exception as e:
        raise HTTPException(503, str(e))


@app.get("/sensors/ina219")
def get_ina219():

    try:
        return hardware.read_ina219()

    except Exception as e:
        raise HTTPException(503, str(e))


@app.get("/servo/status")
def servo_status():

    return hardware.get_status()


@app.post("/servo/clean", status_code=202)
def start_cleaning():

    try:
        hardware.start_cleaning()

        return {
            "message": "Cleaning cycle started",
            "brushes": CLEANING_BRUSHES
        }

    except RuntimeError as e:
        raise HTTPException(503, str(e))

    except ValueError as e:
        raise HTTPException(409, str(e))


@app.post("/servo/stop")
def stop_cleaning():

    hardware.stop_cleaning()

    return {
        "message": "Servo stop requested",
        "power": "disconnected"
    }


@app.post("/servo/reset-fault")
def reset_fault():

    try:
        hardware.reset_fault()

        return {
            "message": "Fault cleared"
        }

    except ValueError as e:
        raise HTTPException(409, str(e))

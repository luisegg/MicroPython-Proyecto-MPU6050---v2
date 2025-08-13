# MicroPython - ESP32 - MPU-6050 (6-DOF)
# Goal: read sensor for a fixed duration, then save ONE CSV at the end.
# Wiring (ESP32 typical): SDA -> GPIO 21, SCL -> GPIO 22

from machine import Pin, I2C
import time
import os
import math
import ujson as json

# --------- MPU-6050 I2C address and registers ----------
MPU6050_ADDR   = 0x68
REG_SMPLRT_DIV = 0x19
REG_CONFIG     = 0x1A
REG_GYRO_CONF  = 0x1B
REG_ACCEL_CONF = 0x1C
REG_INT_ENABLE = 0x38
REG_ACCEL_XOUT = 0x3B
REG_GYRO_XOUT  = 0x43
REG_PWR_MGMT_1 = 0x6B

# Full-scale sensitivities (LSB per unit)
ACCEL_SENS = {2: 16384.0, 4: 8192.0, 8: 4096.0, 16: 2048.0}
GYRO_SENS  = {250: 131.0, 500: 65.5, 1000: 32.8, 2000: 16.4}


class MPU6050:
    """Minimal MPU-6050 driver: config, calibration, raw reads."""
    def __init__(self, i2c, addr=MPU6050_ADDR, accel_range=2, gyro_range=250):
        self.i2c  = i2c
        self.addr = addr

        # Wake up the device
        self._write(REG_PWR_MGMT_1, bytes([0x00]))
        time.sleep_ms(50)

        # Set sample rate and DLPF (Digital Low-Pass Filter)
        # With DLPF=3, gyro output rate = 1 kHz (then divided by SMPLRT_DIV)
        self._write(REG_SMPLRT_DIV, bytes([0x07]))  # 1kHz/(1+7)=125 Hz
        self._write(REG_CONFIG,     bytes([0x03]))  # ~44 Hz bandwidth

        # Configure full-scale ranges
        self._set_accel_range(accel_range)
        self._set_gyro_range(gyro_range)

        # Optional: enable "data ready" interrupt (not used here)
        self._write(REG_INT_ENABLE, bytes([0x01]))

        # Store scales for conversion
        self.accel_scale = ACCEL_SENS.get(accel_range, 16384.0)
        self.gyro_scale  = GYRO_SENS.get(gyro_range, 131.0)

        # Bias (set by calibrate())
        self.ax_bias = self.ay_bias = self.az_bias = 0.0
        self.gx_bias = self.gy_bias = self.gz_bias = 0.0

        # Keep chosen ranges for metadata
        self.accel_range = accel_range
        self.gyro_range  = gyro_range
        self.dlpf_hz     = 44
        self.odr_hz      = 125

    def calibrate(self, samples=600, delay_ms=2):
        """Collect averages at rest to compute biases (offsets)."""
        axs = ays = azs = 0.0
        gxs = gys = gzs = 0.0
        for _ in range(samples):
            axr, ayr, azr = self.read_accel_raw()
            gxr, gyr, gzr = self.read_gyro_raw()
            axs += axr; ays += ayr; azs += azr
            gxs += gxr; gys += gyr; gzs += gzr
            time.sleep_ms(delay_ms)
        self.ax_bias = axs / samples
        self.ay_bias = ays / samples
        self.az_bias = azs / samples
        self.gx_bias = gxs / samples
        self.gy_bias = gys / samples
        self.gz_bias = gzs / samples

    def read_accel_raw(self):
        """Return (ax, ay, az) raw int16."""
        data = self._read(REG_ACCEL_XOUT, 6)
        return (self._to_i16(data[0], data[1]),
                self._to_i16(data[2], data[3]),
                self._to_i16(data[4], data[5]))

    def read_gyro_raw(self):
        """Return (gx, gy, gz) raw int16."""
        data = self._read(REG_GYRO_XOUT, 6)
        return (self._to_i16(data[0], data[1]),
                self._to_i16(data[2], data[3]),
                self._to_i16(data[4], data[5]))

    # ---------- low-level helpers ----------
    def _set_accel_range(self, g=2):
        # Bits [4:3]: 00=±2g, 01=±4g, 10=±8g, 11=±16g
        val = {2:0x00, 4:0x08, 8:0x10, 16:0x18}.get(g, 0x00)
        self._write(REG_ACCEL_CONF, bytes([val]))

    def _set_gyro_range(self, dps=250):
        # Bits [4:3]: 00=±250, 01=±500, 10=±1000, 11=±2000
        val = {250:0x00, 500:0x08, 1000:0x10, 2000:0x18}.get(dps, 0x00)
        self._write(REG_GYRO_CONF, bytes([val]))

    def _write(self, reg, data_bytes):
        self.i2c.writeto_mem(self.addr, reg, data_bytes)

    def _read(self, reg, n):
        return self.i2c.readfrom_mem(self.addr, reg, n)

    @staticmethod
    def _to_i16(msb, lsb):
        v = (msb << 8) | lsb
        return v - 65536 if v > 32767 else v


# --------------- Simulated IMU for gesture playback ---------------
class SimulatedIMU:
    """Generate synthetic readings simulating a feeding gesture cycle.
    Phases (cycle ~4s): rest → lift (pitch ↑) → supinate (roll ↑) → pause → lower → unsupinate.
    """
    def __init__(self, accel_range=2, gyro_range=250, cycle_ms=4000):
        self.accel_scale = ACCEL_SENS.get(accel_range, 16384.0)
        self.gyro_scale  = GYRO_SENS.get(gyro_range, 131.0)
        self.ax_bias = self.ay_bias = self.az_bias = 0.0
        self.gx_bias = self.gy_bias = self.gz_bias = 0.0
        self.accel_range = accel_range
        self.gyro_range  = gyro_range
        self.dlpf_hz     = 44
        self.odr_hz      = 125
        self.start_ms    = time.ticks_ms()
        self.cycle_ms    = cycle_ms

    def calibrate(self, samples=0, delay_ms=0):
        return

    def _kinematics(self, t_ms):
        # Piecewise-linear angles in degrees and their rates (deg/s)
        T = self.cycle_ms
        t = t_ms % T
        # Defaults
        p_deg = 0.0  # "pitch-like" motion (lift/lower)
        r_deg = 0.0  # "roll-like" motion (supination)
        p_dps = 0.0
        r_dps = 0.0

        # Phases
        if t < 800:  # rest
            p_deg = 0.0; r_deg = 0.0
        elif t < 1600:  # lift: pitch 0→60 over 800ms
            u = (t - 800) / 800.0
            p_deg = 60.0 * u
            r_deg = 0.0
            p_dps = 60.0 / 0.8  # 75 dps
        elif t < 2200:  # supinate: roll 0→40 over 600ms
            p_deg = 60.0
            u = (t - 1600) / 600.0
            r_deg = 40.0 * u
            r_dps = 40.0 / 0.6  # ~66.7 dps
        elif t < 2600:  # pause
            p_deg = 60.0; r_deg = 40.0
        elif t < 3400:  # lower: pitch 60→0 over 800ms
            u = (t - 2600) / 800.0
            p_deg = 60.0 * (1.0 - u)
            r_deg = 40.0
            p_dps = -60.0 / 0.8  # -75 dps
        else:  # unsupinate: roll 40→0 over 600ms
            u = (t - 3400) / 600.0
            p_deg = 0.0
            r_deg = 40.0 * (1.0 - u)
            r_dps = -40.0 / 0.6

        return p_deg, r_deg, p_dps, r_dps

    @staticmethod
    def _clamp_i16(value):
        return max(-32768, min(32767, int(value)))

    def read_accel_raw(self):
        now_ms = time.ticks_diff(time.ticks_ms(), self.start_ms)
        p_deg, r_deg, _, _ = self._kinematics(now_ms)
        p = math.radians(p_deg)
        r = math.radians(r_deg)

        # Gravity-only model (~1g magnitude), rotated by pitch (p) and roll (r)
        # Approx projection (device frame):
        ax_g = math.sin(r)
        ay_g = math.sin(p) * math.cos(r)
        az_g = math.cos(p) * math.cos(r)

        # Tiny deterministic jitter to look more realistic
        jitter = 0.02 * math.sin(2.0 * math.pi * 5.0 * (now_ms / 1000.0))
        ax_g += 0.5 * jitter
        ay_g += 0.3 * jitter
        az_g += 0.2 * jitter

        ax_raw = self._clamp_i16(ax_g * self.accel_scale)
        ay_raw = self._clamp_i16(ay_g * self.accel_scale)
        az_raw = self._clamp_i16(az_g * self.accel_scale)
        return ax_raw, ay_raw, az_raw

    def read_gyro_raw(self):
        now_ms = time.ticks_diff(time.ticks_ms(), self.start_ms)
        _, _, p_dps, r_dps = self._kinematics(now_ms)
        gx_raw = self._clamp_i16(p_dps * self.gyro_scale)
        gy_raw = 0
        gz_raw = self._clamp_i16(r_dps * self.gyro_scale)
        return gx_raw, gy_raw, gz_raw

# --------------- Simple session recorder ---------------
def record_session_to_csv(
    duration_sec=30,
    sample_hz=50,
    csv_path="/data/session_S001.csv",
    session_id="S001",
    patient_id="P001",
    placement="forearm_right",
    use_simulation=False,
    sim_cycle_ms=4000
):
    """
    Read MPU-6050 for 'duration_sec' at 'sample_hz' and write directly to CSV.
    CSV columns: time_ms, ax_raw,ay_raw,az_raw, gx_raw,gy_raw,gz_raw, ax_g,ay_g,az_g, gx_dps,gy_dps,gz_dps, seq
    """
    # --- I2C + IMU init (or simulated IMU) ---
    if use_simulation:
        imu = SimulatedIMU(accel_range=2, gyro_range=250, cycle_ms=sim_cycle_ms)
    else:
        i2c = I2C(0, sda=Pin(21), scl=Pin(22), freq=400_000)
        imu = MPU6050(i2c, accel_range=2, gyro_range=250)

    # --- Calibration ---
    print("Calibrating... keep still.")
    imu.calibrate(samples=600, delay_ms=2)
    print("Calibration done.")

    # --- Ensure directory exists ---
    _ensure_dir(_get_dir_from_path(csv_path))

    # --- Prepare empty CSV file (no header/metadata) ---
    with open(csv_path, "w"):
        pass

    # --- Sampling loop with direct file writing ---
    interval_ms = int(1000 / sample_hz)
    start = time.ticks_ms()
    next_t = start
    seq = 0

    print("Recording...")
    try:
        with open(csv_path, "a") as f:  # Append mode
            while time.ticks_diff(time.ticks_ms(), start) < duration_sec * 1000:
                # Raw reads
                axr, ayr, azr = imu.read_accel_raw()
                gxr, gyr, gzr = imu.read_gyro_raw()

                # Convert to physical units (g, deg/s) using biases and scales
                ax = (axr - imu.ax_bias) / imu.accel_scale
                ay = (ayr - imu.ay_bias) / imu.accel_scale
                az = (azr - imu.az_bias) / imu.accel_scale
                gx = (gxr - imu.gx_bias) / imu.gyro_scale
                gy = (gyr - imu.gy_bias) / imu.gyro_scale
                gz = (gzr - imu.gz_bias) / imu.gyro_scale

                now = time.ticks_ms()

                # Write row directly to file
                row_data = [
                    str(now),
                    str(int(axr)), str(int(ayr)), str(int(azr)),
                    str(int(gxr)), str(int(gyr)), str(int(gzr)),
                    "{:.5f}".format(ax), "{:.5f}".format(ay), "{:.5f}".format(az),
                    "{:.5f}".format(gx), "{:.5f}".format(gy), "{:.5f}".format(gz),
                    str(seq)
                ]
                f.write(",".join(row_data) + "\n")
                seq += 1

                # pace the loop
                next_t = time.ticks_add(next_t, interval_ms)
                sleep_ms = time.ticks_diff(next_t, time.ticks_ms())
                if sleep_ms > 0:
                    time.sleep_ms(sleep_ms)
                else:
                    # running late; reset next_t
                    next_t = time.ticks_ms()

    except KeyboardInterrupt:
        print("Stopped by user.")

    print("Recording finished.")
    print("CSV saved to:", csv_path)
    print("Rows written:", seq)

    # Done



def _ensure_dir(path):
    try:
        if path and path not in ("/", ""):
            os.mkdir(path)
    except OSError:
        pass

def _get_dir_from_path(file_path):
    """Extract directory from file path (MicroPython compatible)"""
    if "/" in file_path:
        dir_path = "/".join(file_path.split("/")[:-1])
        return dir_path if dir_path else "/"
    return "/"


# --------------- Networking & API helpers ---------------
def _connect_wifi(ssid, password, timeout_s=20):
    try:
        import network
    except Exception as e:
        print("network module unavailable:", e)
        return False
    wlan = network.WLAN(network.STA_IF)
    if not wlan.active():
        wlan.active(True)
    if not wlan.isconnected():
        print("Connecting WiFi...")
        wlan.connect(ssid, password)
        start = time.ticks_ms()
        while not wlan.isconnected() and time.ticks_diff(time.ticks_ms(), start) < timeout_s * 1000:
            time.sleep_ms(200)
    if wlan.isconnected():
        print("WiFi connected:", wlan.ifconfig())
        return True
    print("WiFi connect timeout")
    return False


def _parse_csv_line_to_record(line):
    # Expect 14 comma-separated values in the fixed order
    parts = line.strip().split(',')
    if len(parts) != 14:
        return None
    try:
        return {
            "time_ms": int(parts[0]),
            "ax_raw": int(parts[1]),
            "ay_raw": int(parts[2]),
            "az_raw": int(parts[3]),
            "gx_raw": int(parts[4]),
            "gy_raw": int(parts[5]),
            "gz_raw": int(parts[6]),
            "ax_g": float(parts[7]),
            "ay_g": float(parts[8]),
            "az_g": float(parts[9]),
            "gx_dps": float(parts[10]),
            "gy_dps": float(parts[11]),
            "gz_dps": float(parts[12]),
            "seq": int(parts[13])
        }
    except Exception:
        return None


def _send_csv_to_api(api_url, csv_path, session_id, patient_id, wifi_ssid=None, wifi_password=None, batch_size=150, http_headers=None):
    # Optionally connect WiFi
    if wifi_ssid and wifi_password:
        ok = _connect_wifi(wifi_ssid, wifi_password)
        if not ok:
            raise Exception("WiFi not connected")

    try:
        import urequests as requests
    except Exception:
        # Fallback name if available as requests.py
        import requests  # type: ignore

    headers = http_headers or {"Content-Type": "application/json"}
    batch = []
    sent = 0

    with open(csv_path, 'r') as f:
        for line in f:
            if not line or line == "\n":
                continue
            rec = _parse_csv_line_to_record(line)
            if not rec:
                continue
            batch.append(rec)
            if len(batch) >= batch_size:
                payload = {"session_id": session_id, "patient_id": patient_id, "records": batch}
                resp = requests.post(api_url, data=json.dumps(payload), headers=headers)
                try:
                    _ = resp.text  # force read to free socket
                except Exception:
                    pass
                resp.close()
                sent += len(batch)
                batch = []

    # Send remaining
    if batch:
        payload = {"session_id": session_id, "patient_id": patient_id, "records": batch}
        resp = requests.post(api_url, data=json.dumps(payload), headers=headers)
        try:
            _ = resp.text
        except Exception:
            pass
        resp.close()
        sent += len(batch)

    print("API sent records:", sent)


def send_csv_to_api(csv_path, session_id, patient_id, api_url, wifi_ssid=None, wifi_password=None, batch_size=150, headers=None):
    """Public wrapper to send a CSV file to the REST API in batches.
    Keeps capture and transport responsibilities separated.
    """
    return _send_csv_to_api(
        api_url=api_url,
        csv_path=csv_path,
        session_id=session_id,
        patient_id=patient_id,
        wifi_ssid=wifi_ssid,
        wifi_password=wifi_password,
        batch_size=batch_size,
        http_headers=headers or {"Content-Type": "application/json"}
    )


# --------------- Entry point ---------------
if __name__ == "__main__":
    # Adjust these to your needs:
    DURATION_SEC = 15   # record for 30 seconds
    SAMPLE_HZ    = 50   # 50 samples per second
    CSV_PATH     = "/data/session_S001.csv"
    
    # REST API configuration
    API_URL      = None  # e.g. "http://192.168.1.50:8080/api/sessions"
    WIFI_SSID    = None  # e.g. "MyWiFi"
    WIFI_PASSWORD= None  # e.g. "password123"

    # 1) Captura y guarda CSV
    record_session_to_csv(
        duration_sec=DURATION_SEC,
        sample_hz=SAMPLE_HZ,
        csv_path=CSV_PATH,
        session_id="S001",
        patient_id="P001",
        placement="forearm_right",
        use_simulation=True
    )

    # 2) Envío a API (opcional)
    if API_URL:
        send_csv_to_api(
            csv_path=CSV_PATH,
            session_id="S001",
            patient_id="P001",
            api_url=API_URL,
            wifi_ssid=WIFI_SSID,
            wifi_password=WIFI_PASSWORD,
            batch_size=150,
            headers={"Content-Type": "application/json"}
        )
    
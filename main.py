# MicroPython - ESP32 - MPU-6050 (6-DOF)
# Goal: read sensor for a fixed duration, then save ONE CSV at the end.
# Wiring (ESP32 typical): SDA -> GPIO 21, SCL -> GPIO 22

from machine import Pin, I2C
import time
import os
import math
import gc
import ujson as json

# --------- MPU-6050 I2C address and registers ----------
MPU6050_ADDR   = 0x68
REG_SMPLRT_DIV = 0x19
REG_DLPF_CONF  = 0x1A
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
    def __init__(self, i2c, addr=MPU6050_ADDR,
                 accel_range_g=2, gyro_range_dps=250,
                 dlpf_hz=44, odr_hz=125):
        self.i2c  = i2c
        self.addr = addr

        # Wake up device
        self._write(REG_PWR_MGMT_1, bytes([0x00]))
        time.sleep_ms(50)

        # Map DLPF (Digital Low-Pass Filter) frequency to register value
        dlpf_cfg_map = {
            5: 0x06, 10: 0x05, 20: 0x04,
            42: 0x03, 44: 0x03, 94: 0x02,
            184: 0x01, 260: 0x00
        }
        reg_val = dlpf_cfg_map.get(dlpf_hz, 0x03)
        self._write(REG_DLPF_CONF, bytes([reg_val]))

        # Determine base frequency from DLPF setting
        if reg_val in (0x00, 0x07):
            base_rate = 8000  # Hz, DLPF off
        else:
            base_rate = 1000  # Hz, DLPF on

        # Calculate SMPLRT_DIV from desired ODR
        smplrt_div = int(base_rate / odr_hz) - 1
        if smplrt_div < 0:
            smplrt_div = 0
        self._write(REG_SMPLRT_DIV, bytes([smplrt_div & 0xFF]))

        # Configure full-scale ranges
        self._set_accel_range(accel_range_g)
        self._set_gyro_range(gyro_range_dps)

        # Enable "data ready" interrupt (optional)
        #self._write(REG_INT_ENABLE, bytes([0x01]))

        # Store scales for conversion
        self.accel_scale = ACCEL_SENS.get(accel_range_g, 16384.0)
        self.gyro_scale  = GYRO_SENS.get(gyro_range_dps, 131.0)

        # Bias (set by calibrate())
        self.ax_bias = self.ay_bias = self.az_bias = 0.0
        self.gx_bias = self.gy_bias = self.gz_bias = 0.0

        # Store chosen ranges and rates for metadata
        self.accel_range = accel_range_g
        self.gyro_range  = gyro_range_dps
        self.dlpf_hz     = dlpf_hz
        self.odr_hz      = base_rate / (1 + smplrt_div)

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
    def __init__(self, accel_range_g=2, gyro_range_dps=250, dlpf_hz=44, odr_hz=125, cycle_ms=4000):
        self.accel_scale = ACCEL_SENS.get(accel_range_g, 16384.0)
        self.gyro_scale  = GYRO_SENS.get(gyro_range_dps, 131.0)
        self.ax_bias = self.ay_bias = self.az_bias = 0.0
        self.gx_bias = self.gy_bias = self.gz_bias = 0.0
        self.accel_range = accel_range_g
        self.gyro_range  = gyro_range_dps
        self.dlpf_hz     = dlpf_hz
        self.odr_hz      = odr_hz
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
    csv_path=None,
    session_id=None,
    patient_id="P001",
    placement="forearm_right",
    use_simulation=False,
    sim_cycle_ms=4000,
    accel_range_g=2,
    gyro_range_dps=250,
    dlpf_hz=44,
    odr_hz=125
):
    """
    Read MPU-6050 for 'duration_sec' at 'sample_hz' and write directly to CSV.
    CSV columns: time_ms, ax_raw,ay_raw,az_raw, gx_raw,gy_raw,gz_raw, ax_g,ay_g,az_g, gx_dps,gy_dps,gz_dps, seq
    """
    # --- Resolve defaults depending on session_id ---
    if csv_path is None:
        csv_path = "/data/session_{}.csv".format(session_id or "S001")

    # --- I2C + IMU init (or simulated IMU) ---
    if use_simulation:
        imu = SimulatedIMU(accel_range_g=accel_range_g, 
                           gyro_range_dps=gyro_range_dps, 
                           dlpf_hz=dlpf_hz, 
                           odr_hz=odr_hz, 
                           cycle_ms=sim_cycle_ms)
    else:
        i2c = I2C(0, sda=Pin(21), scl=Pin(22), freq=400_000)
        imu = MPU6050(i2c, 
                      accel_range_g=accel_range_g, 
                      gyro_range_dps=gyro_range_dps, 
                      dlpf_hz=dlpf_hz, 
                      odr_hz=odr_hz)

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
def _ensure_wifi_connected(ssid=None, password=None, timeout_s=90):
    """Wait until WiFi is connected. If SSID provided, try to connect first.
    Returns True if connected within timeout, else False.
    """
    try:
        import network
    except Exception as e:
        print("network module unavailable:", e)
        return False
    wlan = network.WLAN(network.STA_IF)
    if not wlan.active():
        wlan.active(True)
    if not wlan.isconnected() and ssid is not None:
        wlan.connect(ssid, password or "")
    start = time.ticks_ms()
    while not wlan.isconnected() and time.ticks_diff(time.ticks_ms(), start) < timeout_s * 1000:
        time.sleep_ms(250)
    if wlan.isconnected():
        try:
            print("WiFi connected:", wlan.ifconfig())
        except Exception:
            pass
        time.sleep_ms(300)
        return True
    print("WiFi not connected after", timeout_s, "s")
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


def send_csv_to_api(csv_path, session_id, patient_id, api_url, wifi_ssid=None, wifi_password=None, batch_size=150, headers=None,
                   therapist_id="T001", device="ESP32", imu="MPU6050", accel_range_g=2, gyro_range_dps=250, dlpf_hz=44, odr_hz=125, sampling_hz=50, placement="forearm_right"):
    """Send a CSV file to the REST API in batches (single public API).
    Ensures WiFi, streams CSV lines, batches, and POSTs JSON.
    """
    # Ensure WiFi is connected (retry patiently for simulator)
    if not _ensure_wifi_connected(wifi_ssid, wifi_password, timeout_s=90):
        raise Exception("WiFi not connected")

    try:
        import urequests as requests
    except Exception:
        # Fallback name if available as requests.py
        import requests  # type: ignore

    effective_headers = headers or {"Content-Type": "application/json", "Connection": "close"}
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
                payload = {
                    "session_id": session_id,
                    "patient_id": patient_id,
                    "therapist_id": therapist_id,
                    "device": device,
                    "imu": imu,
                    "accel_range_g": accel_range_g,
                    "gyro_range_dps": gyro_range_dps,
                    "dlpf_hz": dlpf_hz,
                    "odr_hz": odr_hz,
                    "sampling_hz": sampling_hz,
                    "placement": placement,
                    "records": batch
                }
                resp = requests.post(api_url, data=json.dumps(payload), headers=effective_headers)
                resp.close()
                sent += len(batch)
                batch = []
                gc.collect()

    # Send remaining
    if batch:
        payload = {
            "session_id": session_id,
            "patient_id": patient_id,
            "therapist_id": therapist_id,
            "device": device,
            "imu": imu,
            "accel_range_g": accel_range_g,
            "gyro_range_dps": gyro_range_dps,
            "dlpf_hz": dlpf_hz,
            "odr_hz": odr_hz,
            "sampling_hz": sampling_hz,
            "placement": placement,
            "records": batch
        }
        resp = requests.post(api_url, data=json.dumps(payload), headers=effective_headers)
        resp.close()
        sent += len(batch)
        gc.collect()

    print("API sent records:", sent)


# --------------- Entry point ---------------
if __name__ == "__main__":

    # Data to connect to wifi
    WIFI_SSID    = "Wokwi-GUEST"
    WIFI_PASSWORD= ""

    # Adjust these to your needs:
    DURATION_SEC = 5   # record for X seconds
    SAMPLE_HZ    = 50   # X samples per second

    # Session and Patient IDs (configure here)
    SESSION_ID = "S016"
    PATIENT_ID = "P001"

    # Sensor configuration
    ACCEL_RANGE_G = 2
    GYRO_RANGE_DPS = 250
    DLPF_HZ = 44
    ODR_HZ = 125

    # Metadata for payload
    THERAPIST_ID = "T002"
    DEVICE = "ESP32"
    IMU = "MPU6050"
    PLACEMENT = "forearm_right"

    CSV_PATH     = "/data/session_{}.csv".format(SESSION_ID)
    
    # REST API URL
    API_URL      = "https://apex.oracle.com/pls/apex/a01795338/rehab/samples"


    # 1) Captura y guarda CSV
    record_session_to_csv(
        duration_sec=DURATION_SEC,
        sample_hz=SAMPLE_HZ,
        csv_path=CSV_PATH,
        session_id=SESSION_ID,
        patient_id=PATIENT_ID,
        placement=PLACEMENT,
        use_simulation=True,
        sim_cycle_ms=4000,
        accel_range_g=ACCEL_RANGE_G,
        gyro_range_dps=GYRO_RANGE_DPS,
        dlpf_hz=DLPF_HZ,
        odr_hz=ODR_HZ
    )

    # 2) Envío a API (opcional)
    if API_URL:
        send_csv_to_api(
            csv_path=CSV_PATH,
            session_id=SESSION_ID,
			patient_id=PATIENT_ID,
            api_url=API_URL,
            wifi_ssid=WIFI_SSID,
            wifi_password=WIFI_PASSWORD,
            batch_size=50,
            headers={"Content-Type": "application/json"},
            therapist_id=THERAPIST_ID,
            device=DEVICE,
            imu=IMU,
            accel_range_g=ACCEL_RANGE_G,
            gyro_range_dps=GYRO_RANGE_DPS,
            dlpf_hz=DLPF_HZ,
            odr_hz=ODR_HZ,
            sampling_hz=SAMPLE_HZ,
            placement=PLACEMENT
        )
    
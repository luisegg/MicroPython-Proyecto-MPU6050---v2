# MicroPython - ESP32 - MPU-6050 (6-DOF)
# Goal: read sensor for a fixed duration, then save ONE CSV at the end.
# Wiring (ESP32 typical): SDA -> GPIO 21, SCL -> GPIO 22

from machine import Pin, I2C
import time
import os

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


# --------------- Simple session recorder ---------------
def record_session_to_csv(
    duration_sec=30,
    sample_hz=50,
    csv_path="/data/session_S001.csv",
    session_id="S001",
    patient_id="P001",
    placement="forearm_right"
):
    """
    Read MPU-6050 for 'duration_sec' at 'sample_hz' and write directly to CSV.
    CSV columns: time_ms, ax_raw,ay_raw,az_raw, gx_raw,gy_raw,gz_raw, ax_g,ay_g,az_g, gx_dps,gy_dps,gz_dps, seq
    """
    # --- I2C + IMU init ---
    i2c = I2C(0, sda=Pin(21), scl=Pin(22), freq=400_000)
    imu = MPU6050(i2c, accel_range=2, gyro_range=250)

    # --- Calibration ---
    print("Calibrating... keep still.")
    imu.calibrate(samples=600, delay_ms=2)
    print("Calibration done.")

    # --- Ensure directory exists ---
    _ensure_dir(_get_dir_from_path(csv_path))

    # --- Write CSV header and metadata ---
    with open(csv_path, "w") as f:
        f.write("# session_id={}\n".format(session_id))
        f.write("# patient_id={}\n".format(patient_id))
        f.write("# placement={}\n".format(placement))
        f.write("# imu=MPU6050; accel_range=±{}g; gyro_range=±{}dps; dlpf={}Hz; odr_hz={}\n".format(
            imu.accel_range, imu.gyro_range, imu.dlpf_hz, imu.odr_hz
        ))
        f.write("# biases: ax={:.2f}, ay={:.2f}, az={:.2f}, gx={:.2f}, gy={:.2f}, gz={:.2f}\n".format(
            imu.ax_bias, imu.ay_bias, imu.az_bias, imu.gx_bias, imu.gy_bias, imu.gz_bias
        ))
        f.write("time_ms,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,seq\n")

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


# --------------- Alternative: Buffered session recorder ---------------
def record_session_to_csv_buffered(
    duration_sec=30,
    sample_hz=50,
    csv_path="/data/session_S001.csv",
    session_id="S001",
    patient_id="P001",
    placement="forearm_right",
    buffer_size=50  # Write every 50 samples
):
    """
    Read MPU-6050 with small buffer to optimize file I/O while keeping memory usage low.
    """
    # --- I2C + IMU init ---
    i2c = I2C(0, sda=Pin(21), scl=Pin(22), freq=400_000)
    imu = MPU6050(i2c, accel_range=2, gyro_range=250)

    # --- Calibration ---
    print("Calibrating... keep still.")
    imu.calibrate(samples=600, delay_ms=2)
    print("Calibration done.")

    # --- Ensure directory exists ---
    _ensure_dir(_get_dir_from_path(csv_path))

    # --- Write CSV header and metadata ---
    with open(csv_path, "w") as f:
        f.write("# session_id={}\n".format(session_id))
        f.write("# patient_id={}\n".format(patient_id))
        f.write("# placement={}\n".format(placement))
        f.write("# imu=MPU6050; accel_range=±{}g; gyro_range=±{}dps; dlpf={}Hz; odr_hz={}\n".format(
            imu.accel_range, imu.gyro_range, imu.dlpf_hz, imu.odr_hz
        ))
        f.write("# biases: ax={:.2f}, ay={:.2f}, az={:.2f}, gx={:.2f}, gy={:.2f}, gz={:.2f}\n".format(
            imu.ax_bias, imu.ay_bias, imu.az_bias, imu.gx_bias, imu.gy_bias, imu.gz_bias
        ))
        f.write("time_ms,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,seq\n")

    # --- Sampling loop with buffered writing ---
    interval_ms = int(1000 / sample_hz)
    start = time.ticks_ms()
    next_t = start
    seq = 0
    buffer = []

    print("Recording...")
    try:
        with open(csv_path, "a") as f:
            while time.ticks_diff(time.ticks_ms(), start) < duration_sec * 1000:
                # Raw reads
                axr, ayr, azr = imu.read_accel_raw()
                gxr, gyr, gzr = imu.read_gyro_raw()

                # Convert to physical units
                ax = (axr - imu.ax_bias) / imu.accel_scale
                ay = (ayr - imu.ay_bias) / imu.accel_scale
                az = (azr - imu.az_bias) / imu.accel_scale
                gx = (gxr - imu.gx_bias) / imu.gyro_scale
                gy = (gyr - imu.gy_bias) / imu.gyro_scale
                gz = (gzr - imu.gz_bias) / imu.gyro_scale

                now = time.ticks_ms()

                # Add to buffer
                row_data = [
                    str(now),
                    str(int(axr)), str(int(ayr)), str(int(azr)),
                    str(int(gxr)), str(int(gyr)), str(int(gzr)),
                    "{:.5f}".format(ax), "{:.5f}".format(ay), "{:.5f}".format(az),
                    "{:.5f}".format(gx), "{:.5f}".format(gy), "{:.5f}".format(gz),
                    str(seq)
                ]
                buffer.append(",".join(row_data) + "\n")
                seq += 1

                # Write buffer when full
                if len(buffer) >= buffer_size:
                    f.write("".join(buffer))
                    buffer.clear()

                # pace the loop
                next_t = time.ticks_add(next_t, interval_ms)
                sleep_ms = time.ticks_diff(next_t, time.ticks_ms())
                if sleep_ms > 0:
                    time.sleep_ms(sleep_ms)
                else:
                    next_t = time.ticks_ms()

            # Write remaining buffer
            if buffer:
                f.write("".join(buffer))

    except KeyboardInterrupt:
        print("Stopped by user.")

    print("Recording finished.")
    print("CSV saved to:", csv_path)
    print("Rows written:", seq)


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


# --------------- Entry point ---------------
if __name__ == "__main__":
    # Adjust these to your needs:
    DURATION_SEC = 30   # record for 30 seconds
    SAMPLE_HZ    = 50   # 50 samples per second
    CSV_PATH     = "/data/session_S001.csv"

    # Use the memory-optimized version
    record_session_to_csv(
        duration_sec=DURATION_SEC,
        sample_hz=SAMPLE_HZ,
        csv_path=CSV_PATH,
        session_id="S001",
        patient_id="P001",
        placement="forearm_right"
    )
    
    # Alternative: Use buffered version for better I/O performance
    # record_session_to_csv_buffered(
    #     duration_sec=DURATION_SEC,
    #     sample_hz=SAMPLE_HZ,
    #     csv_path=CSV_PATH,
    #     session_id="S001",
    #     patient_id="P001",
    #     placement="forearm_right",
    #     buffer_size=25  # Write every 25 samples
    # )

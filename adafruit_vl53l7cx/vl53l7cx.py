# SPDX-FileCopyrightText: Copyright (c) 2026 Liz Clark for Adafruit Industries
#
# SPDX-License-Identifier: MIT
"""
:py:class:`~adafruit_vl53l7cx.vl53l7cx`
================================================================================

CircuitPython driver for the Adafruit VL53L7CX Time-of-Flight Distance 8x8 Pixel Camera


* Author(s): Liz Clark

Implementation Notes
--------------------

**Hardware:**

* `Adafruit VL53L7CX Time-of-Flight Sensor <https://www.adafruit.com/product/6574>`_"

**Software and Dependencies:**

* Adafruit CircuitPython firmware for the supported boards:
  https://circuitpython.org/downloads

* Adafruit's Bus Device library: https://github.com/adafruit/Adafruit_CircuitPython_BusDevice
* Adafruit's Register library: https://github.com/adafruit/Adafruit_CircuitPython_Register
"""

import struct
import time

from adafruit_bus_device.i2c_device import I2CDevice
from adafruit_register.register_accessor import I2CRegisterAccessor
from adafruit_register.register_struct import ROUnaryStruct, UnaryStruct
from micropython import const

try:
    from typing import List, Optional, Sequence, Tuple

    from busio import I2C
except ImportError:
    pass

__version__ = "0.0.0+auto.0"
__repo__ = "https://github.com/adafruit/Adafruit_CircuitPython_VL53L7CX.git"

_DEFAULT_ADDR = const(0x29)

# Device registers
_DEVICE_ID = const(0x0000)
_REVISION_ID = const(0x0001)
_I2C_ADDR = const(0x0004)
_GO2_STATUS0 = const(0x0006)
_GO2_STATUS1 = const(0x0007)
_PWR_CTRL = const(0x0009)
_MCU_STOP = const(0x0014)
_MCU_STOP_CFG = const(0x0015)
_MCU_STATUS = const(0x0021)
_PAGE = const(0x7FFF)

# Firmware command interface
_RANGE_DATA = const(0x0000)
_CMD_STATUS = const(0x2C00)
_CMD_START = const(0x2C04)
_CMD_END = const(0x2FFF)
_CAL_XTALK_WR = const(0x2C28)
_CFG_WR = const(0x2C34)
_XTALK_WR = const(0x2CF8)
_OFFSET_WR = const(0x2E18)
_GET_XTALK_WR = const(0x2FB8)
_NVM_CMD_WR = const(0x2FD8)
_AUTO_STOP = const(0x2FFC)

# Device configuration interface (DCI) indexes
_DCI_RANGE_INFO = const(0x5440)
_DCI_ZONE_CFG = const(0x5450)
_DCI_FREQ_HZ = const(0x5458)
_DCI_INT_TIME = const(0x545C)
_DCI_CAL_CFG = const(0x5470)
_DCI_THRESH_CFG = const(0x5488)
_DCI_RANGING_MODE = const(0xAD30)
_DCI_DSS_CFG = const(0xAD38)
_DCI_XTALK_CFG = const(0xAD94)
_DCI_TARGET_ORDER = const(0xAE64)
_DCI_SHARPENER = const(0xAED8)
_DCI_THRESH_GLOBAL = const(0xB6E0)
_DCI_THRESH_START = const(0xB6E8)
_DCI_THRESH_VALID = const(0xB9F0)
_DCI_MOTION_CFG = const(0xBFAC)
_DCI_SINGLE_RANGE = const(0xCD5C)
_DCI_OUTPUT_CFG = const(0xCD60)
_DCI_OUTPUT_EN = const(0xCD68)
_DCI_OUTPUT_LIST = const(0xCD78)
_DCI_PIPE_CTRL = const(0xCF78)

# Ranging data block indexes
_IDX_META = const(0x54B4)
_IDX_AMBIENT = const(0x54D0)
_IDX_SPADS = const(0x55D0)
_IDX_MOTION = const(0xCC50)
_IDX_NB_TARGET = const(0xCF7C)
_IDX_SIGNAL = const(0xCFBC)
_IDX_SIGMA = const(0xD2BC)
_IDX_DISTANCE = const(0xD33C)
_IDX_REFLECT = const(0xD43C)
_IDX_STATUS = const(0xD47C)

# vl53l7cx_firmware.bin layout
_BLOB_CFG = const(0x15000)  # firmware occupies 0x00000-0x14FFF
_BLOB_XTALK = const(0x153CC)
_BLOB_NVM_CMD = const(0x156D4)
_BLOB_CAL_XTALK = const(0x156FC)
_BLOB_GET_XTALK = const(0x15AD4)
_CFG_SIZE = const(972)
_XTALK_SIZE = const(776)
_NVM_CMD_SIZE = const(40)
_CAL_XTALK_SIZE = const(984)
_GET_XTALK_SIZE = const(72)
_OFFSET_SIZE = const(488)
_NVM_SIZE = const(492)
_FW_CHUNK = const(1024)

_THRESH_SIZE = const(768)
_LAST_THRESHOLD = const(0x80)
_MOTION_CFG_SIZE = const(156)

# Resolution
RESOLUTION_4X4 = const(16)
RESOLUTION_8X8 = const(64)

# Target order
TARGET_ORDER_CLOSEST = const(1)
TARGET_ORDER_STRONGEST = const(2)

# Ranging mode
RANGING_MODE_CONTINUOUS = const(1)
RANGING_MODE_AUTONOMOUS = const(3)

# Power mode
POWER_MODE_SLEEP = const(0)
POWER_MODE_WAKEUP = const(1)

# Detection threshold measurements
MEASURE_DISTANCE = const(1)
MEASURE_SIGNAL = const(2)
MEASURE_SIGMA = const(4)
MEASURE_AMBIENT = const(8)
MEASURE_TARGETS = const(9)
MEASURE_STATUS = const(12)
MEASURE_SPADS = const(13)
MEASURE_MOTION = const(19)

# Detection threshold windows
WINDOW_IN = const(0)
WINDOW_OUT = const(1)
WINDOW_LTE_MIN = const(2)
WINDOW_GT_MAX = const(3)
WINDOW_EQ_MIN = const(4)
WINDOW_NE_MIN = const(5)

# Detection threshold operations
OPERATION_OR = const(0)
OPERATION_AND = const(2)

_THRESH_SCALE = {
    MEASURE_DISTANCE: 4,
    MEASURE_SIGNAL: 2048,
    MEASURE_SIGMA: 128,
    MEASURE_AMBIENT: 2048,
    MEASURE_SPADS: 256,
    MEASURE_MOTION: 65535,
}

_RANGING_OUTPUTS = (
    0x0000000D,  # start
    0x54B400C0,  # metadata
    0x54C00040,  # common data
    0x54D00104,  # ambient per spad
    0x55D00404,  # spads enabled
    0xCF7C0401,  # targets detected
    0xCFBC0404,  # signal per spad
    0xD2BC0402,  # range sigma
    0xD33C0402,  # distance
    0xD43C0401,  # reflectance
    0xD47C0401,  # target status
    0xCC5008C0,  # motion indicator
)
_RANGING_ENABLES = (0x00000FFF, 0x00000000, 0x00000000, 0xC0000000)

_XTALK_OUTPUTS = (
    0x0000000D,
    0x54000040,
    0x9FD800C0,
    0x9FE40140,
    0x9FF80040,
    0x9FFC0404,
    0xA0FC0100,
    0xA10C0100,
    0xA11C00C0,
    0xA1280902,
    0xA2480040,
    0xA24C0081,
    0xA2540081,
    0xA25C0081,
    0xA2640081,
    0xA26C0084,
    0xA28C0082,
)
_XTALK_ENABLES = (0x0001FFFF, 0x00000000, 0x00000000, 0xC0000000)

_REBOOT_SEQ = (
    (0x000C, 0x01),
    (0x0101, 0x00),
    (0x0102, 0x00),
    (0x010A, 0x01),
    (0x4002, 0x01),
    (0x4002, 0x00),
    (0x010A, 0x03),
    (0x0103, 0x01),
    (0x000C, 0x00),
    (0x000F, 0x43),
)
_POWER_ON_SEQ = (
    (0x0101, 0x00),
    (0x0102, 0x00),
    (0x010A, 0x01),
    (0x4002, 0x01),
    (0x4002, 0x00),
    (0x010A, 0x03),
    (0x0103, 0x01),
    (0x400F, 0x00),
    (0x021A, 0x43),
    (0x021A, 0x03),
    (0x021A, 0x01),
    (0x021A, 0x00),
    (0x0219, 0x00),
    (0x021B, 0x00),
)
_MCU_RESET_SEQ = (
    (0x0114, 0x00),
    (0x0115, 0x00),
    (0x0116, 0x42),
    (0x0117, 0x00),
    (0x000B, 0x00),
)


def _swap(buf, start=0, end=None):
    # Reverse the byte order of every 32-bit word. The firmware is big endian,
    # the driver structures are little endian.
    if end is None:
        end = len(buf)
    for i in range(start, end, 4):
        buf[i], buf[i + 1], buf[i + 2], buf[i + 3] = buf[i + 3], buf[i + 2], buf[i + 1], buf[i]


def _tdiv(value, divisor):
    # Integer division truncating toward zero, like C
    return -(-value // divisor) if value < 0 else value // divisor


def _bin_4x4(grid, unsigned):
    # Average each 2x2 block of an 8x8 grid into the first 16 entries, in place.
    # Unsigned sums wrap at 32 bits like the uint32_t math in the ST driver.
    for j in range(4):
        for i in range(4):
            k = 2 * i + 16 * j
            total = grid[k] + grid[k + 1] + grid[k + 8] + grid[k + 9]
            grid[i + 4 * j] = (total & 0xFFFFFFFF) // 4 if unsigned else _tdiv(total, 4)
    for k in range(16, 64):
        grid[k] = 0


class DetectionThreshold:
    """A single detection threshold (checker) for one zone.

    :param int zone: Zone the threshold applies to, 0-15 in 4x4 mode or 0-63 in 8x8 mode.
    :param int measurement: Measurement to check, one of the ``MEASURE_*`` constants.
    :param int window: Window type, one of the ``WINDOW_*`` constants.
    :param int low: Low threshold, in the units of the measurement.
    :param int high: High threshold, in the units of the measurement.
    :param int operation: ``OPERATION_OR`` or ``OPERATION_AND``. The first threshold
        of a zone must use ``OPERATION_OR``.
    """

    def __init__(  # noqa: PLR0917, PLR0913
        self,
        zone: int,
        measurement: int,
        window: int,
        low: int = 0,
        high: int = 0,
        operation: int = OPERATION_OR,
    ) -> None:
        self.zone = zone
        self.measurement = measurement
        self.window = window
        self.low = low
        self.high = high
        self.operation = operation


class MotionIndicatorData:
    """Motion indicator results from one frame of ranging data.

    :param int global_indicator_1: First global motion indicator
    :param int global_indicator_2: Second global motion indicator
    :param int status: Motion indicator status
    :param int detected_aggregates: Number of aggregates where motion was detected
    :param int aggregates: Total number of aggregates
    :param list motion: Motion intensity of each of the 32 aggregates
    """

    def __init__(  # noqa: PLR0917, PLR0913
        self,
        global_indicator_1: int,
        global_indicator_2: int,
        status: int,
        detected_aggregates: int,
        aggregates: int,
        motion: List[int],
    ) -> None:
        self.global_indicator_1 = global_indicator_1
        self.global_indicator_2 = global_indicator_2
        self.status = status
        self.detected_aggregates = detected_aggregates
        self.aggregates = aggregates
        self.motion = motion


class RangingData:
    """One frame of ranging results from the VL53L7CX. Each list has one entry
    per zone (16 or 64), in row-major order.

    :param list distance: Distance to target per zone in millimeters
    :param list target_status: Measurement status per zone. 5 and 9 are valid
        measurements, 255 means no target was detected.
    :param list range_sigma: Estimated ranging noise per zone in millimeters
    :param int temperature: Silicon temperature in degrees Celsius
    :param list ambient_per_spad: Ambient noise per zone in kcps/SPAD
    :param list targets_detected: Number of targets detected per zone
    :param list spads_enabled: Number of SPADs enabled per zone
    :param list signal_per_spad: Signal returned per zone in kcps/SPAD
    :param list reflectance: Estimated target reflectance per zone in percent
    :param MotionIndicatorData motion_indicator: Motion indicator results
    """

    def __init__(  # noqa: PLR0913
        self,
        distance: List[int],
        target_status: List[int],
        range_sigma: List[int],
        temperature: int,
        *,
        ambient_per_spad: Optional[List[int]] = None,
        targets_detected: Optional[List[int]] = None,
        spads_enabled: Optional[List[int]] = None,
        signal_per_spad: Optional[List[int]] = None,
        reflectance: Optional[List[int]] = None,
        motion_indicator: Optional[MotionIndicatorData] = None,
    ) -> None:
        self.distance = distance
        self.target_status = target_status
        self.range_sigma = range_sigma
        self.temperature = temperature
        self.ambient_per_spad = ambient_per_spad
        self.targets_detected = targets_detected
        self.spads_enabled = spads_enabled
        self.signal_per_spad = signal_per_spad
        self.reflectance = reflectance
        self.motion_indicator = motion_indicator


class VL53L7CX:  # noqa: PLR0904
    """Driver for the VL53L7CX 8x8 Time-of-Flight sensor.

    Initialization uploads about 84KB of firmware, so it takes a few seconds.

    :param ~busio.I2C i2c: The I2C bus the sensor is connected to
    :param int address: The I2C address of the sensor. Defaults to 0x29.
    :param str firmware_path: Path to a firmware file. Defaults to the
        ``vl53l7cx_firmware.bin`` installed with this library.
    """

    _page = UnaryStruct(_PAGE, "B")
    _device_id = ROUnaryStruct(_DEVICE_ID, "B")
    _revision_id = ROUnaryStruct(_REVISION_ID, "B")
    _i2c_addr = UnaryStruct(_I2C_ADDR, "B")
    _go2_status0 = ROUnaryStruct(_GO2_STATUS0, "B")
    _go2_status1 = ROUnaryStruct(_GO2_STATUS1, "B")
    _pwr_ctrl = UnaryStruct(_PWR_CTRL, "B")

    def __init__(
        self,
        i2c: I2C,
        address: int = _DEFAULT_ADDR,
        firmware_path: Optional[str] = None,
    ) -> None:
        self._i2c = i2c
        self.register_accessor = I2CRegisterAccessor(
            I2CDevice(i2c, address), address_width=2, lsb_first=False
        )
        if firmware_path is None:
            folder = __file__.replace("\\", "/").rsplit("/", 1)[0]
            firmware_path = f"{folder}/vl53l7cx_firmware.bin"
        self._fw_path = firmware_path
        self._byte = bytearray(1)
        self._status = bytearray(4)
        self._offset_data = bytearray(_OFFSET_SIZE)
        self._xtalk_data = bytearray(_XTALK_SIZE)
        self._frame = None
        self._data_read_size = 0
        self._streamcount = 255
        self._motion_cfg = None
        self._motion_resolution = None
        self._motion_distance = (400, 1500)

        self._page = 0x00
        found = self._device_id == 0xF0 and self._revision_id == 0x02
        self._page = 0x02
        if not found:
            raise RuntimeError("Failed to find VL53L7CX - check your wiring!")
        self._init_sensor()

    def _read(self, register, buf):
        self.register_accessor.read_register(register, buf)

    def _write(self, register, buf):
        self.register_accessor.write_register(register, buf)

    def _wr(self, register, value):
        self._byte[0] = value
        self._write(register, self._byte)

    def _wr_seq(self, sequence):
        for register, value in sequence:
            self._wr(register, value)

    def _blob(self, offset, size):
        buf = bytearray(size)
        with open(self._fw_path, "rb") as blob:
            blob.seek(offset)
            blob.readinto(buf)
        return buf

    def _poll(self, size, pos, register, mask, expected):
        buf = self._status
        view = memoryview(buf)[:size]
        for _ in range(200):
            self._read(register, view)
            time.sleep(0.01)
            if size >= 4 and buf[2] >= 0x7F:
                raise RuntimeError(f"VL53L7CX MCU error 0x{buf[2]:02X}")
            if buf[pos] & mask == expected:
                return
        raise TimeoutError("Timed out waiting for VL53L7CX")

    def _dci_read(self, index, size):
        cmd = struct.pack(">HHII", index, size << 4, 0x0F, 0x00020008)
        self._write(_CMD_END - 11, cmd)
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)
        buf = bytearray(size + 12)
        self._read(_CMD_START, buf)
        _swap(buf)
        return buf[4 : 4 + size]

    def _dci_write(self, index, data):
        size = len(data)
        buf = bytearray(size + 12)
        struct.pack_into(">HH", buf, 0, index, size << 4)
        buf[4 : 4 + size] = data
        _swap(buf, 4, 4 + size)
        struct.pack_into(">IHH", buf, size + 4, 0x0F, 0x0501, size + 8)
        self._write(_CMD_END - size - 11, buf)
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)

    def _dci_replace(self, index, size, pos, data):
        buf = self._dci_read(index, size)
        buf[pos : pos + len(data)] = data
        self._dci_write(index, buf)

    def _init_sensor(self):  # noqa: PLR0915
        # Software reboot
        self._wr_seq(((_PAGE, 0x00), (_PWR_CTRL, 0x04), (0x000F, 0x40), (0x000A, 0x03)))
        _ = self._page
        self._wr_seq(_REBOOT_SEQ)
        time.sleep(0.001)
        self._wr(0x000F, 0x40)
        self._wr(0x000A, 0x01)
        time.sleep(0.1)

        self._page = 0x00
        self._poll(1, 0, _GO2_STATUS0, 0xFF, 0x01)
        self._wr(0x000E, 0x01)
        self._page = 0x02

        self._wr(0x0003, 0x0D)
        self._page = 0x01
        self._poll(1, 0, _MCU_STATUS, 0x10, 0x10)
        self._page = 0x00

        _ = self._page
        self._wr(0x000C, 0x01)

        self._page = 0x00
        self._wr_seq(_POWER_ON_SEQ)

        self._page = 0x00
        _ = self._page
        self._wr(0x000C, 0x00)
        self._page = 0x01
        self._wr(0x0020, 0x07)
        self._wr(0x0020, 0x06)

        self._load_firmware()

        self._page = 0x02
        self._wr(0x0003, 0x0D)
        self._page = 0x01
        self._poll(1, 0, _MCU_STATUS, 0x10, 0x10)
        self._page = 0x00
        _ = self._page
        self._wr(0x000C, 0x01)

        self._page = 0x00
        self._wr_seq(_MCU_RESET_SEQ)
        _ = self._page
        self._wr(0x000C, 0x00)
        self._wr(0x000B, 0x01)
        self._poll_mcu_boot()
        self._page = 0x02

        self._write(_NVM_CMD_WR, self._blob(_BLOB_NVM_CMD, _NVM_CMD_SIZE))
        self._poll(4, 0, _CMD_STATUS, 0xFF, 0x02)
        nvm = bytearray(_NVM_SIZE)
        self._read(_CMD_START, nvm)
        self._offset_data[:] = nvm[:_OFFSET_SIZE]
        self._send_offset_data(RESOLUTION_4X4)

        self._xtalk_data[:] = self._blob(_BLOB_XTALK, _XTALK_SIZE)
        self._send_xtalk_data(RESOLUTION_4X4)

        self._write(_CFG_WR, self._blob(_BLOB_CFG, _CFG_SIZE))
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)

        self._dci_write(_DCI_PIPE_CTRL, b"\x01\x00\x01\x00")
        self._dci_write(_DCI_SINGLE_RANGE, struct.pack("<I", 1))

    def _load_firmware(self):
        chunk = memoryview(bytearray(_FW_CHUNK))
        with open(self._fw_path, "rb") as blob:
            for page, size in ((0x09, 0x8000), (0x0A, 0x8000), (0x0B, 0x5000)):
                self._page = page
                for address in range(0, size, _FW_CHUNK):
                    if blob.readinto(chunk) != _FW_CHUNK:
                        raise RuntimeError("VL53L7CX firmware file is incomplete")
                    self._write(address, chunk)
        self._page = 0x01

    def _poll_mcu_boot(self):
        for _ in range(500):
            status = self._go2_status0
            if status & 0x80:
                error = self._go2_status1
                if error:
                    raise RuntimeError(f"VL53L7CX MCU boot error 0x{error:02X}")
                return
            time.sleep(0.001)
            if status & 0x01:
                return

    def _send_offset_data(self, resolution):
        buf = bytearray(self._offset_data)
        if resolution == RESOLUTION_4X4:
            buf[0x10:0x18] = b"\x0f\x04\x04\x00\x08\x10\x10\x07"
            _swap(buf)
            signal = list(struct.unpack_from("<64I", buf, 0x3C))
            ranges = list(struct.unpack_from("<64h", buf, 0x140))
            _bin_4x4(signal, True)
            _bin_4x4(ranges, False)
            struct.pack_into("<64I", buf, 0x3C, *signal)
            struct.pack_into("<64h", buf, 0x140, *ranges)
            _swap(buf)
        buf[0:480] = buf[8:488]
        buf[480:488] = b"\x00\x00\x00\x0f\x03\x01\x01\xe4"
        self._write(_OFFSET_WR, buf)
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)

    def _send_xtalk_data(self, resolution):
        buf = bytearray(self._xtalk_data)
        if resolution == RESOLUTION_4X4:
            buf[0x08:0x10] = b"\x0f\x04\x04\x17\x08\x10\x10\x07"
            buf[0x20:0x28] = b"\x00\x78\x00\x08\x00\x00\x00\x08"
            _swap(buf)
            signal = list(struct.unpack_from("<64I", buf, 0x34))
            _bin_4x4(signal, True)
            struct.pack_into("<64I", buf, 0x34, *signal)
            _swap(buf)
            buf[0x134:0x138] = b"\xa0\xfc\x01\x00"
            buf[0x78:0x7C] = b"\x00\x00\x00\x00"
        self._write(_XTALK_WR, buf)
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)

    def _program_outputs(self, outputs, enables, resolution):
        outputs = list(outputs)
        size = 0
        for i, header in enumerate(outputs):
            if not enables[i // 32] & (1 << (i % 32)):
                continue
            block_type = header & 0x0F
            if 0x01 <= block_type < 0x0D:
                outputs[i] = (header & 0xFFFF000F) | (resolution << 4)
                size += block_type * resolution
            else:
                size += (header >> 4) & 0xFFF
            size += 4
        size += 24
        self._dci_write(_DCI_OUTPUT_LIST, struct.pack(f"<{len(outputs)}I", *outputs))
        self._dci_write(_DCI_OUTPUT_CFG, struct.pack("<II", size, len(outputs) + 1))
        self._dci_write(_DCI_OUTPUT_EN, struct.pack("<4I", *enables))
        return size

    def start_ranging(self) -> None:
        """Start a ranging session. Resolution determines the size of the return."""
        size = self._program_outputs(_RANGING_OUTPUTS, _RANGING_ENABLES, self.resolution)
        self._data_read_size = size
        self._streamcount = 255
        if self._frame is None or len(self._frame) < size:
            self._frame = bytearray(size)

        self._page = 0x00
        self._pwr_ctrl = 0x05
        self._page = 0x02

        self._write(_CMD_END - 3, b"\x00\x03\x00\x00")
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)

        info = self._dci_read(_DCI_RANGE_INFO, 12)
        if struct.unpack_from("<H", info, 8)[0] != size:
            raise RuntimeError("VL53L7CX ranging data size mismatch")

    def stop_ranging(self) -> None:
        """Stop the current ranging session."""
        buf = self._status
        self._read(_AUTO_STOP, buf)
        timed_out = False
        if struct.unpack("<I", buf)[0] != 0x4FF:
            self._page = 0x00
            self._wr(_MCU_STOP_CFG, 0x16)
            self._wr(_MCU_STOP, 0x01)
            for _ in range(501):
                if self._go2_status0 & 0x80:
                    break
                time.sleep(0.01)
            else:
                timed_out = True

        error = 0
        if self._go2_status0 & 0x80:
            status = self._go2_status1
            if status not in {0x84, 0x85}:
                error = status

        self._page = 0x00
        self._wr(_MCU_STOP, 0x00)
        self._wr(_MCU_STOP_CFG, 0x00)
        self._pwr_ctrl = 0x04
        self._page = 0x02

        if timed_out:
            raise TimeoutError("Timed out stopping VL53L7CX ranging")
        if error:
            raise RuntimeError(f"VL53L7CX stop error 0x{error:02X}")

    @property
    def data_ready(self) -> bool:
        """True when a new frame of ranging data is available."""
        buf = self._status
        self._read(_RANGE_DATA, buf)
        if (
            buf[0] not in {self._streamcount, 0xFF}
            and buf[1] == 0x05
            and buf[2] & 0x05 == 0x05
            and buf[3] & 0x10 == 0x10
        ):
            self._streamcount = buf[0]
            return True
        if buf[3] & 0x80 and buf[2]:
            raise RuntimeError(f"VL53L7CX firmware error 0x{buf[2]:02X}")
        return False

    @property
    def ranging_data(self) -> RangingData:  # noqa: PLR0914, PLR0912
        """Read the latest frame of ranging data. Check `data_ready` first."""
        size = self._data_read_size
        if not size:
            raise RuntimeError("Ranging has not been started")
        buf = memoryview(self._frame)[:size]
        self._read(_RANGE_DATA, buf)
        self._streamcount = buf[0]

        if (buf[11] << 8 | buf[10]) != (buf[size - 1] << 8 | buf[size - 2]):
            raise RuntimeError("VL53L7CX ranging frame is corrupted")

        distance, target_status, range_sigma, targets_detected = [], [], [], []
        ambient, spads, signal, reflectance = [], [], [], []
        motion = MotionIndicatorData(0, 0, 0, 0, 0, [])
        temperature = 0
        i = 16
        while i < size:
            header = struct.unpack_from(">I", buf, i)[0]
            block_type = header & 0x0F
            count = (header >> 4) & 0xFFF
            index = header >> 16
            pos = i + 4
            if index == _IDX_META:
                temp = buf[i + 15]
                temperature = temp - 256 if temp > 127 else temp
            elif index == _IDX_AMBIENT:
                values = struct.unpack_from(f">{count}I", buf, pos)
                ambient = [v // 2048 for v in values]
            elif index == _IDX_SPADS:
                spads = list(struct.unpack_from(f">{count}I", buf, pos))
            elif index == _IDX_NB_TARGET:
                targets_detected = [buf[pos + (j ^ 3)] for j in range(count)]
            elif index == _IDX_SIGNAL:
                values = struct.unpack_from(f">{count}I", buf, pos)
                signal = [v // 2048 for v in values]
            elif index == _IDX_SIGMA:
                values = struct.unpack_from(f">{count}H", buf, pos)
                range_sigma = [values[j ^ 1] // 128 for j in range(count)]
            elif index == _IDX_DISTANCE:
                values = struct.unpack_from(f">{count}h", buf, pos)
                distance = [max(values[j ^ 1], 0) // 4 for j in range(count)]
            elif index == _IDX_REFLECT:
                reflectance = [buf[pos + (j ^ 3)] // 2 for j in range(count)]
            elif index == _IDX_STATUS:
                target_status = [buf[pos + (j ^ 3)] for j in range(count)]
            elif index == _IDX_MOTION:
                indicator_1, indicator_2 = struct.unpack_from(">II", buf, pos)
                values = struct.unpack_from(">32I", buf, pos + 12)
                motion = MotionIndicatorData(
                    indicator_1,
                    indicator_2,
                    buf[pos + 11],
                    buf[pos + 10],
                    buf[pos + 9],
                    [v // 65535 for v in values],
                )
            i = pos + (block_type * count if 0x01 < block_type < 0x0D else count)

        for zone, targets in enumerate(targets_detected):
            if not targets:
                target_status[zone] = 255
        return RangingData(
            distance,
            target_status,
            range_sigma,
            temperature,
            ambient_per_spad=ambient,
            targets_detected=targets_detected,
            spads_enabled=spads,
            signal_per_spad=signal,
            reflectance=reflectance,
            motion_indicator=motion,
        )

    @property
    def resolution(self) -> int:
        """Number of ranging zones, ``RESOLUTION_4X4`` (16) or ``RESOLUTION_8X8`` (64).
        Change this while ranging is stopped."""
        zone = self._dci_read(_DCI_ZONE_CFG, 8)
        return zone[0] * zone[1]

    @resolution.setter
    def resolution(self, value: int) -> None:
        if value not in {RESOLUTION_4X4, RESOLUTION_8X8}:
            raise ValueError("resolution must be RESOLUTION_4X4 or RESOLUTION_8X8")
        is_4x4 = value == RESOLUTION_4X4
        dss = self._dci_read(_DCI_DSS_CFG, 16)
        dss[0x04] = dss[0x06] = 64 if is_4x4 else 16
        dss[0x09] = 4 if is_4x4 else 1
        self._dci_write(_DCI_DSS_CFG, dss)
        zone = self._dci_read(_DCI_ZONE_CFG, 8)
        zone[0x00] = zone[0x01] = 4 if is_4x4 else 8
        zone[0x04] = zone[0x05] = 8 if is_4x4 else 4
        self._dci_write(_DCI_ZONE_CFG, zone)
        self._send_offset_data(value)
        self._send_xtalk_data(value)

    @property
    def ranging_frequency(self) -> int:
        """Ranging frequency in Hz. 1-60Hz at 4x4 resolution, 1-15Hz at 8x8."""
        return self._dci_read(_DCI_FREQ_HZ, 4)[1]

    @ranging_frequency.setter
    def ranging_frequency(self, value: int) -> None:
        if not 1 <= value <= 60:
            raise ValueError("ranging_frequency must be 1-60 Hz")
        self._dci_replace(_DCI_FREQ_HZ, 4, 0x01, bytes((value,)))

    @property
    def integration_time(self) -> int:
        """Integration time in milliseconds, 2-1000ms. Only used in autonomous
        ranging mode."""
        return struct.unpack_from("<I", self._dci_read(_DCI_INT_TIME, 20))[0] // 1000

    @integration_time.setter
    def integration_time(self, value: int) -> None:
        if not 2 <= value <= 1000:
            raise ValueError("integration_time must be 2-1000 ms")
        self._dci_replace(_DCI_INT_TIME, 20, 0x00, struct.pack("<I", value * 1000))

    @property
    def sharpener_percent(self) -> int:
        """Sharpener strength as a percentage, 0-99. Higher values reduce the
        signal bleeding from close targets into neighboring zones."""
        return self._dci_read(_DCI_SHARPENER, 16)[0x0D] * 100 // 255

    @sharpener_percent.setter
    def sharpener_percent(self, value: int) -> None:
        if not 0 <= value <= 99:
            raise ValueError("sharpener_percent must be 0-99")
        self._dci_replace(_DCI_SHARPENER, 16, 0x0D, bytes((value * 255 // 100,)))

    @property
    def target_order(self) -> int:
        """Which target is reported when a zone sees several:
        ``TARGET_ORDER_CLOSEST`` or ``TARGET_ORDER_STRONGEST``."""
        return self._dci_read(_DCI_TARGET_ORDER, 4)[0]

    @target_order.setter
    def target_order(self, value: int) -> None:
        if value not in {TARGET_ORDER_CLOSEST, TARGET_ORDER_STRONGEST}:
            raise ValueError("target_order must be TARGET_ORDER_CLOSEST or TARGET_ORDER_STRONGEST")
        self._dci_replace(_DCI_TARGET_ORDER, 4, 0x00, bytes((value,)))

    @property
    def ranging_mode(self) -> int:
        """``RANGING_MODE_CONTINUOUS`` or ``RANGING_MODE_AUTONOMOUS``. Autonomous mode
        uses `integration_time` and has lower power consumption."""
        if self._dci_read(_DCI_RANGING_MODE, 8)[0x01] == 0x01:
            return RANGING_MODE_CONTINUOUS
        return RANGING_MODE_AUTONOMOUS

    @ranging_mode.setter
    def ranging_mode(self, value: int) -> None:
        if value not in {RANGING_MODE_CONTINUOUS, RANGING_MODE_AUTONOMOUS}:
            raise ValueError(
                "ranging_mode must be RANGING_MODE_CONTINUOUS or RANGING_MODE_AUTONOMOUS"
            )
        continuous = value == RANGING_MODE_CONTINUOUS
        mode = self._dci_read(_DCI_RANGING_MODE, 8)
        mode[0x01] = 0x01 if continuous else 0x03
        mode[0x03] = 0x03 if continuous else 0x02
        self._dci_write(_DCI_RANGING_MODE, mode)
        self._dci_write(_DCI_SINGLE_RANGE, struct.pack("<I", 0 if continuous else 1))

    @property
    def power_mode(self) -> int:
        """``POWER_MODE_WAKEUP`` or ``POWER_MODE_SLEEP``. The sensor keeps its
        configuration while asleep."""
        self._page = 0x00
        try:
            value = self._pwr_ctrl
        finally:
            self._page = 0x02
        if value == 0x04:
            return POWER_MODE_WAKEUP
        if value == 0x02:
            return POWER_MODE_SLEEP
        raise RuntimeError(f"Unknown VL53L7CX power mode 0x{value:02X}")

    @power_mode.setter
    def power_mode(self, value: int) -> None:
        if value not in {POWER_MODE_SLEEP, POWER_MODE_WAKEUP}:
            raise ValueError("power_mode must be POWER_MODE_SLEEP or POWER_MODE_WAKEUP")
        if value == self.power_mode:
            return
        self._page = 0x00
        try:
            self._pwr_ctrl = 0x04 if value == POWER_MODE_WAKEUP else 0x02
            self._poll(1, 0, _GO2_STATUS0, 0x01, value)
        finally:
            self._page = 0x02

    @property
    def address(self) -> int:
        """The 7-bit I2C address of the sensor."""
        return self.register_accessor.i2c_device.device_address

    @address.setter
    def address(self, value: int) -> None:
        if not 0x08 <= value <= 0x77:
            raise ValueError("address must be a 7-bit address from 0x08 to 0x77")
        self._page = 0x00
        self._i2c_addr = value
        self.register_accessor = I2CRegisterAccessor(
            I2CDevice(self._i2c, value), address_width=2, lsb_first=False
        )
        self._page = 0x02

    @property
    def detection_thresholds_enabled(self) -> bool:
        """``True`` when the detection thresholds trigger the interrupt pin."""
        return self._dci_read(_DCI_THRESH_GLOBAL, 8)[0x01] == 0x01

    @detection_thresholds_enabled.setter
    def detection_thresholds_enabled(self, value: bool) -> None:
        self._dci_replace(_DCI_THRESH_GLOBAL, 8, 0x00, bytes((1, 1 if value else 0, 1, 0)))
        self._dci_replace(_DCI_THRESH_CFG, 20, 0x11, bytes((0x04 if value else 0x0C,)))

    @property
    def detection_thresholds(self) -> List[DetectionThreshold]:
        """The programmed detection thresholds"""
        data = self._dci_read(_DCI_THRESH_START, _THRESH_SIZE)
        thresholds = []
        for pos in range(0, _THRESH_SIZE, 12):
            low, high, measurement, window, zone, operation = struct.unpack_from(
                "<iiBBBB", data, pos
            )
            scale = _THRESH_SCALE.get(measurement, 1)
            thresholds.append(
                DetectionThreshold(
                    zone & ~_LAST_THRESHOLD,
                    measurement,
                    window,
                    _tdiv(low, scale),
                    _tdiv(high, scale),
                    operation,
                )
            )
            if zone & _LAST_THRESHOLD:
                break
        return thresholds

    @detection_thresholds.setter
    def detection_thresholds(self, thresholds: Sequence[DetectionThreshold]) -> None:
        if not 1 <= len(thresholds) <= 64:
            raise ValueError("Between 1 and 64 detection thresholds are required")
        data = bytearray(_THRESH_SIZE)
        last = len(thresholds) - 1
        for k, threshold in enumerate(thresholds):
            scale = _THRESH_SCALE.get(threshold.measurement, 1)
            struct.pack_into(
                "<iiBBBB",
                data,
                k * 12,
                threshold.low * scale,
                threshold.high * scale,
                threshold.measurement,
                threshold.window,
                threshold.zone | (_LAST_THRESHOLD if k == last else 0),
                threshold.operation,
            )
        self._dci_write(_DCI_THRESH_VALID, b"\x05" * 8)
        self._dci_write(_DCI_THRESH_START, data)

    def init_motion_indicator(self, resolution: Optional[int] = None) -> None:
        """Load the motion indicator defaults, watching for motion from 400mm to
        1500mm. Called automatically the first time a motion setting is changed.

        :param int resolution: ``RESOLUTION_4X4`` or ``RESOLUTION_8X8``. Defaults
            to the current `resolution`.
        """
        cfg = bytearray(_MOTION_CFG_SIZE)
        struct.pack_into(
            "<iIII12B", cfg, 0, 13633, 2883584, 0, 0, 6, 2, 4, 9, 16, 16, 1, 8, 0, 0, 0, 0
        )
        self._motion_cfg = cfg
        self._motion_distance = (400, 1500)
        self.motion_resolution = self.resolution if resolution is None else resolution

    def _motion_config(self):
        if self._motion_cfg is None:
            self.init_motion_indicator()
        return self._motion_cfg

    @property
    def motion_resolution(self) -> Optional[int]:
        """Zone layout used by the motion indicator, ``RESOLUTION_4X4`` or
        ``RESOLUTION_8X8``. Keep it matched to `resolution`. ``None`` until the
        motion indicator is initialized."""
        return self._motion_resolution

    @motion_resolution.setter
    def motion_resolution(self, value: int) -> None:
        if value not in {RESOLUTION_4X4, RESOLUTION_8X8}:
            raise ValueError("motion_resolution must be RESOLUTION_4X4 or RESOLUTION_8X8")
        cfg = self._motion_config()
        if value == RESOLUTION_4X4:
            zone_map = [i if i < 16 else -1 for i in range(64)]
        else:
            zone_map = [(i % 8) // 2 + 4 * (i // 16) for i in range(64)]
        struct.pack_into("<64b", cfg, 28, *zone_map)
        self._motion_resolution = value
        self._dci_write(_DCI_MOTION_CFG, cfg)

    @property
    def motion_distance(self) -> Tuple[int, int]:
        """``(min, max)`` distance in mm watched by the motion indicator. Both
        must be within 400-4000mm and no more than 1500mm apart."""
        return self._motion_distance

    @motion_distance.setter
    def motion_distance(self, value: Tuple[int, int]) -> None:
        low, high = value
        if not 400 <= low <= high <= 4000 or high - low > 1500:
            raise ValueError("motion_distance must be within 400-4000mm, at most 1500mm apart")
        cfg = self._motion_config()
        struct.pack_into("<i", cfg, 0, int((low / 37.5348 - 4.0) * 2048.5))
        cfg[19] = int(((high - low) / 10.0 + 30.02784) / 15.01392 + 0.5)
        self._motion_distance = (low, high)
        self._dci_write(_DCI_MOTION_CFG, cfg)

    def calibrate_xtalk(
        self, reflectance_percent: int = 3, samples: int = 4, distance: int = 600
    ) -> None:
        """Calibrate crosstalk from a cover glass. Place a target of known
        reflectance at a known distance, filling the full field of view, and
        stop ranging before calling. Settings are restored afterwards.

        :param int reflectance_percent: Target reflectance, 1-99%. ST recommends 3%.
        :param int samples: Number of samples, 1-16. More is slower but more accurate.
        :param int distance: Target distance in millimeters, 600-3000mm.
        """
        if not 1 <= reflectance_percent <= 99:
            raise ValueError("reflectance_percent must be 1-99")
        if not 1 <= samples <= 16:
            raise ValueError("samples must be 1-16")
        if not 600 <= distance <= 3000:
            raise ValueError("distance must be 600-3000")

        resolution = self.resolution
        frequency = self.ranging_frequency
        integration_time = self.integration_time
        sharpener = self.sharpener_percent
        target_order = self.target_order
        margin = self.xtalk_margin
        ranging_mode = self.ranging_mode

        self.resolution = RESOLUTION_8X8
        self._write(_CAL_XTALK_WR, self._blob(_BLOB_CAL_XTALK, _CAL_XTALK_SIZE))
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)
        self._dci_replace(_DCI_CAL_CFG, 8, 0x00, struct.pack("<H", distance * 4))
        self._dci_replace(_DCI_CAL_CFG, 8, 0x02, struct.pack("<H", reflectance_percent * 16))
        self._dci_replace(_DCI_CAL_CFG, 8, 0x04, bytes((samples,)))
        self._program_outputs(_XTALK_OUTPUTS, _XTALK_ENABLES, self.resolution)

        self._write(_CMD_END - 3, b"\x00\x03\x00\x00")
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)

        timed_out = True
        for _ in range(401):
            self._read(_RANGE_DATA, self._status)
            if self._status[0] != 0xFF:
                timed_out = False
                break
            time.sleep(0.05)

        self._xtalk_data[:] = self._read_xtalk_buffer()

        self._write(_CFG_WR, self._blob(_BLOB_CFG, _CFG_SIZE))
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)
        self.resolution = resolution
        self.ranging_frequency = frequency
        self.integration_time = integration_time
        self.sharpener_percent = sharpener
        self.target_order = target_order
        self.xtalk_margin = margin
        self.ranging_mode = ranging_mode

        if timed_out:
            raise TimeoutError("Timed out waiting for VL53L7CX xtalk calibration")

    def _read_xtalk_buffer(self):
        self._write(_GET_XTALK_WR, self._blob(_BLOB_GET_XTALK, _GET_XTALK_SIZE))
        self._poll(4, 1, _CMD_STATUS, 0xFF, 0x03)
        buf = bytearray(_XTALK_SIZE + 4)
        self._read(_CMD_START, buf)
        data = bytearray(_XTALK_SIZE)
        data[: _XTALK_SIZE - 8] = buf[8:_XTALK_SIZE]
        data[_XTALK_SIZE - 8 :] = b"\x00\x00\x00\x0f\x00\x01\x03\x04"
        return data

    @property
    def xtalk_data(self) -> bytearray:
        """The 776 byte crosstalk calibration buffer. Save it after
        `calibrate_xtalk` and assign it back later to restore the calibration
        without repeating it."""
        resolution = self.resolution
        self.resolution = RESOLUTION_8X8
        data = self._read_xtalk_buffer()
        self.resolution = resolution
        return data

    @xtalk_data.setter
    def xtalk_data(self, data: bytearray) -> None:
        if len(data) != _XTALK_SIZE:
            raise ValueError("xtalk_data must be 776 bytes")
        resolution = self.resolution
        self._xtalk_data[:] = data
        self.resolution = resolution

    @property
    def xtalk_margin(self) -> int:
        """Crosstalk margin in kcps/SPAD, 0-10000. Raise it to avoid false
        detections after calibration. Defaults to 50."""
        return struct.unpack_from("<I", self._dci_read(_DCI_XTALK_CFG, 16))[0] // 2048

    @xtalk_margin.setter
    def xtalk_margin(self, value: int) -> None:
        if not 0 <= value <= 10000:
            raise ValueError("xtalk_margin must be 0-10000")
        self._dci_replace(_DCI_XTALK_CFG, 16, 0x00, struct.pack("<I", value * 2048))

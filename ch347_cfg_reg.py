""" Usage examples (run from this script's directory):
   python ch347_cfg_reg.py                         # Run the configured channel once.
   python ch347_cfg_reg.py --retry 5               # Single channel, up to 5 total attempts.
   python ch347_cfg_reg.py --exc_interval 1 --retry 5
       Sweep channels 2, 4, ..., 80; wait 1 second between successful rounds.
   python ch347_cfg_reg.py --manual_interval --retry 5
       Sweep channels; press Enter to advance after each successful round.
   python ch347_cfg_reg.py custom_commands.txt --retry 5
 --retry N includes the first attempt (N must be >= 1). Default: one attempt.
 Each retry immediately reloads and replays the entire configuration for the
 same channel, reopening CH347. Advance only on success; stop on exhaustion:
   TEST FAILED: All Retry Failed.
"""

import ctypes
import argparse
import math
import re
import shlex
import time
from ctypes import (
    c_ubyte,
    c_ushort,
    c_ulong,
    c_void_p,
    c_long,
    POINTER,
    Structure,
    byref,
)
from pathlib import Path
from typing import NamedTuple


# ============================================================
# CH347 configuration
# ============================================================

DEV_INDEX = 0
TIMEOUT_VAL = 2000
DEBUG_LOG_FALG = 1

# CH347 CS selection:
# 0x80 -> enable CS1
# 0x81 -> enable CS2
CS1 = 0x80

sclk_dict = {0 : "60 MHz", 
             1 : "30 MHz",
             2 : "15 MHz",
             3 : "7.5 MHz",
             4 : "3.75 MHz",
             5 : "1.875 MHz",
             6 : "937.5 kHz",
             7 : "468.75 kHz"}

# ============================================================
# CH347 SPI configuration structure
# ============================================================

class SPI_CONFIG(Structure):
    _fields_ = [
        ("iMode", c_ubyte),
        ("iClock", c_ubyte),
        ("iByteOrder", c_ubyte),
        ("iSpiWriteReadInterval", c_ushort),
        ("iSpiOutDefaultData", c_ubyte),
        ("iChipSelect", c_ulong),
        ("CS1Polarity", c_ubyte),
        ("CS2Polarity", c_ubyte),
        ("iIsAutoDeativeCS", c_ushort),
        ("iActiveDelay", c_ushort),
        ("iDelayDeactive", c_ulong),
    ]


# ============================================================
# CH347 driver
# ============================================================

class CH347SPI:
    def __init__(self, dll_path=None, dev_index=DEV_INDEX):

        self.dev_index = dev_index

        if dll_path is None:
            dll_path = Path(__file__).resolve().parent / "CH347DLLA64.DLL"

        dll_path = Path(dll_path)

        if not dll_path.exists():
            raise FileNotFoundError(
                f"CH347 DLL not found:\n{dll_path}"
            )

        print(f"Loading DLL: {dll_path}")

        self.dll = ctypes.WinDLL(str(dll_path))

        # --------------------------------------------------------
        # Function prototypes
        # --------------------------------------------------------

        self.dll.CH347OpenDevice.argtypes = [
            c_ulong
        ]
        self.dll.CH347OpenDevice.restype = c_long

        self.dll.CH347CloseDevice.argtypes = [
            c_ulong
        ]
        self.dll.CH347CloseDevice.restype = None

        self.dll.CH347SPI_Init.argtypes = [
            c_ulong,
            POINTER(SPI_CONFIG)
        ]
        self.dll.CH347SPI_Init.restype = c_long

        self.dll.CH347SPI_WriteRead.argtypes = [
            c_ulong,
            c_ulong,
            c_ulong,
            c_void_p
        ]
        self.dll.CH347SPI_WriteRead.restype = c_long

        # --------------------------------------------------------
        # Open device
        # --------------------------------------------------------

        ret = self.dll.CH347OpenDevice(self.dev_index)

        if ret == -1:
            raise RuntimeError(
                f"CH347OpenDevice({self.dev_index}) failed"
            )

        print(f"CH347 device {self.dev_index} opened")

        # --------------------------------------------------------
        # SPI configuration
        # --------------------------------------------------------

        cfg = SPI_CONFIG()

        # Proxima:
        # SPI Mode 0
        cfg.iMode = 0

        # CH347 clock:
        #
        # 0 = 60 MHz
        # 1 = 30 MHz
        # 2 = 15 MHz
        # 3 = 7.5 MHz
        # 4 = 3.75 MHz
        # 5 = 1.875 MHz
        # 6 = 937.5 kHz
        # 7 = 468.75 kHz
        #
        # First test with 1.875 MHz
        cfg.iClock = 5

        # MSB first
        cfg.iByteOrder = 1

        # No extra interval
        cfg.iSpiWriteReadInterval = 0

        # During read, output FF on MOSI
        cfg.iSpiOutDefaultData = 0xFF

        # Enable CS1
        cfg.iChipSelect = CS1

        # CS active low
        cfg.CS1Polarity = 0
        cfg.CS2Polarity = 0

        # Automatically deassert CS after transaction
        cfg.iIsAutoDeativeCS = 1

        # No additional CS delay for first test
        cfg.iActiveDelay = 0
        cfg.iDelayDeactive = 0

        ret = self.dll.CH347SPI_Init(
            self.dev_index,
            byref(cfg)
        )

        if ret == 0:
            self.close()
            raise RuntimeError("CH347SPI_Init failed")

        print("SPI initialized")
        print("  Mode       = %d" %(cfg.iMode))
        print("  Clock      = %s" %(sclk_dict[cfg.iClock]))
        print("  Bit order  = MSB")
        print("  CS         = CS1")
        print()

    # ========================================================
    # Full duplex SPI transfer
    # ========================================================

    def transfer(self, tx: bytes) -> bytes:

        if not isinstance(tx, (bytes, bytearray)):
            raise TypeError("tx must be bytes or bytearray")

        if len(tx) == 0:
            return b""

        # ctypes buffer
        buf = (c_ubyte * len(tx))(*tx)

        ret = self.dll.CH347SPI_WriteRead(
            self.dev_index,
            CS1,
            len(tx),
            ctypes.cast(buf, c_void_p)
        )

        if ret == 0:
            raise RuntimeError(
                "CH347SPI_WriteRead failed"
            )

        # IMPORTANT:
        # The buffer contains the MISO data after WriteRead.
        return bytes(buf)

    # ========================================================
    # Close
    # ========================================================

    def close(self):

        if self.dll is not None:
            self.dll.CH347CloseDevice(self.dev_index)
            self.dll = None
            print("CH347 closed")


# ============================================================
# Proxima SPI protocol
# ============================================================

def build_frame(
    addr: int,
    data: int,
    write: bool,
    width: int = 32
) -> bytes:
    """
    Proxima SPI frame:

        A[15:0]
        1011
        DATA[31:0]
        W[3:0]

    Total:
        16 + 4 + 32 + 4 = 56 bits = 7 bytes

    W[3]:
        1 = write
        0 = read/no-write

    W[1:0]:
        00 = 8 bit
        01 = 16 bit
        10 = 24 bit
        11 = 32 bit
    """

    if not (0 <= addr <= 0xFFFF):
        raise ValueError("addr must be 16-bit")

    if not (0 <= data <= 0xFFFFFFFF):
        raise ValueError("data must be 32-bit")

    width_code = {
        8:  0b00,
        16: 0b01,
        24: 0b10,
        32: 0b11,
    }

    if width not in width_code:
        raise ValueError(
            "width must be 8, 16, 24 or 32"
        )

    w = (
        ((1 if write else 0) << 3)
        | width_code[width]
    )

    frame = (
        ((addr & 0xFFFF) << 40)
        | (0xB << 36)
        | ((data & 0xFFFFFFFF) << 4)
        | w
    )

    return frame.to_bytes(
        7,
        byteorder="big"
    )


def parse_rx_data(rx: bytes) -> int:
    """
    Extract DATA[31:0] from the 56-bit received SPI frame.
    """

    if len(rx) != 7:
        raise ValueError(
            f"Expected 7 bytes, got {len(rx)}"
        )

    value = int.from_bytes(
        rx,
        byteorder="big"
    )

    data = (
        value >> 4
    ) & 0xFFFFFFFF

    return data


# ============================================================
# Proxima register access
# ============================================================

class ProximaSPI:

    def __init__(self, dll_path=None):

        self.spi = CH347SPI(
            dll_path=dll_path
        )

    def write_reg(
        self,
        addr: int,
        value: int,
        width: int = 32,
    ) -> int:

        if width not in (8, 16, 24, 32):
            raise ValueError(
                "width must be 8, 16, 24 or 32"
            )

        max_value = (1 << width) - 1
        if not (0 <= value <= max_value):
            raise ValueError(
                f"value must fit in {width} bits"
            )

        tx = build_frame(
            addr=addr,
            data=value,
            write=True,
            width=width
        )

        if DEBUG_LOG_FALG:
            print(
                f"WRITE{width:<2} addr=0x{addr:04X} "
                f"data=0x{value:0{width // 4}X}"
            )

            print(
                "  TX:",
                tx.hex(" ")
            )


        rx = self.spi.transfer(tx)

        if DEBUG_LOG_FALG:
            print(
                "  RX:",
                rx.hex(" ")
            )

        old_value = parse_rx_data(rx) & max_value

        if DEBUG_LOG_FALG:
            print(
                f"  OLD = 0x{old_value:0{width // 4}X}"
            )

        return old_value

    def read_reg(
        self,
        addr: int,
        width: int = 32,
    ) -> int:

        if width not in (8, 16, 24, 32):
            raise ValueError(
                "width must be 8, 16, 24 or 32"
            )

        tx = build_frame(
            addr=addr,
            data=0,
            write=False,
            width=width
        )

        if DEBUG_LOG_FALG:
            print(
                f"READ{width:<3} addr=0x{addr:04X}"
            )

            print(
                "  TX:",
                tx.hex(" ")
            )

        rx = self.spi.transfer(tx)

        if DEBUG_LOG_FALG:
            print(
                "  RX:",
                rx.hex(" ")
            )

        value = parse_rx_data(rx) & ((1 << width) - 1)

        if DEBUG_LOG_FALG:
            print(
                f"  DATA = 0x{value:0{width // 4}X}"
            )

        return value

    def write_reg32(
        self,
        addr: int,
        value: int
    ) -> int:
        return self.write_reg(addr, value, width=32)

    def set_bits(self, addr: int, high: int, low: int, value: int) -> int:
        """Read a 32-bit register, replace the selected field, and write back."""
        if not (0 <= addr <= 0xFFFF):
            raise ValueError("address must be a 16-bit value")
        _validate_bit_field(high, low, value)
        mask = ((1 << (high - low + 1)) - 1) << low
        old_value = self.read_reg32(addr)
        new_value = (old_value & ~mask) | (value << low)
        print(
            f"SETBITS addr=0x{addr:04X} bits=[{high}:{low}] "
            f"value=0x{value:X} old=0x{old_value:08X} new=0x{new_value:08X}"
        )
        self.write_reg32(addr, new_value)
        return new_value

    def set_bit_list(self, addr: int, bits: tuple, values: tuple) -> int:
        """Replace discrete bits with one 32-bit read and one write."""
        if not (0 <= addr <= 0xFFFF):
            raise ValueError("address must be a 16-bit value")
        _validate_bit_list(bits, values)
        mask = sum(1 << bit for bit in bits)
        field_value = sum(value << bit for bit, value in zip(bits, values))
        old_value = self.read_reg32(addr)
        new_value = (old_value & ~mask) | field_value
        print(
            f"SETBITS addr=0x{addr:04X} bits={bits} values={values} "
            f"old=0x{old_value:08X} new=0x{new_value:08X}"
        )
        self.write_reg32(addr, new_value)
        return new_value

    def read_reg32(
        self,
        addr: int
    ) -> int:
        return self.read_reg(addr, width=32)

    def close(self):
        self.spi.close()



# ============================================================
# Calibration: proxima寄存器配置.docx V1.1 (2026-08-17)
# LP equations: Proxima射频使用说明v11(1).pdf section 6.1.
# No GPIO operations: external TX_EN/RX_EN/TX_RAMP MUST stay low.
# ============================================================

def _cal_check(dev, addr, expected, mask=0xFFFFFFFF):
    actual = dev.read_reg32(addr)
    if (actual & mask) != (expected & mask):
        raise RuntimeError(
            f"Calibration readback failed: addr=0x{addr:04X} "
            f"expected=0x{expected:08X} actual=0x{actual:08X} mask=0x{mask:08X}"
        )
    return actual


def _cal_set(dev, addr, high, low, value):
    dev.set_bits(addr, high, low, value)
    _cal_check(dev, addr, value << low, ((1 << (high-low+1))-1) << low)


def _cal_poll(dev, addr, expected, mask, timeout_ms, label):
    deadline = time.monotonic() + timeout_ms / 1000.0
    while True:
        actual = dev.read_reg32(addr)
        if (actual & mask) == (expected & mask):
            return actual
        if time.monotonic() >= deadline:
            raise RuntimeError(
                f"{label} timeout ({timeout_ms} ms): addr=0x{addr:04X} "
                f"actual=0x{actual:08X} expected=0x{expected:08X} mask=0x{mask:08X}"
            )
        time.sleep(0.001)


def clear_cal_mem(dev):
    # Explicitly clear all 64 CH slots and all 16 DC slots, then verify.
    # Keep PLLIDLE/manual while initializing memories.
    _cal_set(dev, 0x3004, 8, 4, 0x14)
    for base, count, mask in ((0x3200, 64, 0x7FFFFFFF), (0x3100, 16, 0xFFFF)):
        for index in range(count):
            dev.write_reg32(base + index * 4, 0)
        for index in range(count):
            _cal_check(dev, base + index * 4, 0, mask)
    dev.calibration_results = {}
    print("Calibration memories cleared and verified")


def _cal_failure_snapshot(dev, label):
    """Read the failure scene BEFORE cleanup; never change calibration fields."""
    print(f"CAL FAILURE SNAPSHOT BEGIN: {label}")
    values = {}
    for addr in (0x1020, 0x100C, 0x1028, 0x3004, 0x3030, 0x3080,
                 0x3088, 0x3090, 0x3094, 0x3098, 0x309C,
                 0x30A0, 0x30A4, 0x30A8, 0x30AC):
        try:
            value = dev.read_reg32(addr)
            values[addr] = value
            print(f"CAL SNAPSHOT 0x{addr:04X}=0x{value:08X}")
        except Exception as error:
            print(f"CAL SNAPSHOT 0x{addr:04X} READ FAILED: {error}")
    if 0x3004 in values:
        print(f"CAL FSM state=0x{(values[0x3004] >> 16) & 15:X}, manual={(values[0x3004] >> 8) & 1}")
    if 0x3090 in values:
        print(f"CAL AFC done={(values[0x3090] >> 25) & 1}, PLL lock={(values[0x3090] >> 24) & 1}")
    if 0x3098 in values:
        print(f"CAL fixed-data overrides SDM={(values[0x3098] >> 31) & 1}, DAC={(values[0x3098] >> 9) & 1} (both must be 0 during AFC2)")
    if 0x3080 in values:
        print(f"CAL loop manual={(values[0x3080] >> 22) & 1}, open-loop request={(values[0x3080] >> 23) & 1}")
    if 0x3088 in values:
        print(f"CAL count_time_code={(values[0x3088] >> 11) & 3}")
    if 0x309C in values:
        print(f"CAL kdacvco register-select={(values[0x309C] >> 25) & 1}, manualh={(values[0x309C] >> 24) & 1}")
    # One further pair can reveal counters still being updated after the error.
    for attempt in range(2):
        try:
            n1 = dev.read_reg32(0x30A0) & 0x1FFFFFF
            n2 = dev.read_reg32(0x30A4) & 0x1FFFFFF
            print(f"CAL COUNTERS repeat={attempt+1}: N1={n1}, N2={n2}, delta={n2-n1}")
        except Exception as error:
            print(f"CAL COUNTERS READ FAILED: {error}")
            break
    print("CAL FAILURE SNAPSHOT END")


def calculate_afc_parameters(n1, n2, tx_data1, tx_data2, count_code):
    # DOCX firmware formula; equivalent to PDF 6.2 at 32 MHz reference.
    from fractions import Fraction
    if not (0 <= count_code <= 3 and 0 <= n1 < (1 << 25) and 0 <= n2 < (1 << 25)):
        raise RuntimeError("Invalid AFC2 counter/count-time data")
    if not (0 <= tx_data1 < tx_data2 <= 511) or n2 <= n1:
        raise RuntimeError(f"Invalid AFC2 result: N1={n1}, N2={n2}, TX1={tx_data1}, TX2={tx_data2}")
    kdac = Fraction(4 * 15625 * (n2-n1), 16 * (tx_data2-tx_data1) * (1 << count_code))
    # afc_a=128, afc_b=384, tref=4, exactly as in the DOCX.
    gain = int(Fraction(16384 * 1000000, 384-128) / kdac)
    offset = int(256 - Fraction(500000 + 1000000 * 128 // (384-128), 1) / kdac)
    if not (1 <= gain <= 0x7FFF and -256 <= offset <= 255):
        raise RuntimeError(f"AFC2 result out of range: gain={gain}, signed_offset={offset}, Kdacvco={float(kdac)}")
    return gain, offset & 0x1FF, offset, float(kdac)

def drv_ceres_dc_calibration(dev, timeout_ms=TIMEOUT_VAL):
    """Port svn3483 drv_ceres_dc_calibration to Proxima by field meaning.

    DSL: drv_ceres_dc_calibration [timeout_ms] (per polling stage).
    Proxima has no Ceres CALI_MODE/automatic RXDCOC sequencer. Implement
    its AFC -> release DCOC reset -> wait DCOC -> select results sequence
    with Proxima's manual PLLAFC/RXDCOC states (RF guide v11, section 4.1).
    Keep the source's writable field values, not its register addresses or
    full words. Proxima-only fields and RO status are not source settings.
    """
    if not 1 <= timeout_ms <= 60000:
        raise ValueError("timeout_ms must be 1..60000")
    print(f"CERES DC START: Proxima field mapping, timeout={timeout_ms} ms/stage")
    try:
        # Ceres COMM_1=0x00128034 -> SAR + TX clock + FSM on Proxima.
        _cal_set(dev, 0x3070, 9, 8, 2)   # source [20:19]: SAR ref ibit
        _cal_set(dev, 0x3070, 6, 4, 2)   # source [18:16]: SAR ref vbit
        _cal_set(dev, 0x3070, 2, 2, 1)   # source [15]: SAR refbuf enable
        _cal_set(dev, 0x3070, 0, 0, 0)   # source [14]: SAR enable
        _cal_set(dev, 0x3094, 31, 31, 0) # source [6]: TX data clock edge
        _cal_set(dev, 0x3004, 21, 21, 1) # source [5]: DSLEEP -> PLLIDLE
        _cal_set(dev, 0x3004, 8, 4, 0x14)
        # Ceres COMM_1=0x00128024: release manual FSM.
        _cal_set(dev, 0x3004, 8, 8, 0)

        # Ceres AFC_0=0x06400010: start/reset counts=6/4, normal divider
        # and BB channel control, all direct AFC triggers initially clear.
        # CALI_MODE[5:3]=2 has NO Proxima field; never copy it to [10:4].
        _cal_set(dev, 0x3030, 23, 16, 0x64)
        _cal_set(dev, 0x3030, 13, 11, 0) # lockh_en4afc/div_manual/hop_en
        _cal_set(dev, 0x3030, 10, 4, 0)  # source SW_FREQ_HOP=0; keep AON channel
        _cal_set(dev, 0x3030, 3, 0, 0)
        # Proxima adaptation: actually run AFC, rather than cap-fast bypass.
        _cal_set(dev, 0x3030, 14, 14, 0)

        # Ceres COMM_0=0x55550001. Reset moved from bit0 to bit1;
        # swap_iq_adc moved to COMM_1[20]. Preserve reset_afc_cali[0].
        _cal_set(dev, 0x3000, 31, 16, 0x5555)
        _cal_set(dev, 0x3000, 3, 2, 0)
        _cal_set(dev, 0x3004, 20, 20, 0)
        _cal_set(dev, 0x3000, 1, 1, 1)

        # Ceres RXFLT1=0x0100F062 splits across Proxima RXFLT1/RXFLT2.
        # Source 0x01000000 is RO DCCAL_STATE, not an I/Q offset setting.
        _cal_set(dev, 0x3064, 7, 4, 0xF) # gains 1/2 = 3/3
        _cal_set(dev, 0x3068, 21, 19, 0) # HP mode unchanged in position
        _cal_set(dev, 0x3068, 15, 12, 0) # source [11:8]: swap/inv/clk/mode
        _cal_set(dev, 0x3068, 7, 0, 0x62) # sw=0, hw_en=1, ibit=4, CBPF=1
        # Preserve Proxima-only logic_pwr_sel[9] and dccal_clk_sw[8].
        # RF guide requires IF=2 for this source hw_cal_mode=0/CBPF=1.
        _cal_set(dev, 0x3060, 7, 6, 2)
        _cal_poll(dev, 0x3068, 0, 1 << 18, timeout_ms, "CERES DC reset/done-clear")
        print("Rx DCCAL Done")

        # Ceres AFC_0=0x06400011 starts the automatic AFC + RXDCOC flow.
        # Proxima instead uses RESET_AFC -> PLLAFC, with DEBUG_AFC_START=0.
        # Keep RX DCOC reset asserted until a fresh AFC completion.
        _cal_set(dev, 0x3004, 8, 4, 0x1B)
        _cal_poll(dev, 0x3090, 0, 1 << 25, timeout_ms, "CERES DC AFC reset/done-clear")
        _cal_set(dev, 0x3004, 8, 4, 0x12)
        # Ceres SX2[23] -> Proxima SX4[25].
        _cal_poll(dev, 0x3090, 1 << 25, 1 << 25, timeout_ms, "CERES DC AFC finish")

        # Explicitly replace the missing automatic transition to RXDCOC.
        _cal_set(dev, 0x3004, 8, 4, 0x14)
        _cal_set(dev, 0x3004, 8, 4, 0x17)
        # Ceres COMM_0=0x55550000: deassert reset to start DCOC.
        _cal_set(dev, 0x3000, 1, 1, 0)
        # Ceres RXFLT1[18] -> Proxima RXFLT2[18].
        _cal_poll(dev, 0x3068, 1 << 18, 1 << 18, timeout_ms, "CERES DC DCOC finish")
        _cal_set(dev, 0x3068, 7, 7, 1) # source RXFLT1 |= RXFLT_DCOC_SW_VALUE

        # Ceres AFC_0=0x06400000 ends automatic calibration. Proxima
        # ends manual RXDCOC explicitly, retaining the 6/4 count settings.
        _cal_set(dev, 0x3030, 3, 0, 0)
        _cal_set(dev, 0x3004, 8, 4, 0x14)
        _cal_set(dev, 0x3004, 8, 8, 0)
        # Hardware stores all 16 gain combinations; do not synthesize values.
        for index in range(16):
            word = dev.read_reg32(0x3100 + index * 4) & 0xFFFF
            print(f"CERES DC MEM[{index}] I=0x{word >> 8:02X} Q=0x{word & 255:02X}")
    except Exception:
        # Direct Python callers need cleanup too. Try each operation even
        # if another fails; preserve the original failure and never print PASS.
        for addr, high, low, value in ((0x3004, 8, 4, 0x14),
                                       (0x3030, 3, 0, 0),
                                       (0x3000, 1, 1, 0)):
            try:
                dev.set_bits(addr, high, low, value)
            except Exception as cleanup_error:
                print(f"CERES DC cleanup failed at 0x{addr:04X}: {cleanup_error}")
        raise
    print("CERES DC PASS: AFC and RX DCOC finished; hardware results selected")


def drv_ceres_afc_manual_calibration(dev, timeout_ms=2000):
    """Follow Ceres svn3550 drv_ceres.c register-write order on Proxima.

    DSL: drv_ceres_afc_manual_calibration [timeout_ms]. The command parser
    supplies its existing default; direct Python calls default to 2000 ms.
    Only addresses/bit positions and the final CH MEM access are adapted.
    CPU busy loops use 1 ms delays; finish polling retains a bounded timeout.
    """
    if not 1 <= timeout_ms <= 60000:
        raise ValueError("timeout_ms must be 1..60000")
    channel = dev.read_reg32(0x1028) & 0x7F
    if channel not in range(2, 81, 2):
        raise RuntimeError(f"Invalid AFC result channel: {channel}; expected even 2..80")
    print(f"CERES MANUAL AFC START: {2400+channel} MHz, timeout={timeout_ms} ms/stage")

    # Keep Ceres' cached fsm and its two separate writes, including the OR.
    fsm = dev.read_reg32(0x3004)
    fsm |= 1 << 8  # RG_RF_FSM_MANUAL
    dev.write_reg32(0x3004, fsm)
    fsm |= 2 << 4  # RG_RF_FSM(2), exactly as in Ceres
    dev.write_reg32(0x3004, fsm)
    time.sleep(0.010)

    value = dev.read_reg32(0x3024)  # FSMCTL_5
    value &= ~1
    # DA_sx_afc_resetn = 0
    dev.write_reg32(0x3024, value)
    print(f"fsmctl_5 1: 0x{dev.read_reg32(0x3024):X}")
    time.sleep(0.020)
    value = dev.read_reg32(0x3024)
    value |= 1
    # DA_sx_afc_resetn = 1
    dev.write_reg32(0x3024, value)
    print(f"fsmctl_5 2: 0x{dev.read_reg32(0x3024):X}")
    time.sleep(0.020)

    afc_0 = dev.read_reg32(0x3030)
    afc_0 |= 1 << 3  # DEBUG_AFC_START
    dev.write_reg32(0x3030, afc_0)

    afc_0 |= 1 << 1  # SPI_AFC_START
    dev.write_reg32(0x3030, afc_0)
    print(f"post spi afc1 start, rftop_sx4: 0x{dev.read_reg32(0x3090):X}")

    _cal_poll(dev, 0x3090, 1 << 25, 1 << 25, timeout_ms, "manual AFC1 finish")
    time.sleep(0.200)

    time.sleep(0.001)  # Ceres: for (i = 0; i < 800; i++).
    print(f"before spi afc2 start, rftop_sx4: 0x{dev.read_reg32(0x3090):X}")
    fsm &= ~(0xF << 4)  # RG_RF_FSM_MASK
    fsm |= 0xC << 4    # RG_RF_FSM(0xc)
    dev.write_reg32(0x3004, fsm)
    time.sleep(0.001)  # Ceres: for (i = 0; i < 1000; i++).

    afc_0 = dev.read_reg32(0x3030)
    afc_0 |= 1 << 0  # SPI_AFC2_START
    dev.write_reg32(0x3030, afc_0)
    time.sleep(0.001)  # Ceres: for (i = 0; i < 1000; i++).
    _cal_poll(dev, 0x3090, 1 << 25, 1 << 25, timeout_ms, "manual AFC2 finish")

    fsm &= ~(1 << 8)  # RG_RF_FSM_MANUAL
    dev.write_reg32(0x3004, fsm)
    status = dev.read_reg32(0x3090)
    print(f"post spi afc2 started, rftop_sx4: 0x{status:X}")
    vco_cap = (status >> 16) & 0x7F

    # Preserve Ceres' result-read order: CTRL1, CTRL0, test data, count time.
    n2 = dev.read_reg32(0x30A4) & 0x1FFFFFF
    n1 = dev.read_reg32(0x30A0) & 0x1FFFFFF
    tx = dev.read_reg32(0x3094)  # Proxima SX5 TX_DATA1/2
    count_code = (dev.read_reg32(0x3088) >> 11) & 3
    gain, offset, signed_offset, kdac = calculate_afc_parameters(
        n1, n2, tx & 0x1FF, (tx >> 16) & 0x1FF, count_code)
    print(f"calc kdacvco: 0x{gain:X}")
    print(f"calc offset: {signed_offset}")
    parameters = (offset << 15) | gain
    dev.write_reg32(0x309C, parameters)  # RFTOP_SXKVCO, manualh/swen=0

    afc_0 |= 1 << 2  # SW_SX_AFC_FINISH
    dev.write_reg32(0x3030, afc_0)
    afc_0 &= ~((1 << 0) | (1 << 1) | (1 << 3))
    dev.write_reg32(0x3030, afc_0)

    # write to memory: retain Proxima CH MEM packing and readback verification.
    # [30:24]=vco_cap, [23:15]=signed 9-bit offset, [14:0]=gain.
    addr = 0x3200 + (channel // 2) * 4
    word = (vco_cap << 24) | parameters
    dev.write_reg32(addr, word)
    _cal_check(dev, addr, word, 0x7FFFFFFF)

    afc_0 = dev.read_reg32(0x3030)
    afc_0 &= ~(1 << 2)  # Ceres clears SW_SX_AFC_FINISH last.
    dev.write_reg32(0x3030, afc_0)

    if not hasattr(dev, 'calibration_results'):
        dev.calibration_results = {}
    dev.calibration_results[channel] = dict(
        n1=n1, n2=n2, vco_cap=vco_cap, gain=gain,
        offset=signed_offset, word=word)
    print(f"CERES MANUAL AFC PASS: {2400+channel} MHz N1={n1} N2={n2} "
          f"Kdacvco={kdac:.6f} offset={signed_offset} gain=0x{gain:04X} "
          f"CH_MEM[0x{addr:04X}]=0x{word:08X}")


def calibrate_afc(dev, channel, timeout_ms=1000):
    print(f"AFC1/AFC2 START: {2400+channel} MHz, channel offset={channel}")
    # Fixed CW data must be disabled while hardware applies AFC2 test data.
    _cal_set(dev, 0x3098, 31, 31, 0)
    _cal_set(dev, 0x3098, 9, 9, 0)
    _cal_set(dev, 0x309C, 25, 25, 0)
    _cal_set(dev, 0x3030, 14, 14, 0)
    _cal_set(dev, 0x3030, 12, 11, 0)
    _cal_set(dev, 0x3030, 3, 0, 0)
    # JXX: AI code
    _cal_set(dev, 0x1028, 6, 0, channel)
    # # JXX: add sw_freq_hop
    # _cal_set(dev, 0x3030, 10, 4, channel)
    # _cal_set(dev, 0x3030, 11, 11, 1)


    _cal_set(dev, 0x3088, 12, 11, 0)
    _cal_set(dev, 0x3004, 8, 4, 0x14)  # PLLIDLE/manual
    # JXX:  clear comm1.rg_rf_fsm_manual
    #_cal_set(dev, 0x3004, 8, 8, 0)
    time.sleep(0.001)  # >100 ns; host timing is deliberately conservative

    comm_1_va = dev.read_reg32(0x3004)
    bt_fsm_state = (comm_1_va & (0xf << 16)) >> 16
    int_status = (comm_1_va & (0x7 << 13)) >> 13
    rftop_sx4_va = dev.read_reg32(0x3090)
    ad_sx_afc_finish = (rftop_sx4_va >> 25) & 0x01
    print(f"-JXX: PLLIDLE, FSM = 0x{bt_fsm_state : 08X}, INT = 0x{int_status : 04X}, ad_sx_afc_finish = {ad_sx_afc_finish}")

    _cal_set(dev, 0x3004, 8, 4, 0x1B)  # RESET_AFC/manual
    # JXX:  clear comm1.rg_rf_fsm_manual
    #_cal_set(dev, 0x3004, 8, 8, 0)
    time.sleep(0.001)  # >1000 ns

    ## JXX
    comm_1_va = dev.read_reg32(0x3004)
    bt_fsm_state = (comm_1_va & (0xf << 16)) >> 16
    int_status = (comm_1_va & (0x7 << 13)) >> 13
    rftop_sx4_va = dev.read_reg32(0x3090)
    ad_sx_afc_finish = (rftop_sx4_va >> 25) & 0x01
    print(f"-JXX: Reset AFC, FSM = 0x{bt_fsm_state : 08X}, INT = 0x{int_status : 04X}, ad_sx_afc_finish = {ad_sx_afc_finish}, rftop_sx4_va = {rftop_sx4_va}")

    _cal_poll(dev, 0x3090, 0, 0x02000000, timeout_ms, "AFC1 reset/done-clear") #JXX

    _cal_set(dev, 0x3004, 8, 4, 0x12)  # PLLAFC/manual

    # JXX:  clear comm1.rg_rf_fsm_manual
    _cal_set(dev, 0x3004, 8, 8, 0)
    # DOCX comm_1[13] is a typo: regmap says bit13 is constant zero.
    status = _cal_poll(dev, 0x3090, 0x02000000, 0x02000000, timeout_ms, "AFC1 finish") #JXX

    ## JXX
    comm_1_va = dev.read_reg32(0x3004)
    bt_fsm_state = (comm_1_va & (0xf << 16)) >> 16
    int_status = (comm_1_va & (0x7 << 13)) >> 13
    rftop_sx4_va = dev.read_reg32(0x3090)
    ad_sx_afc_finish = (rftop_sx4_va >> 25) & 0x01
    print(f"-JXX: Set AFC, FSM = 0x{bt_fsm_state : 08X}, INT = 0x{int_status : 04X}, ad_sx_afc_finish = {ad_sx_afc_finish}")

    vco_cap = (status >> 16) & 0x7F
    time.sleep(0.002)  # >5000 ns

    # LP constants calculated with 32 MHz PLL reference, fmin/max= -/+500 kHz,
    # a1=128<<6, b1=384<<6. Formulas produce OFFSET=0x180000, COEFF=0x100000.
    _cal_set(dev, 0x30A8, 20, 0, 0x180000) 
    _cal_set(dev, 0x30AC, 21, 0, 0x100000) 
    before_counts = (dev.read_reg32(0x30A0) & 0x1FFFFFF,
                     dev.read_reg32(0x30A4) & 0x1FFFFFF)

    print(f"-JXX before_counts = {before_counts}")
    time.sleep(7) 
    # ## JXX
    # _cal_set(dev, 0x3004, 8, 4, 0x14)  # PLLIDLE/manual
    # time.sleep(0.001)  # >100 ns; host timing is deliberately conservative
    # _cal_set(dev, 0x3004, 8, 4, 0x1B)  # RESET_AFC/manual
    # time.sleep(0.001)  # >1000 ns

    dev.set_bits(0x3030, 0, 0, 1)  # start AFC2; do not readback-check a trigger
    time.sleep(0.001)

    # ## JXX
    # comm_1_va = dev.read_reg32(0x3004)
    # bt_fsm_state = (comm_1_va & (0xf << 16)) >> 16
    # int_status = (comm_1_va & (0x7 << 13)) >> 13
    # rftop_sx4_va = dev.read_reg32(0x3090)
    # ad_sx_afc_finish = (rftop_sx4_va >> 25) & 0x01
    # print(f"-JXX: Start AFC2, FSM = 0x{bt_fsm_state : 08X}, INT = 0x{int_status : 04X}, ad_sx_afc_finish = {ad_sx_afc_finish}")

    # poll_cnt = 0
    # while True:
    #         poll_cnt += 1 
    #         comm_1_va = dev.read_reg32(0x3004)
    #         int_status = (comm_1_va & (0x7 << 13)) >> 13
    #         ad_dx_afc_finish = int_status >> 1
    #         bt_fsm_state = comm_1_va & (0xf << 16) >> 16
    #         if ad_dx_afc_finish:
    #             print(f"-JXX: Start AFC2 - ad_dx_afc_finish is 1, int_status = {int_status}, bt_fsm_state = 0x{bt_fsm_state: 04x}, poll_cnt = {poll_cnt}")
    #             break
    #         pass

    # comm = dev.read_reg32(0x3004)
    # state = (comm >> 16) & 0xF
    # print(f"-JXX: after IDle state = 0x{state:04x}")
    # while True:
    #     pass


    
    # comm_1_va = dev.read_reg32(0x3004)
    # print(f"-JXX: before release manual FSM, 0x3004 = 0x{comm_1_va: 08X}")
    # while True:
    #     pass

    # comm_1_va = dev.read_reg32(0x3004)
    # bt_fsm_state = (comm_1_va & (0xf << 16)) >> 16
    # int_status = (comm_1_va & (0x7 << 13)) >> 13
    # rftop_sx4_va = dev.read_reg32(0x3090)
    # ad_sx_afc_finish = (rftop_sx4_va >> 25) & 0x01
    # print(f"-JXX: before release manual FSM, FSM = 0x{bt_fsm_state : 08X}, INT = 0x{int_status : 04X}, ad_sx_afc_finish = {ad_sx_afc_finish}, comm_1_va = 0x{comm_1_va:08X}")


    ## JXX: AI Code
    _cal_set(dev, 0x3004, 8, 4, 0x02)  # release manual FSM, as DOCX specifies


    ## JXX:add
    #_cal_set(dev, 0x3004, 8, 4, bt_fsm_state)  # release manual FSM, as DOCX specifies



    # ## JXX
    # comm_1_va = dev.read_reg32(0x3004)
    # bt_fsm_state = (comm_1_va & (0xf << 16)) >> 16
    # int_status = (comm_1_va & (0x7 << 13)) >> 13
    # rftop_sx4_va = dev.read_reg32(0x3090)
    # ad_sx_afc_finish = (rftop_sx4_va >> 25) & 0x01
    # print(f"-JXX: release manual FSM, FSM = 0x{bt_fsm_state : 08X}, INT = 0x{int_status : 04X}, ad_sx_afc_finish = {ad_sx_afc_finish}, comm_1_va = 0x{comm_1_va:08X}")

    # cnt = 0
    # while True:
    #     cnt += 1
    #     comm_1_va = dev.read_reg32(0x3004)
    #     int_status = (comm_1_va & (0x7 << 13)) >> 13
    #     ad_dx_afc_finish = (int_status >> 1) & 0x01
    #     if ad_dx_afc_finish:
    #         print(f"-JXX: release - ad_dx_afc_finish is 1, int_status = {int_status}, comm_1_va = 0x{comm_1_va:08X}, cnt = {cnt}")
    #         break
    #     elif cnt > 1000:
    #         print(f"-JXX: afc finish timeout!!! comm_1_va = 0x{comm_1_va:08X}")
    #         break

    # while True:
    #     pass


    # ##JXX
    # start_time = time.time()
    # while time.time() - start_time < 10:
    #     bt_fsm_state = (dev.read_reg32(0x3004) & (0xf << 16)) >> 16
    #     if bt_fsm_state == 0x0c:
    #         print("--JXX: ST_PLLAFC2")
    #         break
    # else:
    #     print("--JXX: Timeout get PLLAFC2!!!")
    #     raise ValueError(f"--JXX bt_fsm_state = {bt_fsm_state}")


    # for i in range(50):
    #     bt_fsm_state = (dev.read_reg32(0x3004) & (0xf << 16)) >> 16
    #     int_status = (dev.read_reg32(0x3004) & (0x7 << 13)) >> 13
    #     print(f"bt_fsm_state[{i}] = {bt_fsm_state}")
    #     print(f"int_status[{i}] = {int_status}")
    #     print(f"va = 0x{dev.read_reg32(0x3004) : 08X}")
    #     time.sleep(1)

    # Do not accept AFC1's stale DONE bit. Require automatic FSM to leave
    # PLLAFC/PLLAFC2/reset and return to a quiescent state as well as DONE.
    deadline = time.monotonic() + timeout_ms / 1000.0
    fresh_completion = False
    while True:
        comm = dev.read_reg32(0x3004)
        status = dev.read_reg32(0x3090)
        state = (comm >> 16) & 0xF
        fresh_completion |= not bool(status & 0x02000000) or state == 0xC
        if status & 0x02000000 and state in (0, 4):
            after_counts = (dev.read_reg32(0x30A0) & 0x1FFFFFF,
                            dev.read_reg32(0x30A4) & 0x1FFFFFF)
            if fresh_completion or after_counts != before_counts:
                break
        if time.monotonic() >= deadline:
            raise RuntimeError(f"AFC2 fresh-finish timeout ({timeout_ms} ms): comm_1=0x{comm:08X}, rftop_sx4=0x{status:08X}; require new DONE/busy or changed counters; identical counters with a missed busy pulse need waveform verification")
        time.sleep(0.001)
    n1 = dev.read_reg32(0x30A0) & 0x1FFFFFF
    n2 = dev.read_reg32(0x30A4) & 0x1FFFFFF
    test_data = dev.read_reg32(0x3094)
    print(f"-JXX after_counts = {after_counts}, n1 = {n1}, n2 = {n2}, test_data = {test_data}")
    time.sleep(7) 
    vco_cap = (status >> 16) & 0x7F
    tx = dev.read_reg32(0x3094)
    count_code = (dev.read_reg32(0x3088) >> 11) & 3
    print(f"AFC2 MEASUREMENT: channel={channel}, MHz={2400+channel}, "
          f"before_N1={before_counts[0]}, before_N2={before_counts[1]}, "
          f"N1={n1}, N2={n2}, delta_N={n2-n1}, "
          f"TX1={tx & 0x1FF}, TX2={(tx >> 16) & 0x1FF}, "
          f"count_code={count_code}, fresh_busy_or_done_clear={fresh_completion}, "
          f"FSM=0x{state:X}, sx4=0x{status:08X}")
    gain, offset, signed_offset, kdac = calculate_afc_parameters(n1, n2, tx & 0x1FF, (tx >> 16) & 0x1FF, count_code)
    word = (vco_cap << 24) | (offset << 15) | gain
    addr = 0x3200 + (channel // 2) * 4
    _cal_set(dev, 0x3004, 8, 4, 0x14)
    # JXX:  clear comm1.rg_rf_fsm_manual
    _cal_set(dev, 0x3004, 8, 8, 0)
    _cal_set(dev, 0x3030, 0, 0, 0)
    dev.write_reg32(addr, word)
    _cal_check(dev, addr, word, 0x7FFFFFFF)
    if not hasattr(dev, 'calibration_results'):
        dev.calibration_results = {}
    dev.calibration_results[channel] = dict(n1=n1, n2=n2, vco_cap=vco_cap, gain=gain, offset=signed_offset, word=word)
    print(f"AFC1/AFC2 PASS: {2400+channel} MHz N1={n1} N2={n2} Kdacvco={kdac:.6f} offset={signed_offset} gain=0x{gain:04X} CH_MEM[0x{addr:04X}]=0x{word:08X}")



def calibrate_afc_temp_version(dev, channel, timeout_ms=1000):
    print(f"AFC1/AFC2 START: {2400+channel} MHz, channel offset={channel}")
    # Fixed CW data must be disabled while hardware applies AFC2 test data.
    _cal_set(dev, 0x3098, 31, 31, 0)
    _cal_set(dev, 0x3098, 9, 9, 0)
    _cal_set(dev, 0x309C, 25, 25, 0)
    _cal_set(dev, 0x3030, 14, 14, 0)
    _cal_set(dev, 0x3030, 12, 11, 0)
    _cal_set(dev, 0x3030, 3, 0, 0)
    _cal_set(dev, 0x1028, 6, 0, channel)


    _cal_set(dev, 0x3088, 12, 11, 0)
    _cal_set(dev, 0x3004, 8, 4, 0x14)  # PLLIDLE/manual
    time.sleep(0.001)  # >100 ns; host timing is deliberately conservative

    comm_1_va = dev.read_reg32(0x3004)
    bt_fsm_state = (comm_1_va & (0xf << 16)) >> 16
    int_status = (comm_1_va & (0x7 << 13)) >> 13
    rftop_sx4_va = dev.read_reg32(0x3090)
    ad_sx_afc_finish = (rftop_sx4_va >> 25) & 0x01
    print(f"-JXX: PLLIDLE, FSM = 0x{bt_fsm_state : 08X}, INT = 0x{int_status : 04X}, ad_sx_afc_finish = {ad_sx_afc_finish}")

    _cal_set(dev, 0x3004, 8, 4, 0x1B)  # RESET_AFC/manual
    time.sleep(0.001)  # >1000 ns

    _cal_poll(dev, 0x3090, 0, 0x02000000, timeout_ms, "AFC1 reset/done-clear") #JXX

    _cal_set(dev, 0x3004, 8, 4, 0x12)  # PLLAFC/manual

    # JXX:  clear comm1.rg_rf_fsm_manual
    _cal_set(dev, 0x3004, 8, 8, 0)
    # DOCX comm_1[13] is a typo: regmap says bit13 is constant zero.
    status = _cal_poll(dev, 0x3090, 0x02000000, 0x02000000, timeout_ms, "AFC1 finish") #JXX


    vco_cap = (status >> 16) & 0x7F
    time.sleep(0.002)  # >5000 ns

    # LP constants calculated with 32 MHz PLL reference, fmin/max= -/+500 kHz,
    # a1=128<<6, b1=384<<6. Formulas produce OFFSET=0x180000, COEFF=0x100000.
    _cal_set(dev, 0x30A8, 20, 0, 0x180000) 
    _cal_set(dev, 0x30AC, 21, 0, 0x100000) 
    before_counts = (dev.read_reg32(0x30A0) & 0x1FFFFFF,
                     dev.read_reg32(0x30A4) & 0x1FFFFFF)

    dev.set_bits(0x3030, 0, 0, 1)  # start AFC2; do not readback-check a trigger
    time.sleep(0.001)

    _cal_set(dev, 0x3004, 8, 4, 0x02)  # release manual FSM, as DOCX specifies

    # Do not accept AFC1's stale DONE bit. Require automatic FSM to leave
    # PLLAFC/PLLAFC2/reset and return to a quiescent state as well as DONE.
    deadline = time.monotonic() + timeout_ms / 1000.0
    fresh_completion = False
    while True:
        comm = dev.read_reg32(0x3004)
        status = dev.read_reg32(0x3090)
        state = (comm >> 16) & 0xF
        fresh_completion |= not bool(status & 0x02000000) or state == 0xC
        if status & 0x02000000 and state in (0, 4):
            after_counts = (dev.read_reg32(0x30A0) & 0x1FFFFFF,
                            dev.read_reg32(0x30A4) & 0x1FFFFFF)
            if fresh_completion or after_counts != before_counts:
                break
        if time.monotonic() >= deadline:
            raise RuntimeError(f"AFC2 fresh-finish timeout ({timeout_ms} ms): comm_1=0x{comm:08X}, rftop_sx4=0x{status:08X}; require new DONE/busy or changed counters; identical counters with a missed busy pulse need waveform verification")
        time.sleep(0.001)
    n1 = dev.read_reg32(0x30A0) & 0x1FFFFFF
    n2 = dev.read_reg32(0x30A4) & 0x1FFFFFF
    
    vco_cap = (status >> 16) & 0x7F
    tx = dev.read_reg32(0x3094)
    count_code = (dev.read_reg32(0x3088) >> 11) & 3
    print(f"AFC2 MEASUREMENT: channel={channel}, MHz={2400+channel}, "
          f"before_N1={before_counts[0]}, before_N2={before_counts[1]}, "
          f"N1={n1}, N2={n2}, delta_N={n2-n1}, "
          f"TX1={tx & 0x1FF}, TX2={(tx >> 16) & 0x1FF}, "
          f"count_code={count_code}, fresh_busy_or_done_clear={fresh_completion}, "
          f"FSM=0x{state:X}, sx4=0x{status:08X}")
    gain, offset, signed_offset, kdac = calculate_afc_parameters(n1, n2, tx & 0x1FF, (tx >> 16) & 0x1FF, count_code)
    word = (vco_cap << 24) | (offset << 15) | gain
    addr = 0x3200 + (channel // 2) * 4
    _cal_set(dev, 0x3004, 8, 4, 0x14)
    # JXX:  clear comm1.rg_rf_fsm_manual
    _cal_set(dev, 0x3004, 8, 8, 0)
    _cal_set(dev, 0x3030, 0, 0, 0)
    dev.write_reg32(addr, word)
    _cal_check(dev, addr, word, 0x7FFFFFFF)
    if not hasattr(dev, 'calibration_results'):
        dev.calibration_results = {}
    dev.calibration_results[channel] = dict(n1=n1, n2=n2, vco_cap=vco_cap, gain=gain, offset=signed_offset, word=word)
    print(f"AFC1/AFC2 PASS: {2400+channel} MHz N1={n1} N2={n2} Kdacvco={kdac:.6f} offset={signed_offset} gain=0x{gain:04X} CH_MEM[0x{addr:04X}]=0x{word:08X}")


def calibrate_dcoc(dev, timeout_ms=1000):
    print("RX hardware DCOC START (16 gain combinations)")
    # Keep this DOCX flow's bit12=0 despite its I/Q-simultaneous comment:
    # the regmap describes bit12=0 as separate calibration. No guessed inversion.
    _cal_set(dev, 0x3004, 8, 4, 0x14)
    # JXX:  clear comm1.rg_rf_fsm_manual
    _cal_set(dev, 0x3004, 8, 8, 0)
    _cal_set(dev, 0x3060, 7, 6, 2)  # IF selector=2, per DOCX DCOC setup
    _cal_set(dev, 0x3068, 7, 6, 1)
    _cal_set(dev, 0x3068, 12, 12, 0)
    _cal_set(dev, 0x3068, 1, 1, 1)
    _cal_set(dev, 0x3004, 8, 4, 0x17)
    # JXX:  clear comm1.rg_rf_fsm_manual
    _cal_set(dev, 0x3004, 8, 8, 0)
    _cal_set(dev, 0x3000, 1, 1, 1)
    _cal_poll(dev, 0x3068, 0, 1 << 18, timeout_ms, "DCOC reset/done-clear")
    _cal_set(dev, 0x3000, 1, 1, 0)
    _cal_poll(dev, 0x3068, 1 << 18, 1 << 18, timeout_ms, "DCOC finish")
    # DOCX says hardware stores the 16 I/Q pairs; read all for diagnostics.
    for index in range(16):
        word = dev.read_reg32(0x3100 + index * 4) & 0xFFFF
        print(f"DC_MEM[{index}] I=0x{word >> 8:02X} Q=0x{word & 255:02X}")
    _cal_set(dev, 0x3068, 7, 7, 1)
    _cal_set(dev, 0x3004, 8, 4, 0x14)
    _cal_set(dev, 0x3004, 8, 8, 0)
    print("RX hardware DCOC PASS")


# ============================================================
# Command file
# ============================================================

class RegisterCommand(NamedTuple):
    line_number: int
    operation: str
    arguments: tuple


def _parse_integer(token: str, description: str) -> int:
    try:
        return int(token, 0)
    except ValueError as exc:
        raise ValueError(
            f"invalid {description}: {token!r}"
        ) from exc


def _validate_bit_field(high: int, low: int, value: int) -> None:
    if not (0 <= low <= high <= 31):
        raise ValueError("bit range must satisfy 0 <= low <= high <= 31")
    width = high - low + 1
    if not (0 <= value < (1 << width)):
        raise ValueError(f"value must fit in {width} bits")


def _validate_bit_list(bits: tuple, values: tuple) -> None:
    if not bits or len(bits) != len(values):
        raise ValueError("bit and value lists must be nonempty and have equal lengths")
    if any(not (0 <= bit <= 31) for bit in bits):
        raise ValueError("bit numbers must be between 0 and 31")
    if len(set(bits)) != len(bits):
        raise ValueError("duplicate bit numbers are not allowed")
    if any(value not in (0, 1) for value in values):
        raise ValueError("each bit value must be 0 or 1")


def load_commands(command_path) -> list:
    command_path = Path(command_path)
    commands = []

    with command_path.open("r", encoding="utf-8-sig") as stream:
        for line_number, line in enumerate(stream, start=1):
            try:
                fields = shlex.split(
                    line,
                    comments=True,
                    posix=True
                )
            except ValueError as exc:
                raise ValueError(
                    f"{command_path}:{line_number}: {exc}"
                ) from exc

            if not fields:
                continue

            operation = fields[0].lower()

            try:
                if operation in ("clear_cal_mem", "calibrate_afc", "calibrate_dcoc", "drv_ceres_afc_manual_calibration", "drv_ceres_dc_calibration"):
                    if operation in ("clear_cal_mem"):
                        if len(fields) != 1:
                            raise ValueError(f"{operation} takes no arguments")
                        args = ()
                    elif operation == "calibrate_afc":
                        if len(fields) not in (2, 3):
                            raise ValueError("calibrate_afc <channel offset 2,4,...,80> [timeout_ms]")
                        channel = _parse_integer(fields[1], "channel")
                        timeout = _parse_integer(fields[2], "timeout_ms") if len(fields) == 3 else TIMEOUT_VAL
                        if channel not in range(2, 81, 2) or not 1 <= timeout <= 60000:
                            raise ValueError("channel must be even 2..80; timeout_ms must be 1..60000")
                        args = (channel, timeout)
                    else:
                        if len(fields) not in (1, 2):
                            raise ValueError(f"{operation} [timeout_ms]")
                        timeout = _parse_integer(fields[1], "timeout_ms") if len(fields) == 2 else TIMEOUT_VAL
                        if not 1 <= timeout <= 60000:
                            raise ValueError("timeout_ms must be 1..60000")
                        args = (timeout,)
                    commands.append(RegisterCommand(line_number, operation, args))
                    continue

                if operation == "check":
                    if len(fields) not in (3, 4, 5):
                        raise ValueError(
                            "check requires: check <address> <value> [width] [mask]"
                        )
                    addr = _parse_integer(fields[1], "address")
                    value = _parse_integer(fields[2], "expected value")
                    width = _parse_integer(fields[3], "width") if len(fields) >= 4 else 32
                    if not (0 <= addr <= 0xFFFF):
                        raise ValueError("address must be a 16-bit value")
                    if width not in (8, 16, 24, 32):
                        raise ValueError("width must be 8, 16, 24 or 32")
                    if not (0 <= value < (1 << width)):
                        raise ValueError(f"expected value must fit in {width} bits")
                    mask = _parse_integer(fields[4], "mask") if len(fields) == 5 else (1 << width) - 1
                    if not (0 < mask < (1 << width)):
                        raise ValueError(f"mask must be nonzero and fit in {width} bits")
                    commands.append(RegisterCommand(
                        line_number, operation, (addr, value, width, mask)
                    ))
                    continue

                if operation == "setbits":
                    # Rejoin tokens so whitespace inside lists is accepted.
                    list_match = re.fullmatch(
                        r"(\S+)\s+\[\s*([0-9]+(?:\s*,\s*[0-9]+)*)\s*\]"
                        r"\s+\(\s*([^()]*)\s*\)",
                        " ".join(fields[1:])
                    )
                    if list_match is not None:
                        addr = _parse_integer(list_match.group(1), "address")
                        if not (0 <= addr <= 0xFFFF):
                            raise ValueError("address must be a 16-bit value")
                        bits = tuple(int(bit.strip()) for bit in list_match.group(2).split(","))
                        values = tuple(
                            _parse_integer(value.strip(), "bit value")
                            for value in list_match.group(3).split(",")
                        )
                        _validate_bit_list(bits, values)
                        commands.append(RegisterCommand(
                            line_number, operation, (addr, bits, values)
                        ))
                        continue
                    if len(fields) != 4:
                        raise ValueError(
                            "setbits requires three arguments: "
                            "setbits <address> [high:low] <value> (or [bit]), "
                            "or setbits <address> [bit,...] (value,...)"
                        )
                    addr = _parse_integer(fields[1], "address")
                    if not (0 <= addr <= 0xFFFF):
                        raise ValueError("address must be a 16-bit value")
                    match = re.fullmatch(r"\[([0-9]+)(?::([0-9]+))?\]", fields[2])
                    if match is None:
                        raise ValueError("bit field must be [high:low] or [bit]")
                    high = int(match.group(1))
                    low = int(match.group(2)) if match.group(2) is not None else high
                    value = _parse_integer(fields[3], "value")
                    _validate_bit_field(high, low, value)
                    commands.append(RegisterCommand(
                        line_number, operation, (addr, high, low, value)
                    ))
                    continue

                if operation == "delay":
                    if len(fields) != 2:
                        raise ValueError(
                            "delay requires one argument: delay <milliseconds>"
                        )

                    milliseconds = _parse_integer(
                        fields[1],
                        "delay"
                    )
                    if milliseconds < 0:
                        raise ValueError("delay must not be negative")

                    commands.append(RegisterCommand(
                        line_number,
                        operation,
                        (milliseconds,)
                    ))
                    continue

                if (
                    len(operation) != 2
                    or operation[0] not in ("r", "w")
                    or operation[1] not in "1234"
                ):
                    raise ValueError(
                        f"unknown operation {fields[0]!r}; "
                        "expected r1-r4, w1-w4, check, setbits, delay, clear_cal_mem, calibrate_afc, calibrate_dcoc, drv_ceres_afc_manual_calibration or drv_ceres_dc_calibration"
                    )

                width = int(operation[1]) * 8
                expected_fields = 2 if operation[0] == "r" else 3
                if len(fields) != expected_fields:
                    if operation[0] == "r":
                        usage = f"{operation} <address>"
                    else:
                        usage = f"{operation} <address> <value>"
                    raise ValueError(
                        f"{operation} requires {expected_fields - 1} "
                        f"argument(s): {usage}"
                    )

                addr = _parse_integer(fields[1], "address")
                if not (0 <= addr <= 0xFFFF):
                    raise ValueError("address must be a 16-bit value")

                if operation[0] == "r":
                    arguments = (addr, width)
                else:
                    value = _parse_integer(fields[2], "value")
                    if not (0 <= value < (1 << width)):
                        raise ValueError(
                            f"value must fit in {width} bits"
                        )
                    arguments = (addr, value, width)

                commands.append(RegisterCommand(
                    line_number,
                    operation,
                    arguments
                ))
            except ValueError as exc:
                raise ValueError(
                    f"{command_path}:{line_number}: {exc}"
                ) from exc

    return commands


def execute_commands(dev, commands) -> None:
    for command in commands:
        print(
            f"[{command.line_number}] {command.operation}"
        )

        if command.operation == "delay":
            milliseconds = command.arguments[0]
            print(f"DELAY   {milliseconds} ms")
            time.sleep(milliseconds / 1000.0)
        elif command.operation in ("clear_cal_mem", "calibrate_afc", "calibrate_dcoc", "drv_ceres_afc_manual_calibration", "drv_ceres_dc_calibration"):
            try:
                {"clear_cal_mem": clear_cal_mem, 
                 "calibrate_afc": calibrate_afc,
                 "drv_ceres_afc_manual_calibration": drv_ceres_afc_manual_calibration,
                 "drv_ceres_dc_calibration": drv_ceres_dc_calibration,
                 "calibrate_dcoc": calibrate_dcoc}[command.operation](dev, *command.arguments)
            except RuntimeError:
                _cal_failure_snapshot(dev, f"line={command.line_number} command={command.operation} args={command.arguments}")
                # Stop the sequence on failure. External enables must remain low.
                # Best effort: remove calibration triggers and hold PLLIDLE.
                try:
                    dev.set_bits(0x3030, 3, 0, 0)
                    dev.set_bits(0x3004, 8, 4, 0x14)
                    # JXX:  clear comm1.rg_rf_fsm_manual
                    _cal_set(dev, 0x3004, 8, 8, 0)
                except Exception as cleanup_error:
                    print(f"Calibration cleanup failed: {cleanup_error}")
                raise
        elif command.operation == "check":
            addr, expected, width, mask = command.arguments
            actual = dev.read_reg(addr, width)
            detail = (
                f"line {command.line_number}: addr=0x{addr:04X} "
                f"expected=0x{expected:08X} actual=0x{actual:08X} "
                f"mask=0x{mask:08X}"
            )
            if (actual & mask) != (expected & mask):
                raise RuntimeError(f"TEST FAILED: {detail}")
            print(f"CHECK PASS: {detail}")
        elif command.operation == "setbits":
            if len(command.arguments) == 3:
                dev.set_bit_list(*command.arguments)
            else:
                dev.set_bits(*command.arguments)
        elif command.operation.startswith("r"):
            dev.read_reg(*command.arguments)
        else:
            dev.write_reg(*command.arguments)

        print()


def protocol_self_test() -> None:
    tx = build_frame(
        addr=0x1014,
        data=0x0000AAAA,
        write=False,
        width=32
    )

    assert tx == bytes.fromhex(
        "10 14 B0 00 0A AA A3"
    )


def _execution_interval(value: str) -> float:
    try:
        seconds = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("interval must be a finite, nonnegative number of seconds") from exc
    if not math.isfinite(seconds) or seconds < 0:
        raise argparse.ArgumentTypeError("interval must be a finite, nonnegative number of seconds")
    return seconds


def _retry_attempts(value: str) -> int:
    try:
        attempts = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("retry must be an integer >= 1 (total attempts)") from exc
    if attempts < 1:
        raise argparse.ArgumentTypeError("retry must be an integer >= 1 (total attempts)")
    return attempts


def commands_for_channel(commands, channel: int) -> list:
    """Override the channel field in every w4 0x1028, without changing the file."""
    if channel not in range(2, 81, 2):
        raise ValueError("channel must be even 2..80")
    result = []
    found = False
    for command in commands:
        if command.operation == "w4" and command.arguments[0] == 0x1028:
            addr, value, width = command.arguments
            # Channel is 0x1028[6:0]; preserve all other register fields.
            command = command._replace(arguments=(addr, (value & ~0x7F) | channel, width))
            found = True
        result.append(command)
    if not found:
        raise ValueError("channel sweep requires a w4 0x1028 command in the command file")
    return result


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Execute Proxima SPI register commands",
        epilog="Without an interval option, execute the command file once unchanged. "
               "Either interval option sweeps channels 2, 4, ..., 80 once (40 rounds). "
               "Every round reloads and executes the entire command file."
    )
    parser.add_argument(
        "command_file",
        nargs="?",
        type=Path,
        default=Path(__file__).resolve().parent / "cfg_reg_list.txt",
        help="command file (default: cfg_reg_list.txt beside this script)"
    )
    parser.add_argument(
        "--retry", type=_retry_attempts, metavar="N",
        help="maximum total attempts per channel, including the first (default: 1); "
             "on TEST FAILED, immediately reload and replay the full configuration"
    )
    interval = parser.add_mutually_exclusive_group()
    interval.add_argument(
        "--exc_interval", type=_execution_interval, metavar="SECONDS",
        help="sweep channels, waiting SECONDS after each round before the next (0 allowed)"
    )
    interval.add_argument(
        "--manual_interval", action="store_true",
        help="sweep channels, pressing Enter after each round to configure the next channel"
    )
    args = parser.parse_args()

    protocol_self_test()
    sweep = args.exc_interval is not None or args.manual_interval
    channels = list(range(2, 81, 2)) if sweep else [None]
    try:
        for index, channel in enumerate(channels):
            if sweep:
                print(f"=== Round {index + 1}/{len(channels)}: channel {channel} ===")
            for attempt in range(1, (args.retry or 1) + 1):
                commands = load_commands(args.command_file)
                if sweep:
                    commands = commands_for_channel(commands, channel)
                if args.retry is not None:
                    target = f"channel {channel}" if sweep else "configured channel"
                    print(f"Attempt {attempt}/{args.retry}: {target}")
                print(f"Loaded {len(commands)} command(s) from {args.command_file}")
                print()

                try:
                    dev = ProximaSPI()
                    try:
                        execute_commands(dev, commands)
                        if any(command.operation == "check" for command in commands):
                            print("TEST PASSED: all register checks passed")
                    finally:
                        dev.close()
                except RuntimeError as exc:
                    if args.retry is None:
                        raise
                    print(f"TEST FAILED: {exc}" if not str(exc).startswith("TEST FAILED:") else str(exc))
                    if attempt == args.retry:
                        raise RuntimeError("TEST FAILED: All Retry Failed.") from exc
                    print(f"Retrying {target} from the first command...")
                else:
                    break

            if sweep:
                print(f"Round {index + 1}/{len(channels)} completed: channel {channel}")
            if index + 1 < len(channels):
                next_channel = channels[index + 1]
                if args.manual_interval:
                    input(f"Press Enter to configure channel {next_channel} (Ctrl+C to stop): ")
                else:
                    print(f"Waiting {args.exc_interval:g} second(s) before channel {next_channel}...")
                    time.sleep(args.exc_interval)
        if sweep:
            print("Channel sweep completed: 40 rounds (channels 2..80, step 2)")
    except RuntimeError as exc:
        print(f"TEST FAILED: {exc}" if not str(exc).startswith("TEST FAILED:") else str(exc))
        raise SystemExit(1) from exc
    except (OSError, ValueError, EOFError) as exc:
        print(f"Execution stopped: {exc}")
        raise SystemExit(1) from exc
    except KeyboardInterrupt:
        print("\nExecution interrupted by user")
        raise SystemExit(130) from None


if __name__ == "__main__":
    main()

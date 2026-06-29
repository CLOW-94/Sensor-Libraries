# mfrc522.py - MicroPython MFRC522 (RC522) driver for ESP32 (SPI)
# - Works with machine.SPI or machine.SoftSPI objects
# - Power MFRC522 at 3.3V ONLY

from machine import Pin
import time

class MFRC522:
    OK       = 0
    NOTAGERR = 1
    ERR      = 2

    # PICC commands
    REQIDL      = 0x26
    REQALL      = 0x52
    ANTICOLL    = 0x93
    SELECTTAG   = 0x93
    AUTHENT1A   = 0x60
    AUTHENT1B   = 0x61
    READ        = 0x30
    WRITE       = 0xA0
    HALT        = 0x50

    # PCD commands
    PCD_IDLE       = 0x00
    PCD_AUTHENT    = 0x0E
    PCD_TRANSCEIVE = 0x0C
    PCD_RESETPHASE = 0x0F
    PCD_CALCCRC    = 0x03

    # MFRC522 registers
    CommandReg     = 0x01
    ComIEnReg      = 0x02
    DivIEnReg      = 0x03
    ComIrqReg      = 0x04
    DivIrqReg      = 0x05
    ErrorReg       = 0x06
    Status1Reg     = 0x07
    Status2Reg     = 0x08
    FIFODataReg    = 0x09
    FIFOLevelReg   = 0x0A
    ControlReg     = 0x0C
    BitFramingReg  = 0x0D
    CollReg        = 0x0E

    ModeReg        = 0x11
    TxControlReg   = 0x14
    TxASKReg       = 0x15
    TModeReg       = 0x2A
    TPrescalerReg  = 0x2B
    TReloadRegH    = 0x2C
    TReloadRegL    = 0x2D

    CRCResultRegH  = 0x21
    CRCResultRegL  = 0x22

    # Common “version” register (optional debug)
    VersionReg     = 0x37

    def __init__(self, spi, cs, rst=None):
        self.spi = spi

        self.cs = cs
        self.cs.init(Pin.OUT, value=1)

        self.rst = rst
        if self.rst is not None:
            self.rst.init(Pin.OUT, value=1)

        self._init()

    # ---------- SPI helpers ----------
    def _select(self):
        self.cs.value(0)

    def _deselect(self):
        self.cs.value(1)

    def _wreg(self, reg, val):
        addr = (reg << 1) & 0x7E
        self._select()
        self.spi.write(bytearray([addr, val & 0xFF]))
        self._deselect()

    def _rreg(self, reg):
        addr = ((reg << 1) & 0x7E) | 0x80
        self._select()
        self.spi.write(bytearray([addr]))
        buf = bytearray(1)
        self.spi.readinto(buf, 0x00)
        self._deselect()
        return buf[0]

    def _sreg(self, reg, mask):
        self._wreg(reg, self._rreg(reg) | mask)

    def _creg(self, reg, mask):
        self._wreg(reg, self._rreg(reg) & (~mask & 0xFF))

    # ---------- init / reset ----------
    def _reset(self):
        if self.rst is not None:
            self.rst.value(0)
            time.sleep_ms(50)
            self.rst.value(1)
            time.sleep_ms(50)

        self._wreg(self.CommandReg, self.PCD_RESETPHASE)
        time.sleep_ms(50)

    def _antenna_on(self):
        if not (self._rreg(self.TxControlReg) & 0x03):
            self._sreg(self.TxControlReg, 0x03)

    def _init(self):
        self._reset()

        # Timer config (commonly used working values)
        self._wreg(self.TModeReg, 0x8D)
        self._wreg(self.TPrescalerReg, 0x3E)
        self._wreg(self.TReloadRegL, 30)
        self._wreg(self.TReloadRegH, 0)

        self._wreg(self.TxASKReg, 0x40)
        self._wreg(self.ModeReg, 0x3D)

        self._antenna_on()

    # ---------- CRC ----------
    def _crc(self, data):
        self._wreg(self.CommandReg, self.PCD_IDLE)
        self._wreg(self.DivIrqReg, 0x04)     # clear CRCIRq
        self._sreg(self.FIFOLevelReg, 0x80)  # flush FIFO

        for b in data:
            self._wreg(self.FIFODataReg, b)

        self._wreg(self.CommandReg, self.PCD_CALCCRC)

        t0 = time.ticks_ms()
        while True:
            n = self._rreg(self.DivIrqReg)
            if n & 0x04:
                break
            if time.ticks_diff(time.ticks_ms(), t0) > 50:
                return (0, 0)

        return (self._rreg(self.CRCResultRegL), self._rreg(self.CRCResultRegH))

    # ---------- core transceive ----------
    def _tocard(self, command, send):
        back = []
        bits = 0
        stat = self.ERR

        irq_en = 0x00
        wait_irq = 0x00

        if command == self.PCD_AUTHENT:
            irq_en = 0x12
            wait_irq = 0x10
        elif command == self.PCD_TRANSCEIVE:
            irq_en = 0x77
            wait_irq = 0x30

        self._wreg(self.ComIEnReg, irq_en | 0x80)
        self._creg(self.ComIrqReg, 0x80)       # clear IRQ flags
        self._sreg(self.FIFOLevelReg, 0x80)    # flush FIFO
        self._wreg(self.CommandReg, self.PCD_IDLE)

        for b in send:
            self._wreg(self.FIFODataReg, b)

        self._wreg(self.CommandReg, command)
        if command == self.PCD_TRANSCEIVE:
            self._sreg(self.BitFramingReg, 0x80)  # StartSend

        t0 = time.ticks_ms()
        while True:
            n = self._rreg(self.ComIrqReg)
            if n & wait_irq:
                break
            if n & 0x01:  # timer
                break
            if time.ticks_diff(time.ticks_ms(), t0) > 50:
                break

        self._creg(self.BitFramingReg, 0x80)     # StopSend

        err = self._rreg(self.ErrorReg)
        if not (err & 0x1B):  # BufferOvfl, ParityErr, ProtocolErr, CollErr
            stat = self.OK

            if command == self.PCD_TRANSCEIVE:
                lvl = self._rreg(self.FIFOLevelReg)
                last = self._rreg(self.ControlReg) & 0x07
                if last:
                    bits = (lvl - 1) * 8 + last
                else:
                    bits = lvl * 8

                if lvl == 0:
                    lvl = 1
                if lvl > 16:
                    lvl = 16

                for _ in range(lvl):
                    back.append(self._rreg(self.FIFODataReg))
        else:
            stat = self.ERR

        return stat, back, bits

    # ---------- public API ----------
    def request(self, req_mode):
        self._wreg(self.BitFramingReg, 0x07)  # 7 bits
        stat, back, bits = self._tocard(self.PCD_TRANSCEIVE, [req_mode])
        if (stat != self.OK) or (bits != 0x10):
            return self.ERR, None
        return self.OK, back[0] if back else None

    def anticoll(self):
        self._wreg(self.BitFramingReg, 0x00)
        stat, back, _ = self._tocard(self.PCD_TRANSCEIVE, [self.ANTICOLL, 0x20])
        if stat != self.OK or len(back) < 5:
            return self.ERR, None

        # BCC check (XOR of 4 UID bytes must equal back[4])
        bcc = 0
        for i in range(4):
            bcc ^= back[i]
        if bcc != back[4]:
            return self.ERR, None

        return self.OK, back[:5]  # UID0..UID3 + BCC

    def select_tag(self, uid5):
        buf = [self.SELECTTAG, 0x70] + list(uid5[:5])
        crc_l, crc_h = self._crc(buf)
        buf += [crc_l, crc_h]
        stat, back, bits = self._tocard(self.PCD_TRANSCEIVE, buf)
        if stat == self.OK and bits == 0x18:
            return self.OK
        return self.ERR

    def auth(self, auth_mode, block_addr, key6, uid5):
        buf = [auth_mode, block_addr] + list(key6[:6]) + list(uid5[:4])
        stat, _, _ = self._tocard(self.PCD_AUTHENT, buf)
        if stat != self.OK:
            return self.ERR
        if not (self._rreg(self.Status2Reg) & 0x08):
            return self.ERR
        return self.OK

    def stop_crypto1(self):
        self._creg(self.Status2Reg, 0x08)

    def read(self, block_addr):
        buf = [self.READ, block_addr]
        crc_l, crc_h = self._crc(buf)
        buf += [crc_l, crc_h]
        stat, back, _ = self._tocard(self.PCD_TRANSCEIVE, buf)
        if stat != self.OK:
            return None
        return bytes(back)

    def halt(self):
        buf = [self.HALT, 0x00]
        crc_l, crc_h = self._crc(buf)
        buf += [crc_l, crc_h]
        self._tocard(self.PCD_TRANSCEIVE, buf)
        self.stop_crypto1()

    # Optional debug helper
    def version(self):
        return self._rreg(self.VersionReg)
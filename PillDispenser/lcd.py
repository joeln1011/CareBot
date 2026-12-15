# lcd.py - 1.8" SPI TFT 128x160 V1.1 driver for CareBot (MicroPython, ESP32)
# ST7735S chip, used sideways: 160 wide, 128 high.
#
# Wiring (module pin -> breadboard hole -> ESP32), same holes the old 0.96" LCD used:
#   GND -> e9 (GND)     VCC -> e10 (3.3V)    SCK -> e11 (D18)    SDA -> e12 (D23)
#   RESET -> e13 (3.3V) A0 -> e14 (D21)      CS -> e15 (D22)     LED -> e16 (3.3V)
# The SD card pins on the other end of the module stay empty.
#
# Works with the same calls as the old lcd.py: init(), message(big, small, colour), rgb().
from machine import Pin, SPI
import framebuf
import time

SCK, MOSI, DC, CS = 18, 23, 21, 22
BAUD = 20_000_000        # lower to 10_000_000 if the picture has speckles
W, H = 160, 128

# Screen settings. If something looks wrong, change one line and upload again
# (or run tft_test.py to check quickly):
#   picture upside down          -> MADCTL = 0x60  (0x68 if red/blue were also swapped)
#   red and blue swapped         -> MADCTL = 0xA8
#   colours look like a negative -> INVERT = True
#   a line of noise on one edge  -> X_OFF, Y_OFF = 1, 2
MADCTL = 0xA0
INVERT = False
X_OFF, Y_OFF = 0, 0

# MISO is not used; park it on input-only GPIO34 so SPI does not grab GPIO19 (stepper 1 IN1)
spi = SPI(2, baudrate=BAUD, polarity=0, phase=0,
          sck=Pin(SCK), mosi=Pin(MOSI), miso=Pin(34))
dc = Pin(DC, Pin.OUT, value=0)
cs = Pin(CS, Pin.OUT, value=1)


def cmd(c, data=None):
    cs(0)
    dc(0)
    spi.write(bytes([c]))
    if data:
        dc(1)
        spi.write(bytes(data))
    cs(1)


def init():
    cmd(0x01)                          # software reset (RESET is tied to 3.3V)
    time.sleep_ms(150)
    cmd(0x11)                          # wake from sleep
    time.sleep_ms(255)
    for c, d in (
        (0xB1, (0x01, 0x2C, 0x2D)),    # frame rate
        (0xB2, (0x01, 0x2C, 0x2D)),
        (0xB3, (0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D)),
        (0xB4, (0x07,)),               # no line inversion
        (0xC0, (0xA2, 0x02, 0x84)),    # power control
        (0xC1, (0xC5,)),
        (0xC2, (0x0A, 0x00)),
        (0xC3, (0x8A, 0x2A)),
        (0xC4, (0x8A, 0xEE)),
        (0xC5, (0x0E,)),               # VCOM
        (0x3A, (0x05,)),               # 16-bit colour
        (0x36, (MADCTL,)),             # orientation and colour order
        (0xE0, (0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D,
                0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10)),   # gamma
        (0xE1, (0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D,
                0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10)),
    ):
        cmd(c, d)
    cmd(0x21 if INVERT else 0x20)
    cmd(0x13)                          # normal display mode
    time.sleep_ms(10)
    cmd(0x29)                          # display on
    time.sleep_ms(100)
    fb.fill(BG)
    show()


def rgb(r, g, b):
    c = ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)
    return ((c & 0xFF) << 8) | (c >> 8)   # swap bytes for the display


# The whole picture is drawn in memory first (160 x 128 x 2 = 40 KB), then sent at once.
buf = bytearray(W * H * 2)
fb = framebuf.FrameBuffer(buf, W, H, framebuf.RGB565)


def show():
    cmd(0x2A, (0, X_OFF, 0, X_OFF + W - 1))
    cmd(0x2B, (0, Y_OFF, 0, Y_OFF + H - 1))
    cmd(0x2C)
    cs(0)
    dc(1)
    spi.write(buf)
    cs(1)


def text(s, x, y, c, scale=1):
    """Draw text with the built-in 8x8 font, `scale` times bigger."""
    if scale == 1:
        fb.text(s, x, y, c)
        return
    n = len(s)
    if not n:
        return
    mono = bytearray(n * 8)
    small = framebuf.FrameBuffer(mono, n * 8, 8, framebuf.MONO_HLSB)
    small.text(s, 0, 0, 1)
    for py in range(8):
        for px in range(n * 8):
            if small.pixel(px, py):
                fb.fill_rect(x + px * scale, y + py * scale, scale, scale, c)


def text_center(s, y, c, scale=1):
    s = s[:W // (8 * scale)]
    text(s, (W - len(s) * 8 * scale) // 2, y, c, scale)


# ---------------- CareBot screen layout ----------------
WHITE = rgb(255, 255, 255)
BLACK = 0
BG = rgb(14, 22, 30)            # dark blue-grey background
BAR = rgb(30, 50, 70)           # top bar
GREEN = rgb(0, 255, 160)
GREY = rgb(120, 140, 160)


def message(big, small="", colour=GREEN):
    """Status screen: CareBot bar on top, big line in the middle, small line under it."""
    fb.fill(BG)
    fb.fill_rect(0, 0, W, 24, BAR)
    text_center("CareBot", 4, WHITE, 2)
    # big line: 2x size if it fits (10 letters), otherwise normal size
    if len(big) * 16 <= W - 8:
        text_center(big, 46, WHITE, 2)
    else:
        text_center(big, 50, WHITE, 1)
    # small line: wraps onto a second line if it is longer than 20 letters
    text_center(small[:20], 80, colour)
    if len(small) > 20:
        text_center(small[20:40], 92, colour)
    fb.hline(8, 112, W - 16, BAR)
    text_center("Pill Station", 116, GREY)
    show()

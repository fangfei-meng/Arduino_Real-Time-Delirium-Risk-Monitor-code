# Pico RP2040 — UART receiver + SSD1306 (SPI) display + WS2812 white
# Shows a single centered value per page; the third line displays the unit label.
# Brightness of WS2812 is driven by pn/pr (from UNO).

import time, ujson as json
from machine import Pin, SPI, UART
import rp2, array
from ssd1306 import SSD1306_SPI

# ---------------- WS2812 (PIO) ----------------
NUM_LED = 12
PIN_WS  = 18
brightness = 0.02  # 0..1

@rp2.asm_pio(sideset_init=rp2.PIO.OUT_LOW, out_shiftdir=rp2.PIO.SHIFT_LEFT, autopull=True, pull_thresh=24)
def ws2812():
    T1 = 2; T2 = 5; T3 = 3
    wrap_target()
    label("bitloop")
    out(x, 1).side(0)[T3 - 1]
    jmp(not_x, "do_zero").side(1)[T1 - 1]
    jmp("bitloop").side(1)[T2 - 1]
    label("do_zero")
    nop().side(0)[T2 - 1]
    wrap()

sm = rp2.StateMachine(0, ws2812, freq=8_000_000, sideset_base=Pin(PIN_WS))
sm.active(1)
_led_buf = array.array("I", [0 for _ in range(NUM_LED)])

def _ws_show():
    dim = array.array("I", [0 for _ in range(NUM_LED)])
    for i, c in enumerate(_led_buf):
        r = int(((c >> 8) & 0xFF) * brightness)
        g = int(((c >> 16) & 0xFF) * brightness)
        b = int((c & 0xFF) * brightness)
        dim[i] = (g<<16) + (r<<8) + b
    sm.put(dim, 8)
    time.sleep_ms(10)

def _ws_set(i, color): _led_buf[i] = (color[1]<<16) + (color[0]<<8) + color[2]
def _ws_fill(color):
    for i in range(NUM_LED): _ws_set(i, color)

def set_white_by_brightness():
    _ws_fill((255, 255, 255))
    _ws_show()

# ---------------- SSD1306 over SPI ----------------
spi = SPI(1, 1_000_000, mosi=Pin(11, Pin.OUT), sck=Pin(10, Pin.OUT))
oled = SSD1306_SPI(width=128, height=32, spi=spi, dc=Pin(9), res=Pin(8), cs=Pin(17))

# ---------------- UART ----------------
UART_ID = 0
BAUD    = 115200
UART_TX = 0   # optional to UNO D0
UART_RX = 1   # from UNO D1
uart = UART(UART_ID, BAUD, tx=Pin(UART_TX), rx=Pin(UART_RX))

# ---------------- Buttons (optional) ----------------
PIN_K1 = 12
PIN_K2 = 13
_btn_last_ms = 0

# ---------------- Live data ----------------
latest = {
    "mr":  None,   # mic raw (ADC)
    "t":   None,   # temp C
    "ldr": None,   # light level (ADC 0..1023)
    "hr":  None,   # heart rate (bpm)
    "spo2":None,   # SpO2 (%)
    "pr":  None,   # pot raw (fallback)
    "pn":  None,   # pot 0..1 (preferred)
}

# Page definitions: title, key, formatter
PAGES = [
    ("Mic Raw",  "mr",   lambda v: "%d"   % int(v)),
    ("Temp C",   "t",    lambda v: "%.1f" % float(v)),
    ("LDR",      "ldr",  lambda v: "%d"   % int(v) if v is not None else "null"),
    ("HR",       "hr",   lambda v: "%d"   % int(v) if v is not None else "null"),
    ("SpO2",     "spo2", lambda v: "%d"   % int(v) if v is not None else "null"),
]
page_idx = 0

# Unit labels for the third line
UNIT_MAP = {
    "mr":   "ADC",
    "t":    "degC",
    "ldr":  "ADC",
    "hr":   "bpm",
    "spo2": "%",
}

def _center(y, s):
    s = str(s)
    x = max(0, (128 - 6*len(s)) // 2)
    oled.text(s, x, y)

def draw_page():
    """Title (line 1) + single value (line 2) + unit label (line 3)."""
    oled.fill(0)
    title, key, fmt = PAGES[page_idx]
    _center(0, title)

    v = latest.get(key, None)
    if v is None:
        txt = "null"
    else:
        try:
            txt = fmt(v)
        except:
            txt = "null"
    _center(14, txt)

    unit = UNIT_MAP.get(key, "")
    if unit:
        _center(24, unit)
    oled.show()

def _debounced():
    global _btn_last_ms
    now = time.ticks_ms()
    if time.ticks_diff(now, _btn_last_ms) > 180:
        _btn_last_ms = now
        return True
    return False

def _k1_irq(p):
    global page_idx
    if _debounced():
        page_idx = (page_idx - 1) % len(PAGES)
        draw_page()

def _k2_irq(p):
    global page_idx
    if _debounced():
        page_idx = (page_idx + 1) % len(PAGES)
        draw_page()

# ---------------- Brightness from pn/pr ----------------
PR_MAX_3V3 = 1023 * 3.3 / 5.0

def _clamp01(x):
    try:
        if x is None: return None
        x = float(x)
        if x < 0: return 0.0
        if x > 1: return 1.0
        return x
    except:
        return None

def update_brightness_from_pot():
    """Low-pass brightness toward target derived from pn/pr."""
    global brightness
    target = _clamp01(latest.get("pn", None))
    if target is None:
        pr = latest.get("pr", None)
        if pr is not None:
            try:
                target = _clamp01(pr / PR_MAX_3V3)
            except:
                target = None
    if target is None:
        return
    alpha = 0.15
    brightness = (1 - alpha) * float(brightness) + alpha * float(target)
    set_white_by_brightness()

# ---------------- UART loop ----------------
def uart_poll_loop():
    buf = b""
    last_beat = time.ticks_ms()
    while True:
        if uart.any():
            buf += uart.read()
            while b"\n" in buf:
                line, _, buf = buf.partition(b"\n")
                s = line.decode("utf-8", "ignore").strip()
                if not s:
                    continue
                if s.startswith("{") and s.endswith("}"):
                    try:
                        d = json.loads(s)
                        for k in latest:
                            if k in d:
                                latest[k] = d[k]
                        draw_page()
                        update_brightness_from_pot()
                        try:
                            uart.write(b"OK\n")
                        except:
                            pass
                    except:
                        pass
        now = time.ticks_ms()
        if time.ticks_diff(now, last_beat) > 2000:
            try:
                uart.write(b"ALIVE\n")
            except:
                pass
            last_beat = now
        time.sleep_ms(5)

def main():
    oled.fill(0); _center(10, "UART Display"); _center(20, "Ready"); oled.show()
    try:
        k1 = Pin(PIN_K1, Pin.IN, Pin.PULL_UP)
        k2 = Pin(PIN_K2, Pin.IN, Pin.PULL_UP)
        k1.irq(trigger=Pin.IRQ_FALLING, handler=_k1_irq)
        k2.irq(trigger=Pin.IRQ_FALLING, handler=_k2_irq)
    except:
        pass
    set_white_by_brightness()
    draw_page()
    uart_poll_loop()

if __name__ == "__main__":
    main()

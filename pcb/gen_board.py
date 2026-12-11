"""Generate the WeAct H743 flight controller carrier board as a KiCad
project: carrier.kicad_pcb (parts placed, nets assigned, not yet routed)
and carrier.kicad_pro (net classes and design rules).

route.py then autoroutes it with Freerouting and pours ground. Run
build.ps1 to do the whole thing and get Gerbers.

Coordinates below are mm on the carrier seen from the top, origin at its
top-left corner, y down. The top edge is the front: the three IMUs sit
there, with the WeAct board behind them and its USB-C/microSD at the back
edge.
"""
import json
import os
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
NAME = 'carrier'
OX, OY = 50.0, 40.0          # where the carrier sits on the KiCad page
W, H = 100.0, 100.0          # board size (JLCPCB's cheapest size is up to 100 x 100)
PITCH = 2.54

# ------------------------------------------------------------------ nets
# wide tracks for these. +3V3 only feeds sensors (a few mA), so it stays thin
POWER_NETS = ['GND', '+5V', '5V_IN', 'SERVO_V', 'VBAT']
nets = ['']


def net(name):
    if name is None:
        return None
    if name not in nets:
        nets.append(name)
    return name


def uid():
    return str(uuid.uuid4())


def q(s):
    return '"%s"' % s.replace('"', '\\"')


def font(size=1.0, thick=0.16, justify=None):
    j = ' (justify %s)' % justify if justify else ''
    return '(effects (font (size %g %g) (thickness %g))%s)' % (size, size, thick, j)


# ------------------------------------------------------------ footprints
class FP:
    """A footprint at (x, y) carrier coordinates; parts inside are relative"""

    def __init__(self, ref, value, x, y, smd=False, ref_silk=False, ref_at=(0, -2)):
        self.ref, self.value, self.x, self.y, self.smd = ref, value, x, y, smd
        self.items = []
        layer = 'F.SilkS' if ref_silk else 'F.Fab'
        size = 0.8 if ref_silk else 1.0
        self.props = [
            '(property "Reference" %s (at %g %g 0) (layer "%s") (uuid "%s") %s)'
            % (q(ref), ref_at[0], ref_at[1], layer, uid(), font(size, 0.15)),
            '(property "Value" %s (at 0 2 0) (layer "F.Fab") (uuid "%s") %s)'
            % (q(value), uid(), font(1.0, 0.15)),
        ]

    def th(self, num, dx, dy, netname=None, square=False, size=1.7, drill=1.0):
        shape = 'rect' if square else 'circle'
        n = ' (net %d %s)' % (nets.index(net(netname)), q(netname)) if netname else ''
        self.items.append('(pad %s thru_hole %s (at %g %g) (size %g %g) (drill %g) '
                          '(layers "*.Cu" "*.Mask")%s (uuid "%s"))'
                          % (q(str(num)), shape, dx, dy, size, size, drill, n, uid()))

    def smdpad(self, num, dx, dy, w, h, netname=None):
        n = ' (net %d %s)' % (nets.index(net(netname)), q(netname)) if netname else ''
        self.items.append('(pad %s smd roundrect (at %g %g) (size %g %g) '
                          '(layers "F.Cu" "F.Paste" "F.Mask") (roundrect_rratio 0.25)%s (uuid "%s"))'
                          % (q(str(num)), dx, dy, w, h, n, uid()))

    def line(self, x1, y1, x2, y2, layer='F.SilkS', w=0.15):
        self.items.append('(fp_line (start %g %g) (end %g %g) (stroke (width %g) (type solid)) '
                          '(layer "%s") (uuid "%s"))' % (x1, y1, x2, y2, w, layer, uid()))

    def rect(self, x1, y1, x2, y2, layer='F.SilkS', w=0.15):
        self.items.append('(fp_rect (start %g %g) (end %g %g) (stroke (width %g) (type solid)) '
                          '(fill none) (layer "%s") (uuid "%s"))' % (x1, y1, x2, y2, w, layer, uid()))

    def circle(self, cx, cy, r, layer='F.SilkS', w=0.15):
        self.items.append('(fp_circle (center %g %g) (end %g %g) (stroke (width %g) (type solid)) '
                          '(fill none) (layer "%s") (uuid "%s"))' % (cx, cy, cx + r, cy, w, layer, uid()))

    def poly(self, pts, layer='F.SilkS'):
        xy = ' '.join('(xy %g %g)' % p for p in pts)
        self.items.append('(fp_poly (pts %s) (stroke (width 0.1) (type solid)) (fill solid) '
                          '(layer "%s") (uuid "%s"))' % (xy, layer, uid()))

    def text(self, s, dx, dy, size=1.0, angle=0, justify=None, layer='F.SilkS', thick=0.16):
        self.items.append('(fp_text user %s (at %g %g %g) (layer "%s") (uuid "%s") %s)'
                          % (q(s), dx, dy, angle, layer, uid(), font(size, thick, justify)))

    def sexpr(self):
        attr = 'smd' if self.smd else 'through_hole'
        body = '\n\t\t'.join(self.props + ['(attr %s)' % attr] + self.items)
        return ('\t(footprint %s\n\t\t(layer "F.Cu")\n\t\t(uuid "%s")\n\t\t(at %g %g)\n\t\t%s\n\t)'
                % (q('Carrier:' + self.value.replace(' ', '_')), uid(), OX + self.x, OY + self.y, body))


footprints = []
board_text = []


def add(fp):
    footprints.append(fp)
    return fp


def gr_text(s, x, y, size=1.0, angle=0, justify=None, thick=0.16):
    board_text.append('\t(gr_text %s (at %g %g %g) (layer "F.SilkS") (uuid "%s") %s)'
                      % (q(s), OX + x, OY + y, angle, uid(), font(size, thick, justify)))


# --------------------------------------------------------- part helpers
def header(ref, title, x, y, pins):
    """Single row header, pin 1 (square) at (x, y), the rest to the right.
    pins: [(label, net)]. Title above, pin names written downwards below"""
    fp = add(FP(ref, title, x, y, ref_at=(0, -4)))
    n = len(pins)
    for i, (label, netname) in enumerate(pins):
        fp.th(i + 1, i * PITCH, 0, netname, square=(i == 0))
        fp.text(label, i * PITCH, 1.5, size=0.9, angle=90, justify='right', thick=0.15)
    fp.rect(-1.27, -1.27, (n - 1) * PITCH + 1.27, 1.27)
    fp.text(title, -1.27, -2.2, size=1.0, justify='left')
    return fp


def resistor(ref, value, x, y, n1, n2):
    fp = add(FP(ref, value, x, y, smd=True, ref_silk=True, ref_at=(0, -1.75)))
    fp.smdpad(1, -1.0, 0, 1.2, 1.3, n1)
    fp.smdpad(2, 1.0, 0, 1.2, 1.3, n2)
    fp.line(-0.25, -0.85, 0.25, -0.85)
    fp.line(-0.25, 0.85, 0.25, 0.85)
    return fp


def diode_sma(ref, value, x, y, k, a):
    fp = add(FP(ref, value, x, y, smd=True, ref_silk=True, ref_at=(0, -2.4)))
    fp.smdpad(1, -2.0, 0, 2.5, 1.8, k)        # cathode
    fp.smdpad(2, 2.0, 0, 2.5, 1.8, a)
    fp.line(-3.5, -1.5, -3.5, 1.5, w=0.3)       # cathode bar
    fp.line(-0.6, -1.5, 0.6, -1.5)
    fp.line(-0.6, 1.5, 0.6, 1.5)
    return fp


def diode_sod123(ref, value, x, y, k, a):
    fp = add(FP(ref, value, x, y, smd=True, ref_silk=True, ref_at=(0, -1.6)))
    fp.smdpad(1, -1.65, 0, 0.9, 1.2, k)
    fp.smdpad(2, 1.65, 0, 0.9, 1.2, a)
    fp.line(-2.45, -0.8, -2.45, 0.8, w=0.25)
    return fp


def sot23(ref, value, x, y, n1, n2, n3):
    fp = add(FP(ref, value, x, y, smd=True, ref_silk=True, ref_at=(0, -2.2)))
    fp.smdpad(1, -0.9375, -0.95, 1.475, 0.6, n1)
    fp.smdpad(2, -0.9375, 0.95, 1.475, 0.6, n2)
    fp.smdpad(3, 0.9375, 0, 1.475, 0.6, n3)
    fp.line(-0.2, -1.55, 0.2, -1.55)
    fp.line(-0.2, 1.55, 0.2, 1.55)
    return fp


def jumper(ref, value, x, y, n1, n2):
    fp = add(FP(ref, value, x, y, smd=True, ref_silk=True, ref_at=(0, -1.6)))
    fp.smdpad(1, -0.65, 0, 1.0, 1.5, n1)
    fp.smdpad(2, 0.65, 0, 1.0, 1.5, n2)
    fp.rect(-1.4, -1.0, 1.4, 1.0)
    return fp


def hole(ref, x, y, pad=6.0):
    fp = add(FP(ref, 'M3 hole', x, y))
    fp.th(1, 0, 0, 'GND', size=pad, drill=3.2)
    return fp


# ------------------------------------------------------------ the WeAct
# WeAct MiniSTM32H7xx V1.2 (Hardware/STM32H7xx_BoardShape V12.pdf):
# 40.64 x 66.88 mm, two 2x22 headers on 2.54 mm, first row 6.77 mm from the
# top (TFT) edge, header columns 2.54 and 5.08 mm in from each long edge,
# M3 holes 3.81 mm in and 2.75 mm from the ends. Seen from the top, P2 is
# the left header with its odd pins in the inner column, and P1 the right
# header with its odd pins in the outer column (from the pin labels on the
# underside). Headers as on WeAct's schematic, pin 1 first:
P1 = ['GND', '5V', 'PE1', 'PE0', 'PB9', 'PB8', 'PB7', 'PB6', 'PB5', 'PB4',
      'PB3', 'PD7', 'PD6', 'PD5', 'PD4', 'PD3', 'PD2', 'PD1', 'PD0', 'PC12',
      'PC11', 'PC10', 'PA15', 'PA12', 'PA11', 'PA10', 'PA9', 'PA8', 'PC9', 'PC8',
      'PC7', 'PC6', 'PD15', 'PD14', 'PD13', 'PD12', 'PD11', 'PD10', 'PD9', 'PD8',
      'PB15', 'PB14', 'PB13', 'PB12']
P2 = ['GND', '3V3', 'PE2', 'PE3', 'PE4', 'PE5', 'PE6', 'VBAT', 'PC13', 'NRST',
      'PC0', 'PC1', 'PC2', 'PC3', 'GND', 'VREF+', 'PA0', 'PA1', 'PA2', 'PA3',
      'PA4', 'PA5', 'PA6', 'PA7', 'PC4', 'PC5', 'PB0', 'PB1', 'PB2', 'PE7',
      'PE8', 'PE9', 'PE10', 'PE11', 'PE12', 'PE13', 'PE14', 'PE15', 'PB10', 'PB11',
      '3V3', '5V', 'GND', 'GND']

# what each MCU pin does on this board (matches the WeActH743 hwdef, plus
# the extra ports this board adds)
PIN_NET = {
    'GND': 'GND', '5V': '+5V', '3V3': '+3V3',
    # IMUs, each on its own SPI bus
    'PA4': 'IMU1_CS', 'PA5': 'IMU1_SCK', 'PA6': 'IMU1_MISO', 'PA7': 'IMU1_MOSI',
    'PB12': 'IMU2_CS', 'PB13': 'IMU2_SCK', 'PB14': 'IMU2_MISO', 'PB15': 'IMU2_MOSI',
    'PE15': 'IMU3_CS', 'PE12': 'IMU3_SCK', 'PE13': 'IMU3_MISO', 'PE14': 'IMU3_MOSI',
    # motors: TIM3, TIM2, and TIM4 for 7-10
    'PB0': 'M1', 'PB1': 'M2', 'PA0': 'M3', 'PA1': 'M4', 'PA2': 'M5', 'PA3': 'M6',
    'PD12': 'M7', 'PD13': 'M8', 'PD14': 'M9', 'PD15': 'M10',
    # serial ports
    'PA9': 'TEL1_TX', 'PA10': 'TEL1_RX',      # USART1, SERIAL1
    'PD8': 'TEL2_TX', 'PD9': 'TEL2_RX',       # USART3, SERIAL2
    'PD5': 'GPS_TX', 'PD6': 'GPS_RX',         # USART2, SERIAL3
    'PC6': 'RC_TX', 'PC7': 'RC_RX',           # USART6, SERIAL4
    'PD1': 'SER5_TX', 'PD0': 'SER5_RX',       # UART4, new SERIAL5
    'PE8': 'SER6_TX', 'PE7': 'SER6_RX',       # UART7, new SERIAL6
    'PE1': 'SER7_TX', 'PE0': 'SER7_RX',       # UART8, new SERIAL7
    # I2C
    'PB8': 'I2C1_SCL', 'PB9': 'I2C1_SDA',
    'PB10': 'I2C2_SCL', 'PB11': 'I2C2_SDA',
    # analog: battery from a power module or the divider, two spare inputs
    'PC0': 'BATT_V', 'PC1': 'BATT_I', 'PC4': 'ADC1', 'PC5': 'ADC2',
    # buzzer and spare outputs
    'PE5': 'BUZ', 'PE9': 'AUX1', 'PE11': 'AUX2', 'PE6': 'AUX3',
}

WX, WY = (W - 40.64) / 2, H - 66.88     # WeAct top-left corner: USB edge flush with the back


def weact_pin(header, n):
    """Carrier position of WeAct header pin n (1-44)"""
    row = (n + 1) // 2
    y = WY + 6.77 + PITCH * (row - 1)
    odd = n % 2 == 1
    if header == 'P2':
        x = WX + (5.08 if odd else 2.54)
    else:
        x = WX + 40.64 - (2.54 if odd else 5.08)
    return x, y


# The WeAct joins its two 5V pins itself, so only P1-2 is wired here
UNWIRED = {('P2', 42)}

weact = add(FP('U1', 'WeAct MiniSTM32H743', WX, WY, ref_at=(20.32, 33)))
for hdr, names in (('P2', P2), ('P1', P1)):
    for n, pin in enumerate(names, 1):
        x, y = weact_pin(hdr, n)
        netname = None if (hdr, n) in UNWIRED else PIN_NET.get(pin)
        weact.th('%s-%d' % (hdr, n), x - WX, y - WY, netname, square=(n == 1))
# outline of the WeAct board (kept just inside the board edge) and its sockets
weact.rect(0, 0, 40.64, 66.88 - 0.4)
for x0 in (1.27, 40.64 - 6.35):
    weact.rect(x0, 6.77 - 1.27, x0 + 5.08, 6.77 + 21 * PITCH + 1.27, w=0.12)
weact.text('WeAct MiniSTM32H743', 20.32, 3.4, size=1.4, thick=0.22)
weact.text('buttons / TFT end', 20.32, 5.6, size=0.9, thick=0.15)
weact.text('USB-C + microSD this edge', 20.32, 64.3, size=1.0)
for hdr in ('P2', 'P1'):     # a dot beside each pin 1, inside the outline
    x, y = weact_pin(hdr, 1)
    weact.circle(x - WX + 1.6, y - WY, 0.3, w=0.3)
# standoff holes of the WeAct (Ø3.1), plated to GND
for hx, hy in ((3.81, 2.75), (40.64 - 3.81, 2.75), (3.81, 66.88 - 2.75), (40.64 - 3.81, 66.88 - 2.75)):
    weact.th('H', hx, hy, 'GND', size=4.5, drill=3.2)

# ------------------------------------------------------------- the IMUs
# SmartElex LSM6DSO (SparkFun Qwiic 6DoF layout): 25.4 mm square, two rows
# of six pins 0.9" apart. Mounted with the INT row to the front so the
# chip's X arrow points forward, all three the same way.
IMU_TOP = ['INT2', 'INT1', 'OCX', 'SCX', 'SDIX', 'SDOX']
IMU_BOTTOM = ['GND', '3V3', 'SDA', 'SCL', 'SDO', 'CS']
IMU_Y = 2.5 + 12.7
IMUS = [('IMU1', 'SPI1', 20.7), ('IMU3', 'SPI4', 50.0), ('IMU2', 'SPI2', 79.3)]
for name, bus, cx in IMUS:
    fp = add(FP(name.replace('IMU', 'M'), 'LSM6DSO SmartElex', cx, IMU_Y, ref_at=(0, 3)))
    sig = {'GND': 'GND', '3V3': '+3V3', 'SDA': name + '_MOSI', 'SCL': name + '_SCK',
           'SDO': name + '_MISO', 'CS': name + '_CS'}
    for k in range(6):
        dx = (k - 2.5) * PITCH
        fp.th('T%d' % (k + 1), dx, -11.43, None)
        fp.th(k + 1, dx, 11.43, sig[IMU_BOTTOM[k]], square=(k == 0))
        fp.text(IMU_BOTTOM[k], dx, 9.9, size=0.8, angle=90, justify='left', thick=0.15)
    fp.rect(-12.7, -12.7, 12.7, 12.7)
    for sx in (-1, 1):                      # the module's own corner holes
        for sy in (-1, 1):
            fp.circle(sx * 10.2, sy * 10.2, 1.6, w=0.12)
    fp.text('%s (%s)' % (name, bus), 0, -4.5, size=1.4, thick=0.22)
    fp.text('INT row to front', 0, -2.2, size=0.9)
    # X arrow pointing to the front
    fp.line(0, 3.5, 0, 0.6, w=0.3)
    fp.poly([(0, -0.4), (-0.9, 1.2), (0.9, 1.2)])
    fp.text('X', 1.6, 1.8, size=1.2, thick=0.2)

# a 100 nF cap at each IMU's power pins
for i, (name, bus, cx) in enumerate(IMUS):
    resistor('C%d' % (3 + i), '100nF', cx - 5.08, 30.6, '+3V3', 'GND')

# ------------------------------------------------------- left side (P2)
# motors: 3 rows x 10, signal / servo rail / ground
mot = add(FP('J1', 'MOTORS', 3.0, 34.0, ref_at=(0, -4)))
for i in range(10):
    x = i * PITCH
    mot.th('S%d' % (i + 1), x, 0, 'M%d' % (i + 1), square=(i == 0))
    mot.th('V%d' % (i + 1), x, PITCH, 'SERVO_V')
    mot.th('G%d' % (i + 1), x, 2 * PITCH, 'GND')
    mot.text(str(i + 1), x, -1.9, size=0.9, thick=0.15)
mot.rect(-1.27, -1.27, 9 * PITCH + 1.27, 2 * PITCH + 1.27)
for r, label in enumerate(('S', '+', '-')):
    mot.text(label, 9 * PITCH + 2.1, r * PITCH, size=1.0)
mot.text('MOTORS / SERVOS', -1.27, 2 * PITCH + 2.3, size=1.0, justify='left')

header('J2', 'POWER MODULE', 3.0, 49.0,
       [('5V', '5V_IN'), ('5V', '5V_IN'), ('CUR', 'BATT_I'), ('VOL', 'BATT_V'), ('GND', 'GND'), ('GND', 'GND')])
header('J3', '5V IN', 19.8, 49.0, [('5V', '5V_IN'), ('GND', 'GND')])
# no separate servo rail input: plug a BEC into any spare + / - pair on J1,
# or bridge JP1 to feed the rail from the board's 5V
# the buzzer runs from the battery-side 5V (J2/J3), which passes right by;
# it stays silent on USB alone
header('J5', 'BUZZER', 3.0, 59.5, [('+5V', '5V_IN'), ('-', 'BUZ_N')])
header('J6', 'VBAT', 11.0, 59.5, [('BAT+', 'VBAT'), ('GND', 'GND')])
# battery divider beside J6, so only the thin BATT_V crosses to the MCU
resistor('R1', '10k', 20.0, 57.6, 'VBAT', 'BATT_V')
resistor('R2', '1k', 20.0, 61.6, 'BATT_V', 'GND')
header('J7', 'ADC 3.3V', 3.0, 70.0, [('3V3', '+3V3'), ('AD1', 'ADC1'), ('AD2', 'ADC2'), ('GND', 'GND')])
header('J8', 'I2C2', 15.5, 70.0, [('3V3', '+3V3'), ('SCL', 'I2C2_SCL'), ('SDA', 'I2C2_SDA'), ('GND', 'GND')])

# ------------------------------------------------------ right side (P1)
RX0, RX1 = 73.0, 85.5
header('J11', 'GPS  SERIAL3', RX0, 35.5,
       [('5V', '+5V'), ('TX', 'GPS_TX'), ('RX', 'GPS_RX'), ('SCL', 'I2C1_SCL'), ('SDA', 'I2C1_SDA'), ('GND', 'GND')])
header('J12', 'TELEM1 S1', RX0, 45.0, [('5V', '+5V'), ('TX', 'TEL1_TX'), ('RX', 'TEL1_RX'), ('GND', 'GND')])
header('J13', 'TELEM2 S2', RX1, 45.0, [('5V', '+5V'), ('TX', 'TEL2_TX'), ('RX', 'TEL2_RX'), ('GND', 'GND')])
header('J14', 'RC  S4', RX0, 54.5, [('5V', '+5V'), ('TX', 'RC_TX'), ('RX', 'RC_RX'), ('GND', 'GND')])
header('J15', 'I2C1', RX1, 54.5, [('3V3', '+3V3'), ('SCL', 'I2C1_SCL'), ('SDA', 'I2C1_SDA'), ('GND', 'GND')])
header('J16', 'SERIAL5', RX0, 64.0, [('5V', '+5V'), ('TX', 'SER5_TX'), ('RX', 'SER5_RX'), ('GND', 'GND')])
header('J17', 'SERIAL7', RX1, 64.0, [('5V', '+5V'), ('TX', 'SER7_TX'), ('RX', 'SER7_RX'), ('GND', 'GND')])
# these come from P2 but the left side is full, so they cross under the WeAct
header('J9', 'AUX OUT', RX0, 73.5, [('5V', '+5V'), ('A1', 'AUX1'), ('A2', 'AUX2'), ('A3', 'AUX3'), ('GND', 'GND')])
header('J10', 'SERIAL6', RX1 + 1.0, 73.5, [('5V', '+5V'), ('TX', 'SER6_TX'), ('RX', 'SER6_RX'), ('GND', 'GND')])

# --------------------------------------- small parts, under the WeAct
SX = 40.5
diode_sma('D1', 'SS34', SX + 1.5, 45.0, '+5V', '5V_IN')     # 5V input into the board, no backfeed
resistor('C1', '10uF', SX, 50.0, '+5V', 'GND')
resistor('C2', '10uF', SX, 53.5, '+3V3', 'GND')
resistor('R3', '100R', SX, 66.0, 'BUZ', 'BUZ_G')             # buzzer driver
resistor('R4', '10k', SX, 69.5, 'BUZ_G', 'GND')
sot23('Q1', 'AO3400', SX + 6.0, 67.5, 'BUZ_G', 'GND', 'BUZ_N')
diode_sod123('D2', '1N4148W', SX + 1.0, 74.0, '5V_IN', 'BUZ_N')
SX2 = 56.5
resistor('R5', '2k2', SX2, 45.0, 'I2C1_SCL', '+3V3')          # optional I2C pull-ups
resistor('R6', '2k2', SX2, 48.5, 'I2C1_SDA', '+3V3')
resistor('R7', '2k2', SX2, 52.0, 'I2C2_SCL', '+3V3')
resistor('R8', '2k2', SX2, 55.5, 'I2C2_SDA', '+3V3')
jumper('JP1', 'SERVO_V=5V', SX2, 60.5, 'SERVO_V', '+5V')       # bridge to feed the servo rail from 5V
gr_text('parts under the WeAct: fit before', 50.0, 80.0, size=0.9)
gr_text('plugging it in. R5-R8: only if the', 50.0, 81.6, size=0.9)
gr_text('I2C modules have no pull-ups.', 50.0, 83.2, size=0.9)
gr_text('JP1 bridged = servo rail from 5V', 50.0, 84.8, size=0.9)

# ------------------------------------------------------- holes and text
for i, (hx, hy) in enumerate(((3.5, 3.5), (W - 3.5, 3.5), (3.5, H - 3.5), (W - 3.5, H - 3.5))):
    hole('H%d' % (i + 1), hx, hy)

TX_ = 14.5      # notes in the empty bottom-left corner
gr_text('FRONT', TX_, 83.0, size=1.6, thick=0.25)
board_text.append('\t(gr_poly (pts (xy %g %g) (xy %g %g) (xy %g %g)) (stroke (width 0.1) (type solid)) '
                  '(fill yes) (layer "F.SilkS") (uuid "%s"))'
                  % (OX + TX_, OY + 77.5, OX + TX_ - 2.0, OY + 81.0, OX + TX_ + 2.0, OY + 81.0, uid()))
gr_text('H743 FC carrier v1', TX_, 86.0, size=1.2, thick=0.2)
gr_text('3x LSM6DSO', TX_, 88.0, size=1.0)
gr_text('TX/RX = flight controller side', TX_, 90.5, size=0.8, thick=0.15)
gr_text('5V: from J2/J3, or USB', TX_, 92.0, size=0.8, thick=0.15)
gr_text('R1/R2 only without power module', TX_, 76.0, size=0.8, thick=0.15)


# ----------------------------------------------------------------- write
def write():
    netdefs = '\n'.join('\t(net %d %s)' % (i, q(n)) for i, n in enumerate(nets))
    edge = ('\t(gr_rect (start %g %g) (end %g %g) (stroke (width 0.1) (type default)) (fill none) '
            '(layer "Edge.Cuts") (uuid "%s"))' % (OX, OY, OX + W, OY + H, uid()))
    layers = '''	(layers
		(0 "F.Cu" signal)
		(31 "B.Cu" signal)
		(32 "B.Adhes" user "B.Adhesive")
		(33 "F.Adhes" user "F.Adhesive")
		(34 "B.Paste" user)
		(35 "F.Paste" user)
		(36 "B.SilkS" user "B.Silkscreen")
		(37 "F.SilkS" user "F.Silkscreen")
		(38 "B.Mask" user)
		(39 "F.Mask" user)
		(40 "Dwgs.User" user "User.Drawings")
		(41 "Cmts.User" user "User.Comments")
		(42 "Eco1.User" user "User.Eco1")
		(43 "Eco2.User" user "User.Eco2")
		(44 "Edge.Cuts" user)
		(45 "Margin" user)
		(46 "B.CrtYd" user "B.Courtyard")
		(47 "F.CrtYd" user "F.Courtyard")
		(48 "B.Fab" user)
		(49 "F.Fab" user)
	)'''
    pcb = '\n'.join([
        '(kicad_pcb',
        '\t(version 20240108)',
        '\t(generator "carrier_gen")',
        '\t(generator_version "8.0")',
        '\t(general (thickness 1.6) (legacy_teardrops no))',
        '\t(paper "A4")',
        layers,
        '\t(setup (pad_to_mask_clearance 0))',
        netdefs,
        '\n'.join(fp.sexpr() for fp in footprints),
        edge,
        '\n'.join(board_text),
        ')',
    ])
    with open(os.path.join(HERE, NAME + '.kicad_pcb'), 'w', newline='\n') as f:
        f.write(pcb + '\n')

    def nc(name, width, clearance, via, drill):
        return {'name': name, 'clearance': clearance, 'track_width': width,
                'via_diameter': via, 'via_drill': drill,
                'microvia_diameter': 0.3, 'microvia_drill': 0.1,
                'diff_pair_width': 0.2, 'diff_pair_gap': 0.25, 'diff_pair_via_gap': 0.25,
                'bus_width': 12, 'wire_width': 6, 'line_style': 0,
                'pcb_color': 'rgba(0, 0, 0, 0.000)', 'schematic_color': 'rgba(0, 0, 0, 0.000)'}

    pro = {
        'board': {'design_settings': {
            'defaults': {'board_outline_line_width': 0.1, 'copper_line_width': 0.2,
                         'silk_line_width': 0.15, 'silk_text_size_h': 1.0, 'silk_text_size_v': 1.0,
                         'silk_text_thickness': 0.16},
            'rules': {'min_clearance': 0.2, 'min_copper_edge_clearance': 0.3,
                      'min_track_width': 0.2, 'min_via_diameter': 0.5,
                      'min_via_annular_width': 0.1, 'min_through_hole_diameter': 0.3,
                      'min_hole_to_hole': 0.25, 'min_hole_clearance': 0.25,
                      'min_silk_clearance': 0.0, 'min_text_height': 0.8, 'min_text_thickness': 0.08},
        }},
        'meta': {'filename': NAME + '.kicad_pro', 'version': 1},
        'net_settings': {
            'classes': [nc('Default', 0.25, 0.2, 0.6, 0.3), nc('Power', 0.5, 0.2, 0.8, 0.4)],
            'meta': {'version': 3},
            'netclass_patterns': [{'netclass': 'Power', 'pattern': n} for n in POWER_NETS],
        },
    }
    with open(os.path.join(HERE, NAME + '.kicad_pro'), 'w', newline='\n') as f:
        json.dump(pro, f, indent=2)
    print('%d footprints, %d nets -> %s.kicad_pcb' % (len(footprints), len(nets) - 1, NAME))


if __name__ == '__main__':
    write()

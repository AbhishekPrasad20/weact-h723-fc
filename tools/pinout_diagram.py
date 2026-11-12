"""Draw the board's pinout: every header pin with what it does in the
firmware, plus a card per module showing which pin goes where. The pin
functions are read from the hwdef, so rerun it after changing pins:
    python pinout_diagram.py
Writes docs/weact-h723-pinout.svg, and a PNG of it through headless Chrome
or Edge. Plain Python, no packages needed.
"""
import datetime
import html
import os
import re
import subprocess

GFG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# the ArduPilot clone if there is one, else the copy in ardupilot-port/
HWDEF = os.path.join(GFG, 'ardupilot', 'libraries', 'AP_HAL_ChibiOS', 'hwdef',
                     'WeActH723-ExtFlash', 'hwdef.dat')
if not os.path.exists(HWDEF):
    HWDEF = os.path.join(GFG, 'ardupilot-port', 'hwdef', 'WeActH723-ExtFlash', 'hwdef.dat')
OUT = os.path.join(GFG, 'docs', 'weact-h723-pinout')
BROWSERS = [r'C:\Program Files\Google\Chrome\Application\chrome.exe',
            r'C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe']

# Headers as drawn on WeAct's schematic (STM32H7xx V1.2, I/O PIN): pin 1
# first, odd pins in the left column and even pins in the right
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

# what each serial port is set up for in the parameters (SERIALn_PROTOCOL)
SERIAL_ROLES = {1: ('Telem1', 'telem'), 2: ('Telem2', 'telem'),
                3: ('GPS', 'gps'), 4: ('ELRS', 'rc')}
# pins the board itself uses that are not in the hwdef
FIXED = {'PC13': ('KEY button (on board)', 'onboard'),
         'NRST': ('reset button', 'onboard'),
         'VBAT': ('RTC backup battery', 'onboard'),
         'VREF+': ('ADC reference', 'onboard'),
         '5V': ('5 V supply', 'power'), '3V3': ('3.3 V supply', 'power'),
         'GND': ('ground', 'gnd')}

COLORS = {'power': '#dc2626', 'gnd': '#111827', 'imu1': '#7c3aed',
          'imu2': '#2563eb', 'imu3': '#0d9488', 'rc': '#16a34a',
          'gps': '#ca8a04', 'telem': '#0891b2', 'i2c': '#ea580c',
          'motor': '#c026d3', 'batt': '#78350f', 'onboard': '#6b7280',
          'other': '#475569'}
LEGEND = [('power', 'Power'), ('gnd', 'Ground'), ('imu1', 'IMU1 (SPI1)'),
          ('imu2', 'IMU2 (SPI2)'), ('imu3', 'IMU3 (SPI4)'), ('rc', 'RC receiver'),
          ('gps', 'GPS'), ('telem', 'Telemetry'), ('i2c', 'I2C: baro + compass'),
          ('motor', 'Motors'), ('batt', 'Battery sensing'),
          ('onboard', 'Used on the board: leave alone'), (None, 'Free')]
FONT = 'Segoe UI, Arial, Helvetica, sans-serif'


def read_hwdef(path, hw):
    for line in open(path):
        line = line.split('#')[0].strip()
        if not line:
            continue
        w = line.split()
        if w[0] == 'include':
            # ArduPilot's shared ../include files only hold defines, and
            # ardupilot-port/ doesn't have them
            inc = os.path.join(os.path.dirname(path), w[1])
            if os.path.exists(inc):
                read_hwdef(inc, hw)
        elif re.match(r'P[A-K]\d+$', w[0]):
            hw['pins'][w[0]] = w[1:]
        elif w[0] == 'SERIAL_ORDER':
            hw['serial'] = w[1:]
        elif w[0] == 'SPIDEV':
            hw['spidev'][w[1]] = (w[2], w[4])      # name: (bus, CS pin name)
        elif w[0] == 'IMU':
            hw['imus'].append(w[2].split(':')[1])  # in IMU1, IMU2, ... order
    return hw


def imu_of_bus(hw, bus):
    for name, (b, cs) in hw['spidev'].items():
        if b == bus and name in hw['imus']:
            return hw['imus'].index(name) + 1


def describe(hw, words):
    """(label, group) for a pin from its hwdef line"""
    f = words[0]
    m = re.match(r'(USART|UART)(\d+)_(TX|RX)$', f)
    if m:
        n = hw['serial'].index(f.split('_')[0])
        role, group = SERIAL_ROLES.get(n, ('', 'other'))
        return 'UART%s %s · %s (SERIAL%d)' % (m[2], m[3], role, n), group
    m = re.match(r'SPI(\d)_(SCK|MISO|MOSI)$', f)
    if m:
        imu = imu_of_bus(hw, 'SPI' + m[1])
        return 'SPI%s %s · IMU%s' % (m[1], m[2], imu), 'imu%s' % imu
    if words[1:2] == ['CS']:
        for name, (bus, cs) in hw['spidev'].items():
            if cs == f and name in hw['imus']:
                imu = hw['imus'].index(name) + 1
                return '%s CS · IMU%d' % (bus, imu), 'imu%d' % imu
    m = re.match(r'I2C(\d)_(SCL|SDA)$', f)
    if m:
        return 'I2C%s %s · baro + compass' % (m[1], m[2]), 'i2c'
    pwm = [w for w in words if w.startswith('PWM(')]
    if pwm:
        return 'Motor %s · %s' % (pwm[0][4:-1], f), 'motor'
    if f.startswith('SDMMC'):
        return 'microSD (on board)', 'onboard'
    if f.startswith('OCTOSPI'):
        return '8 MB flash (on board)', 'onboard'
    if f.startswith('OTG'):
        return 'USB-C %s (on board)' % ('D-' if f.endswith('DM') else 'D+'), 'onboard'
    if f == 'BATT_VOLTAGE_SENS':
        return 'Battery voltage · ADC', 'batt'
    if f == 'BATT_CURRENT_SENS':
        return 'Battery current · ADC', 'batt'
    if f.startswith('LED'):
        return 'blue LED (on board)', 'onboard'
    return f, 'other'


def pin_info(hw, name):
    if name in hw['pins']:
        return describe(hw, hw['pins'][name])
    if name in FIXED:
        return FIXED[name]
    return None, None


def mix(color, amount):
    """color mixed towards white (amount > 0) or black (amount < 0)"""
    c = [int(color[i:i + 2], 16) for i in (1, 3, 5)]
    t = 255 if amount > 0 else 0
    return '#%02x%02x%02x' % tuple(round(v + (t - v) * abs(amount)) for v in c)


def ink(color):
    r, g, b = (int(color[i:i + 2], 16) / 255 for i in (1, 3, 5))
    return '#111827' if 0.2126 * r + 0.7152 * g + 0.0722 * b > 0.55 else '#ffffff'


class Svg:
    def __init__(self):
        self.items = []

    def rect(self, x, y, w, h, fill, rx=5, stroke=None, sw=1.5, dash=None):
        extra = ' stroke="%s" stroke-width="%s"' % (stroke, sw) if stroke else ''
        if dash:
            extra += ' stroke-dasharray="%s"' % dash
        self.items.append('<rect x="%g" y="%g" width="%g" height="%g" rx="%g" fill="%s"%s/>'
                          % (x, y, w, h, rx, fill, extra))

    def circle(self, x, y, r, fill):
        self.items.append('<circle cx="%g" cy="%g" r="%g" fill="%s"/>' % (x, y, r, fill))

    def text(self, x, y, s, size=14, fill='#111827', weight=600, anchor='start'):
        """y is the vertical middle of the text"""
        self.items.append('<text x="%g" y="%g" font-size="%g" font-weight="%d" fill="%s" '
                          'text-anchor="%s">%s</text>'
                          % (x, y + size * 0.35, size, weight, fill, anchor, html.escape(s)))

    def save(self, path, w, h):
        with open(path, 'w', encoding='utf-8') as f:
            f.write('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" '
                    'viewBox="0 0 %d %d" font-family="%s">\n' % (w, h, w, h, FONT))
            f.write('<rect width="100%" height="100%" fill="#ffffff"/>\n')
            f.write('\n'.join(self.items))
            f.write('\n</svg>\n')


W, M = 1720, 40
SIDE, HW, RH, ROW0 = 360, 70, 36, 300      # tag column width, header width, row pitch
NUM_W, NAME_W, FUNC_W = 34, 62, 250
P1_X, P2_X = M + SIDE, M + SIDE + HW + SIDE + 60 + SIDE


def pin_tag(svg, hw, header, number, name, x_hdr, y, left):
    """number box, name box and function box beside one header pin"""
    label, group = pin_info(hw, name)
    if left:
        xn = x_hdr - 8 - NUM_W
        xp = xn - 3 - NAME_W
        xf = xp - 3 - FUNC_W
    else:
        xn = x_hdr + HW + 8
        xp = xn + NUM_W + 3
        xf = xp + NAME_W + 3
    svg.rect(xn, y - 14, NUM_W, 28, '#1f2937')
    svg.text(xn + NUM_W / 2, y, str(number), 13, '#ffffff', 700, 'middle')
    if group is None:
        svg.rect(xp, y - 14, NAME_W, 28, '#e5e7eb')
        svg.text(xp + NAME_W / 2, y, name, 14, '#4b5563', 700, 'middle')
        return
    color = COLORS[group]
    svg.rect(xp, y - 14, NAME_W, 28, color)
    svg.text(xp + NAME_W / 2, y, name, 14, ink(color), 700, 'middle')
    svg.rect(xf, y - 14, FUNC_W, 28, mix(color, 0.85), stroke=mix(color, 0.5), sw=1)
    if left:
        svg.text(xf + FUNC_W - 10, y, label, 13.5, mix(color, -0.35), 600, 'end')
    else:
        svg.text(xf + 10, y, label, 13.5, mix(color, -0.35), 600, 'start')


def header(svg, hw, title, pins, x):
    top, rows = ROW0 - 24, len(pins) // 2
    svg.text(x + HW / 2, top - 18, title, 18, '#ffffff', 800, 'middle')
    svg.rect(x, top, HW, rows * RH + 12, '#0b0f19', rx=6)
    for r in range(rows):
        y = ROW0 + r * RH
        for col in (0, 1):
            cx = x + 18 + col * 34
            if r == 0 and col == 0:
                svg.rect(cx - 9, y - 9, 18, 18, '#d4a017', rx=2)   # pin 1
            else:
                svg.circle(cx, y, 9, '#d4a017')
            svg.circle(cx, y, 4, '#5c4400')
        pin_tag(svg, hw, title, 2 * r + 1, pins[2 * r], x, y, True)
        pin_tag(svg, hw, title, 2 * r + 2, pins[2 * r + 1], x, y, False)


def where(name):
    """header positions of a pin name, as P1-12"""
    return ['%s-%d' % (h, i + 1) for h, pins in (('P1', P1), ('P2', P2))
            for i, p in enumerate(pins) if p == name]


def card(svg, hw, x, y, w, h, c):
    color = COLORS[c['group']]
    planned = c['status'] != 'connected'
    svg.rect(x, y, w, h, '#ffffff', rx=10, stroke=color, sw=2, dash='8 5' if planned else None)
    svg.rect(x, y, w, 40, color, rx=10)
    svg.rect(x, y + 30, w, 10, color, rx=0)
    svg.text(x + 14, y + 20, c['title'], 17, ink(color), 800)
    pill = '✓ connected' if not planned else 'port ready'
    svg.rect(x + w - 112, y + 8, 100, 24, '#ffffff', rx=12)
    svg.text(x + w - 62, y + 20, pill, 12.5, '#15803d' if not planned else '#4b5563', 700, 'middle')
    svg.text(x + 14, y + 56, c['sub'], 13, '#4b5563', 500)
    for i, (mod_pin, board_pin) in enumerate(c['rows']):
        ry = y + 86 + i * 28
        svg.text(x + 14, ry, mod_pin, 14.5, '#111827', 600)
        svg.text(x + 150, ry, '→', 15, '#9ca3af', 700)
        if board_pin == 'GND':
            ref = 'any GND'
        else:
            ref = ', '.join(where(board_pin))
        label, group = pin_info(hw, board_pin)
        bcolor = COLORS.get(group, '#9ca3af')
        xn = x + w - 14 - 64
        svg.rect(xn, ry - 12, 64, 24, bcolor, rx=4)
        svg.text(xn + 32, ry, board_pin, 13.5, ink(bcolor), 700, 'middle')
        svg.rect(xn - 6 - 104, ry - 12, 104, 24, '#f3f4f6', rx=4, stroke='#d1d5db', sw=1)
        svg.text(xn - 6 - 52, ry, ref, 12.5, '#374151', 600, 'middle')


def main():
    hw = read_hwdef(HWDEF, {'pins': {}, 'serial': [], 'spidev': {}, 'imus': []})
    by_func = {words[0]: pin for pin, words in hw['pins'].items()}
    motors = {}
    for pin, words in hw['pins'].items():
        for w in words:
            if w.startswith('PWM('):
                motors[int(w[4:-1])] = pin

    def imu_card(n, sub):
        bus, cs = hw['spidev'][hw['imus'][n - 1]]
        return dict(title='IMU%d · BMI160' % n, group='imu%d' % n, status='connected', sub=sub,
                    rows=[('VCC', '3V3'), ('GND', 'GND'),
                          ('SCL  (SCK)', by_func[bus + '_SCK']),
                          ('SDA  (MOSI)', by_func[bus + '_MOSI']),
                          ('SA0  (MISO)', by_func[bus + '_MISO']),
                          ('CS', by_func[cs])])

    cards = [
        imu_card(1, 'SPI1 · the reference IMU, X arrow = nose'),
        imu_card(2, 'SPI2 · turned 90° (CUST_ROT1)'),
        imu_card(3, 'SPI4 · turned 180° (CUST_ROT2)'),
        dict(title='ELRS receiver', group='rc', status='connected',
             sub='UART6 = SERIAL4 · CRSF at 420k baud',
             rows=[('TX', by_func['USART6_RX']), ('RX', by_func['USART6_TX']),
                   ('5V', '5V'), ('GND', 'GND')]),
        dict(title='GPS + compass', group='gps', status='ready',
             sub='GPS on UART2 = SERIAL3 · compass on I2C1',
             rows=[('TX', by_func['USART2_RX']), ('RX', by_func['USART2_TX']),
                   ('SDA', by_func['I2C1_SDA']), ('SCL', by_func['I2C1_SCL']),
                   ('5V', '5V'), ('GND', 'GND')]),
        dict(title='Barometer', group='i2c', status='ready',
             sub='I2C1 · BMP280, DPS310 or MS5611',
             rows=[('SDA', by_func['I2C1_SDA']), ('SCL', by_func['I2C1_SCL']),
                   ('VCC', '3V3'), ('GND', 'GND')]),
        dict(title='Telemetry radios', group='telem', status='ready',
             sub='MAVLink · UART1 = SERIAL1, UART3 = SERIAL2',
             rows=[('Radio 1 TX', by_func['USART1_RX']), ('Radio 1 RX', by_func['USART1_TX']),
                   ('Radio 2 TX', by_func['USART3_RX']), ('Radio 2 RX', by_func['USART3_TX']),
                   ('5V', '5V'), ('GND', 'GND')]),
        dict(title='Power module (analog)', group='batt', status='ready',
             sub='BATT_MONITOR=4 · pins take 3.3 V at most',
             rows=[('Voltage', by_func['BATT_VOLTAGE_SENS']),
                   ('Current', by_func['BATT_CURRENT_SENS']),
                   ('5V (BEC out)', '5V'), ('GND', 'GND')]),
        dict(title='ESCs / motors', group='motor', status='ready',
             sub='PWM outputs · a quad uses motors 1 to 4',
             rows=[('Motor %d' % n, motors[n]) for n in sorted(motors)] + [('GND', 'GND')]),
    ]
    notes = [
        'Each card reads module pin → board pin. TX and RX always cross over.',
        'All signals are 3.3 V. The battery sense pins (PC0, PC1) must never see more than 3.3 V.',
        'Each IMU has its own SPI bus, so one bad wire can only take out one IMU. Keep the wires short.',
        'Baro and compass share I2C1 (PB8, PB9), which already has 4.7 kΩ pull-ups on the board.',
        'PE12 to PE14 are shared with the optional LCD connector, so don\'t fit the LCD.',
        'Set FRAME_CLASS before arming; motor numbers follow ArduPilot\'s motor order.',
        'Match pins by the names printed on the board. Numbering follows WeAct\'s schematic.',
    ]

    svg = Svg()
    svg.text(W / 2, 48, 'WeAct MiniSTM32H723 flight controller', 38, '#111827', 800, 'middle')
    svg.text(W / 2, 92, 'ArduPilot Copter · WeActH723-ExtFlash (board ID 7231) · '
             'generated from hwdef.dat on %s' % datetime.date.today().isoformat(),
             17, '#4b5563', 500, 'middle')

    # the board: headers on its long edges, the inner pin labels on top of it
    bx0, bx1, by0, by1 = P1_X - 6, P2_X + HW + 6, 140, ROW0 + 21 * RH + 60
    svg.rect(bx0, by0, bx1 - bx0, by1 - by0, '#1e3a5f', rx=18)
    cx = (bx0 + bx1) / 2
    svg.rect(cx - 95, 158, 190, 84, '#0b0f19', rx=6)
    svg.text(cx, 186, 'STM32H723VGT6', 17, '#ffffff', 800, 'middle')
    svg.text(cx, 214, '550 MHz · 1 MB + 8 MB flash', 13, '#cbd5e1', 500, 'middle')
    for i, s in enumerate(['USB-C', 'microSD slot', '8 MB OSPI flash']):
        svg.rect(cx - 340, 156 + i * 30, 200, 24, '#2b4c7a', rx=12)
        svg.text(cx - 240, 168 + i * 30, s, 13, '#e2e8f0', 600, 'middle')
    for i, s in enumerate(['25 MHz crystal', 'blue LED · PE3', 'KEY button · PC13']):
        svg.rect(cx + 140, 156 + i * 30, 200, 24, '#2b4c7a', rx=12)
        svg.text(cx + 240, 168 + i * 30, s, 13, '#e2e8f0', 600, 'middle')
    header(svg, hw, 'P1', P1, P1_X)
    header(svg, hw, 'P2', P2, P2_X)
    svg.text(cx, by1 - 24, '■ = pin 1', 13, '#cbd5e1', 600, 'middle')

    # legend
    x, y = M, by1 + 34
    for group, text in LEGEND:
        width = len(text) * 7.0 + 30
        if x + width > W - M:
            x, y = M, y + 34
        color = COLORS[group] if group else '#e5e7eb'
        svg.rect(x, y - 13, 18, 26, color, rx=4)
        svg.text(x + 26, y, text, 14, '#111827', 600)
        x += width + 10

    # module cards, four across, notes next to the last one
    cw, gap, y = (W - 2 * M - 3 * 20) / 4, 20, y + 40
    for row in range(0, len(cards), 4):
        group_cards = cards[row:row + 4]
        h = max(96 + len(c['rows']) * 28 for c in group_cards)
        if len(group_cards) < 4:
            h = max(h, 60 + len(notes) * 27)
        for i, c in enumerate(group_cards):
            card(svg, hw, M + i * (cw + gap), y, cw, h, c)
        if len(group_cards) < 4:
            nx = M + len(group_cards) * (cw + gap)
            nw = W - M - nx
            svg.rect(nx, y, nw, h, '#f8fafc', rx=10, stroke='#cbd5e1', sw=1.5)
            svg.text(nx + 18, y + 24, 'Notes', 17, '#111827', 800)
            for i, s in enumerate(notes):
                svg.text(nx + 18, y + 56 + i * 27, '•  ' + s, 14.5, '#1f2937', 500)
        y += h + gap
    H = int(y + 20)

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    svg.save(OUT + '.svg', W, H)
    print('wrote', OUT + '.svg')
    for browser in BROWSERS:
        if os.path.exists(browser):
            subprocess.run([browser, '--headless=new', '--disable-gpu', '--hide-scrollbars',
                            '--force-device-scale-factor=1.5', '--window-size=%d,%d' % (W, H),
                            '--screenshot=' + OUT + '.png',
                            'file:///' + (OUT + '.svg').replace('\\', '/')],
                           capture_output=True, timeout=120)
            if os.path.exists(OUT + '.png'):
                print('wrote', OUT + '.png')
            break
    else:
        print('no Chrome or Edge found, so no PNG; open the SVG in a browser instead')


if __name__ == '__main__':
    main()

"""Read integrated chassis UART7, USART10 and LED counters over SWD, without reset."""
import argparse
import csv
from datetime import datetime
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

BUILD = Path(__file__).resolve().parent / 'build/default'
ELF = BUILD / 'WHU_2027_Heavy_Chassis_Default.elf'
UID = '0x330040 0x31355107 0x39363930'
FIELDS = ('ms bytes radio radio_bad uart7_errors gaps crc8 crc16 other frames0302 '
          'invalid stale accepted last source seq online flags started completed '
          'replaced expired tx_errors last_tx q1 q2 q3 q4 q5 q6 led hue').split()
ROW = struct.Struct('<24I6f2I')


def observe(samples):
    nm = subprocess.check_output(['arm-none-eabi-nm', '-C', '-S', ELF], text=True)

    def address(symbol, size):
        found = [line.split() for line in nm.splitlines() if line.endswith(' ' + symbol)]
        if len(found) != 1 or int(found[0][1], 16) != size:
            raise ValueError('Check default firmware and layout of ' + symbol)
        return int(found[0][0], 16)

    relay = address('chassis_app::g_arm_relay', 120)
    led = address('g_indicator_status', 8)
    image = ELF.with_suffix('.bin').read_bytes()
    with tempfile.TemporaryDirectory() as tmp:
        check = Path(tmp) / 'image.bin'
        subprocess.run(['arm-none-eabi-objcopy', '-O', 'binary', ELF, check], check=True)
        if not image or image != check.read_bytes():
            raise ValueError('Local ELF and BIN differ')

    server = (Path(os.environ.get('APPDATA', '.')) /
              'Code/User/globalStorage/bakesheep.emberprobe/emberprobe/openocd/bin/openocd.exe')
    script = ('adapter speed 4000; stm32h7x.cpu0 configure -event examine-end {}; init; '
              'if {[read_memory 0x1ff1e800 32 3] ne "' + UID + '"} {error "wrong board"}; '
              'for {set i 0} {$i < %d} {incr i 128} {' % len(image) +
              'set n [expr {(%d - $i + 3) / 4}]; if {$n > 32} {set n 32}; ' % len(image) +
              'echo "FLASH [read_memory [expr {0x08000000+$i}] 32 $n]"}; '
              'for {set i 0} {$i < %d} {incr i} {' % samples +
              'echo "RX [read_memory 0x%x 32 30] [read_memory 0x%x 32 2]"; ' % (relay, led) +
              'sleep 250}; shutdown')
    cmd = [str(server) if server.exists() else (shutil.which('openocd') or 'openocd'),
           '-c', 'gdb port disabled; tcl port disabled; telnet port disabled',
           '-f', 'interface/cmsis-dap.cfg', '-c', 'adapter serial 134244834443; transport select swd',
           '-f', 'target/stm32h7x.cfg', '-c', script]
    run = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                         errors='replace', timeout=25 + samples * 0.5)
    actual, rows = bytearray(), []
    for line in run.stdout.splitlines():
        if not line.startswith(('FLASH ', 'RX ')):
            continue
        kind, *words = line.split()
        data = b''.join(int(w, 0).to_bytes(4, 'little') for w in words)
        if kind == 'FLASH':
            actual.extend(data)
        else:
            rows.append(ROW.unpack(data))
    if run.returncode or len(rows) != samples:
        raise RuntimeError(run.stdout[-480:])
    if actual[:len(image)] != image:
        raise RuntimeError('Chassis flash does not match the local default build')
    path = BUILD / datetime.now().strftime('uart7-%Y%m%d-%H%M%S.csv')
    with path.open('x', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(FIELDS)
        writer.writerows(rows)
    print(path)
    first, last = (dict(zip(FIELDS, row)) for row in (rows[0], rows[-1]))
    elapsed = (last['ms'] - first['ms']) & 0xffffffff
    if not 0 < elapsed < samples * 1000:
        raise RuntimeError('Chassis clock stalled or restarted')
    print('Window %d ms' % elapsed)
    for key in 'radio frames0302 accepted started completed led'.split():
        diff = (last[key] - first[key]) & 0xffffffff
        print('%s=%d (+%d, %.2f Hz)' % (key, last[key], diff, diff * 1000 / elapsed))
    print('Totals:', {k: last[k] for k in
          'radio_bad uart7_errors gaps crc8 crc16 other invalid stale replaced expired tx_errors'.split()})
    if last['accepted']:
        print('Last accepted: mask=0x%02x flags=0x%02x age=%d ms' %
              (last['online'], last['flags'], (last['ms'] - last['last']) & 0xffffffff))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples', type=int, default=16)
    args = parser.parse_args()
    if not 2 <= args.samples <= 1200:
        parser.error('--samples must be 2..1200')
    observe(args.samples)

"""SWD-only MC02 arm listener. No reset/halt, motor commands or COM access."""
import argparse
import csv
from datetime import datetime
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys

from dm_feedback import decode, load_profiles

ROOT = Path(__file__).resolve().parent
ELF = ROOT / 'build/WHU_2027_Heavy_Arm_Monitor.elf'
UID = '0x370042 0x31355106 0x39363930'
HEADER = struct.Struct('<15I6f7I')
ENTRY = struct.Struct('<5I8s')
COLUMNS = ('ms polls uart_bytes uart_errors gaps rm26 rm27 rejected stale invalid transport '
           'healthy source_ms source_mask flags q1 q2 q3 q4 q5 q6 can_frames can_lost ids '
           'overflow psr ecr cccr').split()


CAL_FIELDS = 'request phase reason samples epoch axis'.split() + [
    k+str(i) for k in ('hand_ref','dm_ref','hand_change','dm_change') for i in range(1,7)]


def run(samples, query, calibration=False):
    elf = ROOT / 'build/dm_query/WHU_2027_Heavy_Arm_DM_Query.elf' if query else ELF
    if calibration:
        if query:
            raise ValueError('Select one image only')
        elf = ROOT / 'build/calibration/WHU_2027_Heavy_Arm_Calibration.elf'
    profiles = load_profiles() if query else None
    nm = subprocess.check_output(['arm-none-eabi-nm', '-S', elf], text=True)
    addr, size, _, _ = next(row.split() for row in nm.splitlines() if row.endswith(' g_arm_view'))
    if int(size, 16) != HEADER.size + 32 * ENTRY.size:
        raise ValueError('Unexpected monitor layout')
    image = elf.with_suffix('.bin').read_bytes()
    server = Path(os.environ['APPDATA']) / 'Code/User/globalStorage/bakesheep.emberprobe/emberprobe/openocd/bin/openocd.exe'
    server = str(server) if server.exists() else (shutil.which('openocd') or 'openocd')
    tcl = 'adapter speed 1000; stm32h7x.cpu0 configure -event examine-end {}; init; '
    tcl += 'if {[read_memory 0x1ff1e800 32 3] ne "' + UID + '"} {error "wrong board"}; '
    tcl += 'for {set i 0} {$i < %d} {incr i 128} {' % len(image)
    tcl += 'set n [expr {(%d - $i + 3) / 4}]; if {$n > 32} {set n 32}; ' % len(image)
    tcl += 'echo "FLASH [read_memory [expr {0x08000000+$i}] 32 $n]"}; '
    tcl += 'set base 0x' + addr + '; set iter 0; while {' + ('1' if samples <= 0 else '$iter < %d' % samples) + '} {incr iter; echo "VIEW [read_memory $base 32 28]"; '
    tcl += 'set n [lindex [read_memory [expr {$base+92}] 32 1] 0]; '
    tcl += 'for {set i 0} {$i < $n && $i < 32} {incr i} {echo "CAN [read_memory [expr {$base+112+28*$i}] 32 7]"}; '
    if query:
        dm, length, _, _ = next(row.split() for row in nm.splitlines() if row.endswith(' g_dm'))
        if int(length,16) != 224:
            raise ValueError('Unexpected survey layout')
        tcl += 'echo "DM [read_memory 0x' + dm + ' 32 56]"; '
    if calibration:
        address, length, _, _ = next(row.split() for row in nm.splitlines() if row.endswith(' g_cal'))
        if int(length,16) != 120:
            raise ValueError('Unexpected calibration layout')
        tcl += 'echo "CAL [read_memory 0x' + address + ' 32 30]"; '
    tcl += 'echo DONE; sleep 500}; shutdown'
    cmd = [server, '-c', 'gdb port disabled; tcl port disabled; telnet port disabled',
           '-f', 'interface/cmsis-dap.cfg', '-c', 'adapter serial 134244834443; transport select swd',
           '-f', 'target/stm32h7x.cfg', '-c', tcl]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, errors='replace', creationflags=subprocess.CREATE_NO_WINDOW)
    actual = bytearray()
    path = ROOT / 'build' / datetime.now().strftime('arm-%Y%m%d-%H%M%S.csv')
    print('Verifying arm image via SWD...', flush=True)
    try:
        with path.open('x', newline='') as log:
            out = csv.writer(log)
            out.writerow(COLUMNS + (CAL_FIELDS if calibration else []) + ['id', 'ext', 'dlc', 'frames', 'last_ms', 'data'])
            count, last = 0, ''
            for line in proc.stdout:
                if line.strip() == 'DONE':
                    if not rows:
                        out.writerow(header)
                    for row in rows:
                        out.writerow(header + list(row))
                    log.flush()
                    count += 1
                    continue
                if not line.startswith(('FLASH ', 'VIEW ', 'CAN ', 'DM ', 'CAL ')):
                    if line.strip():
                        last = line.strip()
                    continue
                kind, *words = line.split()
                raw = b''.join(int(v, 0).to_bytes(4, 'little') for v in words)
                if kind == 'FLASH':
                    actual.extend(raw)
                    continue
                if image != actual[:len(image)]:
                    raise RuntimeError('Flash mismatch. Check the arm ELF/BIN.')
                if kind == 'CAL':
                    result = struct.unpack('<6I24f', raw)
                    header.extend(result)
                    print('  CAL phase=%d reason=%d samples=%d epoch=%d axis=%d' % result[1:6],flush=True)
                    continue
                if kind == 'DM':
                    survey = struct.unpack('<56I', raw)
                    print('  DM requests=%d tx_ok=%d failed=%d done=%d mask=0x%02X' %
                          (survey[1], survey[3], survey[4], survey[5], survey[6]))
                    for i in range(6):
                        slot = survey[8+8*i:16+8*i]
                        if slot[1]:
                            print('  node=%d feedback=0x%03X count=%d status=%X pos=%d vel=%d torque=%d MOS=%d rotor=%d' %
                                  ((i+1,) + slot))
                            try:
                                values = decode(profiles, i+1, slot)
                            except ValueError as error:
                                print('    skipped:', error)
                            else:
                                print('    last motor sample: %.5f rad  %.5f rad/s  %.5f N*m' % values)
                    continue
                if kind == 'VIEW':
                    header = list(HEADER.unpack(raw))
                    rows = []
                    h = dict(zip(COLUMNS, header))
                    if not count:
                        print(path)
                    print('{ms:8d} ms   CAN1={can_frames} IDs={ids} lost={can_lost} ECR={ecr:X} '
                          'CCCR={cccr:X}   USART10={uart_bytes} errors={uart_errors} '
                          'RM26={rm26} link={transport} source_ok={healthy} online=0x{source_mask:02X} flags=0x{flags:02X}'.format(**h), flush=True)
                    if h['rm26'] or h['rm27']:
                        print('  source rad:', ' '.join(f'{v:+.3f}' for v in header[15:21]))
                else:
                    ident, ext, dlc, frames, tick, data = ENTRY.unpack(raw)
                    payload = data[:dlc].hex(' ')
                    rows.append((hex(ident), ext, dlc, frames, tick, payload))
                    print('  %s %08X  DLC=%d  %8d frames  age=%d ms  %s' %
                          ('EXT' if ext else 'STD', ident, dlc, frames,
                           max(0, (header[0]-tick+2**31) % 2**32-2**31), payload), flush=True)
            if not count or count != samples:
                raise RuntimeError(last or 'SWD disconnected')
    finally:
        if proc.poll() is None:
            proc.terminate()
        proc.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--samples', type=int, default=0, help='0 = continuous. Ctrl+C to exit')
    parser.add_argument('--query-image',action='store_true',help='read query image only, never trigger')
    parser.add_argument('--calibration', action='store_true',help='read calibration RAM only')
    args = parser.parse_args()
    try:
        run(args.samples, args.query_image, args.calibration)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        sys.exit(str(error))

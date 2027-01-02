"""Read-only SWD status for the FOLLOW arm image. Use --stop only on the bench."""
import argparse
import os
import math
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
UID = '0x370042 0x31355106 0x39363930'
REPORT_SIZE = 80 * 4
TUNING_SIZE = 14 * 4
PHASES = ['观察', '依次使能', '保持', '跟随', '故障', '回位']
REASONS = ['正常', '主端超时', '主端状态无效', '主端角度跳变', '主端零位改变', 'CAN 总线',
           '反馈超时', '驱动状态', '驱动温度', '使能超时', '调度延迟', '发送失败', '调试器停止',
           '手动归位', '初始姿态不符']
STOP_KEY = 0x53544F50
HOME_KEY = 0x484F4D45
DISABLE_KEY = 0x44495341


def symbols(elf):
    nm = subprocess.check_output(['arm-none-eabi-nm', '-S', str(elf)], text=True)
    found = {}
    for row in nm.splitlines():
        parts = row.split()
        if len(parts) >= 4 and parts[-1] in ('g_follow', 'g_follow_request', 'g_follow_tuning', 'g_follow_link', 'g_arm_view', 'g_arm_monitor'):
            found[parts[-1]] = (int(parts[0], 16), int(parts[1], 16))
    if 'g_follow' not in found or found['g_follow'][1] != REPORT_SIZE:
        raise ValueError('Not a FOLLOW arm ELF')
    return found


def run(args):
    elf = Path(args.elf) if args.elf else ROOT / 'build/follow/WHU_2027_Heavy_Arm_Follow.elf'
    found = symbols(elf)
    addr, _ = found['g_follow']
    server = Path(os.environ['APPDATA']) / 'Code/User/globalStorage/bakesheep.emberprobe/emberprobe/openocd/bin/openocd.exe'
    server = str(server) if server.exists() else 'openocd'
    tcl = 'adapter speed 1000; stm32h7x.cpu0 configure -event examine-end {}; init; '
    tcl += 'if {[read_memory 0x1ff1e800 32 3] ne "' + UID + '"} {error "wrong board"}; '
    if args.stop or args.home or args.disable:
        if 'g_follow_request' not in found:
            raise ValueError('No debugger request symbol')
        request, _ = found['g_follow_request']
        key = STOP_KEY if args.stop else (HOME_KEY if args.home else DISABLE_KEY)
        tag = 'STOP_REQUESTED' if args.stop else ('HOME_REQUESTED' if args.home else 'DISABLE_REQUESTED')
        tcl += 'write_memory 0x%x 32 {0x%x}; ' % (request, key)
        tcl += 'echo "%s"; ' % tag
    count = 1 if args.samples == 1 else (1000000 if args.samples == 0 else args.samples)
    tcl += 'for {set i 0} {$i < %d} {incr i} {' % count
    tcl += 'echo "FOLLOW [read_memory 0x%x 32 80]"; ' % addr
    if 'g_follow_tuning' in found:
        tcl += 'echo "TUNE [read_memory 0x%x 32 14]"; ' % found['g_follow_tuning'][0]
    if 'g_arm_view' in found:
        tcl += 'echo "ARMVIEW [read_memory 0x%x 32 252]"; ' % found['g_arm_view'][0]
    if 'g_follow_link' in found:
        tcl += 'echo "LINK [read_memory 0x%x 32 39]"; ' % found['g_follow_link'][0]
    tcl += 'sleep 500}; shutdown'
    cmd = [server, '-c', 'gdb port disabled; tcl port disabled; telnet port disabled',
           '-f', 'interface/cmsis-dap.cfg', '-c', 'cmsis-dap backend hid; adapter serial 134244834443; transport select swd',
           '-f', 'target/stm32h7x.cfg', '-c', tcl]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, errors='replace', creationflags=subprocess.CREATE_NO_WINDOW)
    printed = 0
    last = ''
    try:
        for line in proc.stdout:
            if line.strip().startswith('STOP_REQUESTED'):
                print('已写入 STOP：先回 home，再失能锁存。', flush=True)
                continue
            if line.strip().startswith('HOME_REQUESTED'):
                print('已写入 HOME：回 home 后保持（不自动恢复跟随）。', flush=True)
                continue
            if line.strip().startswith('DISABLE_REQUESTED'):
                print('已写入 DISA：立即失能，不回 home。', flush=True)
                continue
            if line.startswith('TUNE '):
                tune = [int(v, 0) for v in line.split()[1:]]
                if len(tune) == 14:
                    kp = [struct.unpack('<f', struct.pack('<I', tune[i]))[0] for i in range(6)]
                    kd = [struct.unpack('<f', struct.pack('<I', tune[i]))[0] for i in range(6, 12)]
                    rate, filt = struct.unpack('<ff', struct.pack('<II', tune[12], tune[13]))
                    print('  调参 Kp=%s Kd=%s rate=%.2f filter=%.3f' %
                          (','.join('%.0f' % x for x in kp), ','.join('%.1f' % x for x in kd),
                           rate, filt), flush=True)
                continue
            if line.startswith('ARMVIEW '):
                view = [int(v, 0) for v in line.split()[1:]]
                if len(view) == 252:
                    print('  接口 uart=%d err=%d gap=%d RM26=%d RM27=%d bad=%d stale=%d invalid=%d '
                          'transport=%d source_fresh=%d online=0x%02X flags=0x%02X' %
                          (view[2], view[3], view[4], view[5], view[6], view[7], view[8], view[9],
                           view[10], view[11], view[13], view[14]), flush=True)
                    print('  CAN frames=%d lost=%d psr=0x%08X ecr=0x%08X cccr=0x%08X used=%d' %
                          (view[21], view[22], view[25], view[26], view[27], view[23]), flush=True)
                    for k in range(min(view[23], 32)):
                        idx = 28 + 7 * k
                        print('    id=0x%03X ext=%d dlc=%d n=%d last=%d bytes=%02X%02X%02X%02X%02X%02X%02X%02X' %
                              (view[idx] & 0x7FF, view[idx+1], view[idx+2], view[idx+3],
                               view[idx+4], view[idx+5] & 0xFF, (view[idx+5] >> 8) & 0xFF,
                               (view[idx+5] >> 16) & 0xFF, (view[idx+5] >> 24) & 0xFF,
                               view[idx+6] & 0xFF, (view[idx+6] >> 8) & 0xFF,
                               (view[idx+6] >> 16) & 0xFF, (view[idx+6] >> 24) & 0xFF), flush=True)
                continue
            if line.startswith('LINK '):
                link = [int(v, 0) for v in line.split()[1:]]
                if len(link) == 39:
                    reason = link[4]
                    print('  断流/恢复 holds=%d resumes=%d refs=%d ref_changed=%d last_hold=%d '
                          'gap=%dms max_gap=%dms late=%d last_reason=%s' %
                          (link[0], link[1], link[2], link[10], link[3], link[5], link[6],
                           link[7], REASONS[reason] if reason < len(REASONS) else str(reason)), flush=True)
                    print('  jump=0x%02X hand=0x%02X' % (link[8], link[9]), flush=True)
                    home_reason = link[31]
                    print('  归位 ready=%d to_fault=%d reason=%s target=%s' %
                          (link[29], link[30],
                           REASONS[home_reason] if home_reason < len(REASONS) else str(home_reason),
                           ' '.join('%.3f' % struct.unpack('<f', struct.pack('<I', link[32+i]))[0]
                                    for i in range(6))), flush=True)
                    print('  控制器 keys=0x%02X（0x80 为软件复位）' % link[38], flush=True)
                    print('  ID 跟踪误差rad  torque_raw velocity_raw', flush=True)
                    for i in range(6):
                        err = struct.unpack('<f', struct.pack('<I', link[11+i]))[0]
                        print('  %d  %+9.3f    %d    %d' %
                              (i+1, err, link[17+i], link[23+i]), flush=True)
                continue
            if not line.startswith('FOLLOW '):
                if line.strip():
                    last = line.strip()
                continue
            values = [int(v, 0) for v in line.split()[1:]]
            if len(values) != 80:
                continue
            phase = values[1]
            reason = values[2]
            print('now=%dms  阶段=%s  原因=%s  enabled=0x%02X seen=0x%02X commanded=0x%02X  启停=%d  驱动故障=0x%02X' %
                  (values[0], PHASES[phase] if phase < len(PHASES) else str(phase),
                   REASONS[reason] if reason < len(REASONS) else str(reason),
                   values[8], values[9], values[10], values[12], values[79]), flush=True)
            print('  主端 flags=0x%02X online=0x%02X valid=%d age=%dms  zero=%s' %
                  (values[5], values[6], values[7], values[4],
                   ' '.join('%.3f' % struct.unpack('<f', struct.pack('<I', values[25+i]))[0]
                            for i in range(6))), flush=True)
            print('  ID   目标rad   反馈rad   目标deg   状态  温度   故障码  反馈年龄ms', flush=True)
            for i in range(6):
                target = struct.unpack('<f', struct.pack('<I', values[31+i]))[0]
                actual = struct.unpack('<f', struct.pack('<I', values[37+i]))[0]
                age = values[61+i]
                age_text = 'never' if age == 0xFFFFFFFF else str(age)
                print('  %d  %+9.3f  %+9.3f  %+9.2f    %d    %d    0x%02X    %s' %
                      (i+1, target, actual, math.degrees(target), values[55+i], values[67+i],
                       values[73+i], age_text), flush=True)
            printed += 1
        if not printed:
            raise RuntimeError(last or 'SWD disconnected')
    finally:
        if proc.poll() is None:
            proc.terminate()
        proc.wait()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--samples', type=int, default=1, help='1 = once, 0 = continuous, N = N reads')
    parser.add_argument('--stop', action='store_true', help='write STOP: home then disable')
    parser.add_argument('--home', action='store_true', help='write HOME: home and hold')
    parser.add_argument('--disable', action='store_true', help='write DISA: immediate disable, no home')
    parser.add_argument('--elf', help='matching FOLLOW ELF (default build/follow/...)')
    args = parser.parse_args()
    try:
        run(args)
    except KeyboardInterrupt:
        pass
    except Exception as error:
        sys.exit(str(error))

"""Read-only SWD viewer for this chassis RM26 RX build. Does not use the client COM port."""
import csv
import os
from pathlib import Path
import queue
import shutil
import struct
import subprocess
import threading
import time
import tkinter as tk
from tkinter import ttk

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / 'build/rm26_rx'
SERIAL = '134244834443'
FIELDS = "bytes radio frames0302 crc8 crc16 invalid repeats advanced gaps last_ms uart_errors now_ms q1 q2 q3 q4 q5 q6 source_ms keys online flags seq fresh ready".split()
FMT = struct.Struct('<12I6fH6B')
messages = queue.SimpleQueue()
stop = threading.Event()


def watch():
    proc = None
    try:
        server = Path(os.environ["APPDATA"]) / 'Code/User/globalStorage/bakesheep.emberprobe/emberprobe/openocd/bin/openocd.exe'
        if not server.is_file():
            server = shutil.which('openocd') or 'openocd'
        elf = OUT / 'MC02_RM26_RX_ONLY.elf'
        nm = subprocess.check_output(['arm-none-eabi-nm','-S',elf], text=True,
                                     creationflags=subprocess.CREATE_NO_WINDOW)
        addr, size, _, _ = next(l.split() for l in nm.splitlines() if l.endswith(' g_rm26'))
        if int(size,16) != FMT.size:
            raise ValueError('固件变量结构已改变')
        # Validate the complete flash image before interpreting memory.
        image = elf.with_suffix('.bin').read_bytes()
        script = 'adapter speed 1000; stm32h7x.cpu0 configure -event examine-end {}; init; '
        script += 'if {[read_memory 0x1ff1e800 32 3] ne "0x330040 0x31355107 0x39363930"} {error "unexpected MCU"}; '
        script += f'for {{set i 0}} {{$i < {len(image)}}} {{incr i 128}} {{'
        script += f'set n [expr {{({len(image)} - $i) / 4}}]; if {{$n > 32}} {{set n 32}}; '
        script += 'echo "FLASH [read_memory [expr {0x08000000+$i}] 32 $n]"}; '
        script += 'while {1} {echo "RX [read_memory 0x' + addr + ' 32 20]"; sleep 250}'
        cmd = [str(server), '-c', 'gdb port disabled; tcl port disabled; telnet port disabled',
               '-f', 'interface/cmsis-dap.cfg', '-c', f'adapter serial {SERIAL}; transport select swd',
               '-f','target/stm32h7x.cfg','-c',script]
        proc = subprocess.Popen(cmd, cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                creationflags=subprocess.CREATE_NO_WINDOW, text=True, errors='replace')
        actual = bytearray()
        last = ''
        with (OUT/'live.csv').open('w',newline='',encoding='utf-8') as log:
            writer = csv.writer(log)
            writer.writerow(['local_time'] + FIELDS)
            for line in proc.stdout:
                if stop.is_set():
                    return
                if not line.startswith(('FLASH ', 'RX ')):
                    if line.strip():
                        last = line.strip()
                    continue
                kind, *words = line.split()
                raw = b''.join(int(v,0).to_bytes(4,'little') for v in words)
                if kind == 'FLASH':
                    actual.extend(raw)
                    continue
                if image != actual:
                    raise ValueError('板上程序与当前只收版不一致')
                values = FMT.unpack(raw)
                writer.writerow([time.strftime('%H:%M:%S')] + list(values))
                log.flush()
                messages.put(dict(zip(FIELDS, values)))
        raise RuntimeError(last or 'SWD 已断开')
    except Exception as exc:
        messages.put(str(exc))
    finally:
        if proc is not None and proc.poll() is None:
            proc.terminate()
            proc.wait()


def main():
    window = tk.Tk()
    window.title('MC02  |  RM26 图传数据监视')
    window.configure(bg='#f4f7fb')
    window.geometry('800x496')
    window.minsize(765,470)
    def label(text, size=11, color='#263751', **kw):
        l = tk.Label(window, text=text, font=('Microsoft YaHei UI',size), bg='#f4f7fb',
                     fg=color, anchor='w', justify='left', **kw)
        l.pack(fill='x', padx=25, pady=4)
        return l
    label('底盘 MC02    /    UART7    ·    921600    ·    SWD 只读', 14)
    state = label('正在核对芯片和 Flash…',16,wraplength=740)
    counts = label('等待采集…',12)
    details = label('',10)
    joint = label('',12)
    axes = ttk.Treeview(window, columns=tuple(range(6)), show='headings', height=2)
    for i in range(6):
        axes.heading(i,text=f'ID {i+1}')
        axes.column(i,width=110,anchor='center')
    axes.insert('', 'end',iid='q',values=['—']*6)
    axes.pack(fill='x',padx=25,pady=9)
    label('角度单位为 rad。未校零时只表示相对角度。灰线表示当前无新鲜样本。',10)
    label('退出窗口即可释放调试器。此程序不占用 COM18，不发送电机指令。',10)
    last = time.monotonic()
    prev = None
    def update():
        nonlocal last, prev
        while not messages.empty():
            s = messages.get()
            if isinstance(s,str):
                state.config(text='采集停止  '+s,fg='#b13a31')
                axes.item('q', values=['—']*6)
                return
            last = time.monotonic()
            reset = not prev or s['now_ms'] < prev['now_ms']
            live = s['fresh'] and s['ready'] and not reset and s['now_ms'] != prev['now_ms']
            radio = not reset and s['radio'] != prev['radio']
            text = '收到六轴数据  ·  0x0302' if live else ('仅收到遥控帧  ·  尚无连续六轴数据' if radio else '等待连续六轴数据')
            state.config(text=text,fg='#067956' if live else '#9a4d08')
            counts.config(text=f"遥控帧  {s['radio']:,}      0x0302 帧  {s['frames0302']:,}      时间戳前进  {s['advanced']:,}      字节  {s['bytes']:,}")
            details.config(text=f"串口错误  {s['uart_errors']}     CRC8 / 16  {s['crc8']} / {s['crc16']}     拒收  {s['invalid']}     重复  {s['repeats']}     中断  {s['gaps']}     板上时间  {s['now_ms']/1000:.1f} s")
            joint.config(text=(f"在线掩码  0x{s['online']:02X}      校零  {'已完成' if s['flags'] & 1 else '未完成'}      源时间  {s['source_ms']} ms" if live else '六轴数据未更新'))
            axes.item('q', values=[f"{s['q'+str(i)]:.5f}" for i in range(1,7)] if live else ['—']*6)
            prev = s
        if time.monotonic() - last > 4:
            state.config(text='SWD 采集未更新',fg='#b13a31')
            axes.item('q',values=['—']*6)
        window.after(100,update)
    def close():
        stop.set()
        window.destroy()
    window.protocol('WM_DELETE_WINDOW',close)
    ttk.Button(window,text='断开调试器并关闭',command=close).pack(anchor='e',padx=25,pady=8)
    worker=threading.Thread(target=watch,daemon=True)
    worker.start()
    update()
    window.mainloop()
    worker.join(2)


if __name__ == '__main__':
    main()

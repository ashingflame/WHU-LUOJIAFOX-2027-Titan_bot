"""Read-only RM26 viewer for the paired 03:57 recording session. No actuator output."""
import csv, hashlib, math, os, queue, struct, subprocess, threading, time
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parent
DOC = ROOT.parent / 'docs'
REF = DOC / '校准版-20270101-0317' / '双端同步零位-035713'
LOG = ROOT / 'build' / 'mapping_20270101_0359'
EXE = Path(os.environ['APPDATA']) / 'Code/User/globalStorage/bakesheep.emberprobe/emberprobe/openocd/bin/openocd.exe'
def table(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))

ref = table(REF/'双端相对零位.csv')
cfg = table(DOC/'六轴对照.csv')
signs = [int(x['方向正负']) for x in cfg]
zero = [float(r['手柄基准_rad']) for r in ref]
if not (signs == [int(r['方向']) for r in ref] and len(signs)==6 and
        all(s in (-1,1) for s in signs) and all(map(math.isfinite,zero)) and
        [int(r['ID']) for r in ref]==[int(r['车载节点ID']) for r in cfg]==list(range(1,7))):
    raise ValueError('Check paired direction table')

def decode(v):
    if len(v)!=36 or v[:8]!=[0,2,0,7,1180851,6000,6000,0] or v[29]!=42000:
        raise ValueError('Session mismatch')
    if v[18]!=1 or v[21:23]!=[63,0] or any(v[k] for k in (11,12,15,16)):
        raise ValueError('Source invalid')
    q = struct.unpack('<6f',struct.pack('<6I',*v[23:29]))
    if not all(map(math.isfinite,q)):
        raise ValueError('Nonfinite angles')
    d = [math.degrees(x-y) for x,y in zip(q,zero)]
    return d, [x*s for x,s in zip(d,signs)]

def main():
    import tkinter as tk
    LOG.mkdir(exist_ok=True,parents=True)
    stamp = datetime.now().strftime('live6_%H%M%S_%f')
    logpath = LOG/(stamp+'.log')
    events = queue.Queue()
    start = time.monotonic()
    ui = tk.Tk()
    ui.title('六轴同构预览 · 只读')
    bg='#101821'
    ui.configure(bg=bg)
    def label(t,n,c):
        x=tk.Label(ui,text=t,bg=bg,fg=c,anchor='w',font=('Microsoft YaHei UI',n))
        x.pack(fill='x',padx=20,pady=5)
        return x
    label('六轴同构预览    /    MC02 · USART10',16,'#edf6ff')
    status=label('核对臂板与本次基准…',11,'#aad8fa')
    c=tk.Canvas(ui,width=714,height=318,bg='#162331',highlightthickness=0)
    c.pack(padx=20,pady=6)
    label('单位 °   ·   相对 03:57 基准   ·   预览为方向换算，非电机实测   ·   无控制输出',10,'#f3cf94')
    label('断流时隐藏读数    /    关闭窗口释放调试器，最长记录 5 分钟',10,'#91a6ba')
    uid='0x370042 0x31355106 0x39363930'
    cmd=('adapter speed 500; stm32h7x.cpu0 configure -event examine-end {}; init; '
         'if {[read_memory 0x1ff1e800 32 3] ne "'+uid+'"} {error "wrong board"}; '
         'for {set i 0} {$i < 7500} {incr i} {echo "S [read_memory 0x24006750 32 8] [read_memory 0x240122f0 32 28]"; sleep 24}; shutdown')
    args=[str(EXE),'-c','gdb port disabled; tcl port disabled; telnet port disabled',
          '-f','interface/cmsis-dap.cfg','-c','cmsis-dap backend hid; adapter serial 134244834443; transport select swd',
          '-f','target/stm32h7x.cfg','-c',cmd]
    if hashlib.sha256((LOG/'firmware.bin').read_bytes()).hexdigest()!='41333d69f8ae53156e4ac0dc152289cd484fdceddc9a4f16d1db65b927c821c8':
        raise ValueError('Unknown trace build')
    p=subprocess.Popen(args,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace',
                       creationflags=subprocess.CREATE_NO_WINDOW,cwd=ROOT)
    def worker():
        prev=None
        with logpath.open('x',encoding='utf8') as log, (LOG/(stamp+'.csv')).open('x',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(['ms','frame','source_ms']+[f'{kind}ID{i}_deg' for kind in ('输入','预览') for i in range(1,7)])
            for line in p.stdout:
                log.write(line); log.flush()
                if not line.startswith('S '):continue
                v=[int(x,0) for x in line.split()[1:]]
                try:d,y=decode(v)
                except ValueError:
                    events.put(None);continue
                if prev:
                    if v[13]==prev[13] or v[20]==prev[20]:continue
                    if v[8]<=prev[8] or v[13]<prev[13] or (v[20]-prev[20])%65536>=160:
                        events.put(None)
                        break
                prev=v
                w.writerow([v[8],v[13],v[20],*d,*y]); f.flush()
                events.put((time.monotonic(),v[13],d,y))
        events.put(None)
        if p.poll() is None:p.terminate()
    threading.Thread(target=worker,daemon=True).start()
    item=None
    def close():
        if p.poll() is None:
            p.terminate()
            p.wait(timeout=3)
        ui.destroy()
    def tick():
        nonlocal item
        if time.monotonic()-start>=300:
            close();return
        while not events.empty():item=events.get()
        c.delete('all')
        if not item or time.monotonic()-item[0]>.32:
            status.config(text='数据无效或记录已结束' if p.poll() is not None else '等待连续有效数据…',fg='#f3cf94')
        else:
            _,frame,d,y=item
            status.config(text=f'实时接收   ·   六轴在线   ·   RM26 第 {frame} 帧',fg='#71e3be')
            for x,t in [(42,'轴'),(114,'方向'),(220,'手柄输入'),(370,'映射预览'),(571,'预览方向   /   ±45°')]:
                c.create_text(x,22,text=t,fill='#a6c0d6',font=('Microsoft YaHei UI',10))
            for i in range(6):
                h=64+i*45
                for x,t,color in [(42,f'ID{i+1}','#fff'),(114,'反向' if signs[i]<0 else '同向','#bbc9dd'),
                                  (220,f'{d[i]:+.2f}°','#91caff'),(370,f'{y[i]:+.2f}°','#71e3be')]:
                    c.create_text(x,h,text=t,fill=color,font=('Microsoft YaHei UI',12))
                c.create_line(454,h,688,h,fill='#30465a',width=7)
                c.create_line(571,h,571+min(117,max(-117,y[i]*2.6)),h,fill='#71e3be',width=7)
                c.create_line(571,h-9,571,h+9,fill='#dcecff')
        ui.after(60,tick)
    ui.protocol('WM_DELETE_WINDOW',close)
    tick()
    ui.mainloop()
if __name__=='__main__':main()

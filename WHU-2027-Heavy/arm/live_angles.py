"""Arm SWD input viewer. No CAN transmissions, serial access or writes."""
import csv, json, math, time, subprocess, sys, tkinter as tk
from pathlib import Path
import watch
from datetime import datetime
base=Path(__file__).resolve().parent
root=tk.Tk()
root.title('机械臂 MC02   /   USART10 实收 · 只读')
root.configure(bg='#101c2a')
def label(s,n,color):
    v=tk.Label(root,text=s,bg='#101c2a',fg=color,font=('Microsoft YaHei UI',n),anchor='w')
    v.pack(fill='x',padx=20,pady=5)
    return v
label('手柄六轴    /    臂板接收',17,'#f0f6ff')
state=label('正在核对臂板固件…',12,'#7ce4ce')
label('相对臂板本次采集的基准  ·  单位 °  ·  不代表车载电机位置',10,'#b5c9e1')
canvas=tk.Canvas(root,width=570,height=258,bg='#142436',highlightthickness=0)
canvas.pack(padx=20,pady=6)
foot=label('只读观察   /   未连接控制输出',10,'#ffc076')
p=None
log=base/'build'/'live_view.log'
f=log.open('w',encoding='utf8')
start=time.monotonic()
last=0
prev=-1
stream=None
def stop():
    global p
    if p and p.poll() is None:
        p.terminate()
        p.wait(timeout=3)
    if stream:stream.close()
    f.close()
    root.destroy()
def render(r):
    global last,prev
    if int(r['rm26'])!=prev:
        last=time.monotonic()
        prev=int(r['rm26'])
    if int(r['phase']) not in (2,4) or not int(r['epoch']):
        canvas.delete('all')
        state.config(text='无有效基准    阶段 '+r['phase']+'    原因 '+r['reason'])
        return
    mask=int(r['source_mask'])
    ok=int(r['transport']) and time.monotonic()-last<.85
    state.config(text=f"RM26   {prev} 帧     在线 {mask.bit_count()}/6     串口错误 {r['uart_errors']}" if ok else '数据已中断，隐藏读数')
    foot.config(text=('手柄未校零' if not int(r['flags'])&1 else '手柄已报告校零')+'    ·    仅观察    ·    关闭窗口释放调试器')
    canvas.delete('all')
    if not ok:return
    for i in range(6):
        d=math.degrees(float(r['q'+str(i+1)])-float(r['hand_ref'+str(i+1)]))
        y=22+i*42
        valid=bool(mask&(1<<i)) and math.isfinite(d) and int(r['flags']) in (0,1)
        canvas.create_text(36,y,text=f'ID {i+1}',fill='#dce8fa',font=('Consolas',13))
        canvas.create_line(80,y,442,y,fill='#2b425d',width=7)
        if valid:canvas.create_line(261,y,261+max(-181,min(181,d*6)),y,fill='#63debf',width=7)
        canvas.create_line(261,y-10,261,y+10,fill='#bed8ff')
        canvas.create_text(550,y,anchor='e',text=f'{d:+.3f}°' if valid else '—',fill='#84e2d3',font=('Consolas',14))
def tick():
    global stream
    if time.monotonic()-start>600:stop();return
    f.flush()
    if p.poll() is not None:
        state.config(text='读取已结束，请查看 build/live_view.log')
        canvas.delete('all')
        return
    if not stream:
        for line in log.read_text(encoding='utf8',errors='replace').splitlines():
            if line.endswith('.csv') and Path(line).exists():
                stream=open(line,encoding='utf8')
                break
    if stream:
        for line in stream:
            if line[0].isdigit():render(dict(zip(watch.COLUMNS+watch.CAL_FIELDS,line.strip().split(','))))
        if time.monotonic()-last>1.3:
            state.config(text='等待更新，隐藏旧读数')
            canvas.delete('all')
    root.after(80,tick)
root.protocol('WM_DELETE_WINDOW',stop)
if __name__=='__main__':
    p=subprocess.Popen([sys.executable,'-X','utf8','-u','-B','watch.py','--calibration','--samples','1250'],cwd=base,stdout=f,stderr=f,creationflags=subprocess.CREATE_NO_WINDOW)
    root.after(100,tick)
    root.mainloop()

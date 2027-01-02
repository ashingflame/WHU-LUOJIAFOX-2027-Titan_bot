"""Offline test using the January 1st recordings. No hardware interfaces."""
import json, math, csv, subprocess, statistics, struct
from pathlib import Path
from dm_feedback import load_profiles

root=Path(__file__).resolve().parent
docs=root.parent/'docs'
pose=docs/'同构参考姿态-20270101-0223'
motion=docs/'手柄逐轴核对-20270101-0228'
out=docs/'同构离线验证-20270101'
out.mkdir(exist_ok=True)
def rows(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))
def read(p):
    return json.loads(p.read_text(encoding='utf8'))
def write(name,header,values):
    with (out/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(header.split())
        w.writerows(values)
raw=rows(motion/'C板原始帧.csv')
exe=root/'build'/'replay_rm26.exe'
feed=''.join(f"{r['ms']} {r['frame_hex']}\n" for r in raw)
proc=subprocess.run([exe],input=feed,encoding='ascii',capture_output=True,check=True)
print(proc.stderr.strip())
samples=[s.split() for s in proc.stdout.splitlines()]
assert len(samples)==len(raw)==11596
offline=[]
for index,(r,s) in enumerate(zip(raw,samples)):
    assert [int(i) for i in s[:3]]==[int(r[k]) for k in ('ms','source_mask','flags')]
    assert struct.pack('<6f',*map(float,s[3:]))==bytes.fromhex(r['frame_hex'])[7:31]
    assert int(s[2])==0
    if int(s[1])!=63:
        assert int(s[1])==61
        offline.append(index)
assert len(offline)==193 and 'healthy=0' in proc.stderr
print('frames',len(samples),'valid six-channel masks',len(raw)-len(offline),'unhomed',len(raw))


# Freeze the first half as a historical anchor and measure repeatability
# on held-out samples. This does not estimate the sign or scale.
anchor=read(pose/'静态参考.json')
hand=rows(pose/'查询窗口.csv')
dm=rows(pose/'状态查询.csv')
profiles=load_profiles()
assert len(hand)==56 and len(dm)==18 and anchor['operator_confirmed_pose']
assert all(int(r['在线掩码'],0)==63 and int(r['标志'],0)==0 for r in hand)
table=[]
for n,axis in enumerate(anchor['axes'],1):
    assert axis['source_channel']==axis['nominal_dm_node']==n
    h=[float(r[f'ID{n}_rad']) for r in hand]
    zero=statistics.median(h[:28])
    h_err=max(abs(math.degrees(v-zero)) for v in h[28:])
    replies=[r for r in dm if int(r['节点ID'])==n]
    assert [int(r['回复序号']) for r in replies]==[1,2,3]
    fb,limits=profiles[n]
    p=[]
    for r in replies:
        assert int(r['反馈帧ID'],0)==fb and int(r['状态码'])==0
        pos=limits[0]*(2*int(r['位置原始值'])/65535-1)
        assert abs(pos-float(r['DM位置_rad']))<1e-6
        p.append(pos)
    d_err=max(abs(math.degrees(v-p[0])) for v in p[1:])
    assert abs(axis['dm_position_rad']-p[0])<1e-6
    table.append([n,round(zero,8),round(p[0],8),round(h_err,6),round(d_err,6),
                  '手柄基准已失效' if n==2 else '历史静态观测，方向和比例待核实'])
print('max held-out deviations (deg)',max(r[3] for r in table),max(r[4] for r in table))
write('静态基准复核.csv','ID 手柄前28帧中位数_rad 车载首轮读数_rad 手柄后28帧最大偏差_deg 车载后两轮最大偏差_deg 限制',table)

def median(i,j):
    return statistics.median(float(s[3+j]) for s in samples[i-5:i+6])

clips=[]
for seg in read(motion/'分段数据.json'):
    a,b,c=seg['indices']
    n=seg['node']
    assert [int(samples[i][0]) for i in (a,b,c)]==seg['ms']
    base=[median(a,j) for j in range(6)]
    values=[]
    for i in range(a,c+1):
        s=samples[i]
        # Never stitch a lost encoder reference to a new one in one clip.
        values.append([int(s[0])-int(samples[a][0]),int(s[1])]+[
            round(math.degrees(float(s[3+j])-base[j]),3)
            if all(int(x[1]) & (1<<j) for x in samples[a-5:i+1]) else None
            for j in range(6)])
    for j in range(6):
        if values[-1][j+2] is not None:
            assert abs(math.degrees(median(b,j)-base[j])-seg['delta'][j])<1e-4
    clips.append(dict(node=n,desc=seg['action'],peak=b-a,values=values,
                      delta=round(seg['delta'][n-1],2),other=seg['other']))
assert len(clips)==8 and all(v[3] is None for v in clips[6]['values'])
template=(root/'tests'/'pose_preview.html').read_text(encoding='utf8')
payload=json.dumps(clips,ensure_ascii=False,allow_nan=False).replace('<',r'\u003c')
(out/'同构回放.html').write_text(template.replace('__DATA__',payload),encoding='utf8')
print('offline clips',len(clips))

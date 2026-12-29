"""合成情境四的影片，右上顯示動作發生時的實際行號，右下依序捲動原始碼。"""
import argparse
import io
import json
import keyword
import itertools
import re
import os
from pathlib import Path
import shutil
import subprocess
import tokenize
from functools import lru_cache

import numpy as np
from PIL import Image, ImageFont, ImageDraw

from replay_tools import CASE

root = Path(__file__).resolve().parent
fonts = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
W,H,L=1920,1080,1120
R=W-L
dark='#0A131F'; bg='#101E2D'; bar='#16283A'; white='#F3F7FB'
low='#AFC4DB'; aqua='#67E5D0'; gold='#FFCE77'; red='#FF9784'
blue='#9CCBFF'; green='#B5D999'; lilac='#DAB2F8'; mid='#294057'
@lru_cache(maxsize=None)
def ft(size,bold=False,mono=False):
    return ImageFont.truetype(str(fonts) + '/' + (('consolab.ttf' if bold else 'consola.ttf') if mono else ('msjhbd.ttc' if bold else 'msjh.ttc')),size)
def txt(dr,x,y,s,size=26,c=white,bold=False,mono=False,align='l',lim=None):
    s=str(s)
    f=ft(size,bold,mono)
    if lim:
        while f.getlength(s)>lim and size>15:
            size-=1;f=ft(size,bold,mono)
        if f.getlength(s)>lim+2:raise RuntimeError(('overflow',s,lim))
    dr.text((x,y),s,font=f,fill=c,anchor=align+'t')
def split_lines(s,size,width,bold=False,mono=False):
    parts=[]
    f=ft(size,bold,mono)
    for p in s.split('\n'):
        line=''
        for token in re.findall(r'[a-zA-Z0-9_.+-]+|.',p):
            if line and f.getlength(line+token)>width:
                if token in '，。？、！）》」' and f.getlength(line+token)<width+size:line+=token;continue
                parts.append(line.rstrip());line=''
            line+=(token if line else token.lstrip())
        if line:parts.append(line)
    return parts
def para(dr,x,y,s,size,width,height,c=white,bold=False,lines=None,mono=False):
    parts=split_lines(s,size,width,bold,mono)
    if lines and len(parts)>lines:
        parts=parts[:lines];parts[-1]=parts[-1][:-1]+'…'
    for i,line in enumerate(parts):
        txt(dr,x,y+height*i,line,size,c,bold,mono,lim=width+20)
    return len(parts)
def horizontal(dr,x,y,w,c=mid):
    dr.rectangle((x,y,x+w-1,y+1),fill=c)
def stamp(sec):
    return f'{int(sec)//60:02d}:{int(sec)%60:02d}'
def pyrows(path):
    source=path.read_text(encoding='utf-8-sig')
    lines=source.splitlines()
    palette=[[white]*len(ln) for ln in lines]
    for t in tokenize.generate_tokens(io.StringIO(source).readline):
        k,w,(y,x),(ey,ex),_=t
        shade={tokenize.STRING:green,tokenize.NUMBER:gold,tokenize.COMMENT:'#8FABB8',tokenize.OP:'#ACC6DC'}.get(k,white)
        if k==tokenize.NAME:
            shade=lilac if keyword.iskeyword(w) else (blue if lines[y-1][ex:].startswith('(') or w.isupper() else white)
        if y>len(lines):continue
        for idx in range(y-1,min(ey,len(lines))):
            l=x if idx==y-1 else 0; r=ex if idx==ey-1 else len(lines[idx])
            palette[idx][l:r]=[shade]*(r-l)
    for j, line in enumerate(lines):
        yield path.name, j + 1, line, palette[j]


class Reader:
    dy=32
    def __init__(self):
        src = list(pyrows(root / "transport_route.py"))
        self.raw=src;self.index=[];lines=[]
        for n,(fname,num,line,colors) in enumerate(src):
            self.index.append(len(lines))
            chunks=[];w=0;start=0
            for m,ch in enumerate(line):
                wide=ord(ch)>127
                cw=21 if wide else 12
                ahead=(re.match('[A-Za-z_0-9]+',line[m:]) if (not m or not re.match('[A-Za-z_0-9]',line[m-1])) else None)
                if w+cw>708 or (ahead and len(ahead[0])<=38 and w+12*len(ahead[0])>708):
                    chunks.append((start,m));start=m;w=22
                w+=cw
            chunks.append((start,len(line)))
            for k,(a,b) in enumerate(chunks):
                lines.append((n,k,line[a:b],colors[a:b]))
        self.lines=lines
        self.n=len(lines)
        self.normal=Image.new('RGB',(R,len(lines)*self.dy),dark)
        self.sel=Image.new('RGB',self.normal.size,'#173E43')
        for panel,hi in [(self.normal,False),(self.sel,True)]:
            d=ImageDraw.Draw(panel)
            d.rectangle((0,0,65,panel.height),fill='#0E1B2A' if not hi else '#225153')
            if hi:d.rectangle((0,0,4,panel.height),fill=aqua)
            for i,(n,cont,line,cols) in enumerate(lines):
                name,number,_,_=src[n]; y=i*self.dy
                txt(d,55,y+8,str(number) if not cont else '+',18,aqua if hi else '#809CB2',hi,True,'r')
                x=79 if not cont else 101
                for (color,wide),items in itertools.groupby(zip(line,cols),lambda it:(it[1],ord(it[0])>127)):
                    s=''.join(a[0] for a in items)
                    if not s.isspace():
                        d.text((x,y+24),s,font=ft(20 if wide else 21,False,not wide),fill=color,anchor='ls')
                    x+=len(s)*(21 if wide else 12)
        print('source',len(src),len(lines),flush=True)
    @lru_cache(maxsize=16)
    def header(self,name):
        im=Image.new('RGB',(R,57),bar);d=ImageDraw.Draw(im)
        txt(d,25,16,'流程原始碼',22,aqua,True)
        txt(d,168,19,name,22,white,True,True)
        txt(d,R-25,17,'逐行閱讀',20,low,False,False,'r')
        return im
    @lru_cache(maxsize=128)
    def foot(self,idx,t,total):
        img=Image.new('RGB',(R,61),bg);d=ImageDraw.Draw(img)
        file,line,*_=self.raw[self.lines[idx][0]]
        txt(d,25,18,f'第 {line} 行',21,white,True)
        txt(d,190,19,'完整流程'+'    '+str(self.lines[idx][0]+1)+' / '+str(len(self.raw)),20,low)
        txt(d,R-25,19,stamp(t)+'  /  '+stamp(total),22,white,True,True,'r')
        return img
    def put(self,frame,pos,t,total,top):
        pos=min(max(pos,0),self.n-1)
        idx=int(pos)
        n,_,_,_=self.lines[idx]
        frame.paste(top,(L,0))
        frame.paste(self.header(self.raw[n][0]),(L,165))
        y0=222;h=1019-y0
        offset=min(max(0,int(pos*self.dy)-348),self.normal.height-h)
        frame.paste(self.normal.crop((0,offset,R,offset+h)),(L,y0))
        sy=idx*self.dy
        frame.paste(self.sel.crop((0,sy,R,sy+self.dy)),(L,y0+sy-offset))
        frame.paste(self.foot(idx,int(t),round(total)),(L,1019))
        d=ImageDraw.Draw(frame); d.rectangle((L,1018,L+int((R-1)*(pos+1)/self.n),1021),fill=aqua)
        d.line((L,0,L,H),fill='#325068',width=2)
@lru_cache(maxsize=160)
def sync(title,tag,one,two):
    im=Image.new('RGB',(R,165),bg);d=ImageDraw.Draw(im)
    d.rectangle((0,0,5,164),fill=gold)
    txt(d,27,20,title,25,gold,True,lim=480)
    txt(d,R-24,22,tag,22,white,True,True,'r',lim=246)
    horizontal(d,28,62,R-56)
    txt(d,28,81,one,23,white,False,True,lim=740)
    txt(d,28,122,two,21,aqua,False,True,lim=740)
    return im


actions={
 'get_bin_load':('先查詢藍色料箱','BIN_03 對應場景的 BIN_BLUE，目前是空箱。','get_bin_load("BIN_03")'),
 'configure_shipping':('設定每 3 顆叫車一次','規則已保存，等方塊實際入箱才計入門檻。','configure_shipping: COUNT = 3'),
 'ROUTE_CONFIRMED':('確認取貨站與卸貨站','STATION_A 對應取貨區，STATION_B 對應卸貨區。','STATION_A -> STATION_B'),
 'CAMERA_RGB':('相機逐顆判色','讀取場景的 RGB 影像，尚未判色的方塊維持未知。','camera.get_rgba()'),
 'CAMERA_READY':('10 顆方塊已完成判色','紅色 4 顆、綠色 3 顆、藍色 3 顆。這一箱只取藍色。','BLUE = 3    GREEN = 3    RED = 4'),
 'EMPTY_PICKUP':('空車前往取貨區待命','空車先移到工作台前。此時貨物尚未交給車輛。','request_vehicle_move'),
 'ASSIGNED':('派給第三支手臂','ARM_03 負責把 3 顆藍色方塊放進 BIN_BLUE。','move_cubes'),
 'PICK_PLACE':('手臂抓取與放置','確認放置位置後，才增加料箱件數。','request_next_pick'),
 'PLACED':('確認方塊入箱','本次放置已確認，核對累計件數。','get_bin_load'),
 'WAYBILL_CREATED':('滿 3 顆，建立一張運單','同一批貨只有一張運單，包含 CUBE_08、09 和 10。','waybill_id'),
 'AT_PICKUP':('確認車輛抵達取貨站','將運單指派給 AGV_01，確認取貨位置。','request_pickup'),
 'LOAD_CARGO':('整箱裝上 AGV','模擬搬移料箱，收到裝載確認後才變更保管車輛。','request_loading'),
 'LOADED':('確認裝載完成','AGV_01 接管藍色料箱，3 顆方塊都在同一張運單。','custody_agv_id = AGV_01'),
 'DELIVERY':('載貨前往卸貨區','車輛沿通道移動，料箱和 3 顆方塊一起運送。','request_delivery'),
 'ARRIVED':('車輛抵達目的站','已經到站。卸貨前，料箱仍屬於 AGV_01。','AT_DESTINATION'),
 'UNLOAD_CARGO':('移交整箱貨物','等卸貨完成回報，再把料箱位置更新為目的站。','request_unloading'),
 'DELIVERED':('目的站確認收貨','3 顆藍色方塊都在卸貨區，車輛已解除保管。','CARGO_DELIVERED'),
 'RETURN':('空車返回待命區','料箱留在卸貨區，AGV_01 沿通道返回原車位。','request_return'),
 'COMPLETED':('運單完成，車輛恢復待命','已交付 1 箱、3 顆方塊。只收到 1 次交貨確認。','COMPLETED')}
@lru_cache(maxsize=90)
def sidebar(a,cube,count,det,wb,loc,car):
    im=Image.new('RGB',(L,284),bg);d=ImageDraw.Draw(im)
    title,sub,_=actions[a]
    if a in ('PICK_PLACE','PLACED'):
        step=int(cube[-2:])-7
        title=f'第 {step} 顆藍色方塊'+('已入箱' if count==step else '抓取與放置')
        sub=f'ARM_03  正在搬運 {cube}，等待放置確認。' if count<step else f'{cube} 已放入 BIN_BLUE，件數已更新為 {count}。'
        if count==3:sub+='系統已建立運單。'
    elif a=='EMPTY_PICKUP' and car=='READY':title='空車已抵達取貨區'
    elif a=='DELIVERY' and car=='AT_DESTINATION':title,sub,_=actions['ARRIVED']
    elif a=='LOAD_CARGO' and car=='LOADED':title,sub,_=actions['LOADED']
    elif a=='UNLOAD_CARGO' and wb=='DELIVERED':title,sub,_=actions['DELIVERED']
    elif a=='RETURN' and car=='READY':title,sub,_=actions['COMPLETED']
    txt(d,34,24,title,35,white,True,lim=675)
    txt(d,L-34,31,f'判色  {det} / 10      入箱  {count} / 3',26,aqua,True,False,'r')
    txt(d,34,81,sub,25,low,lim=1040)
    horizontal(d,34,129,L-68)
    txt(d,34,151,'中文指令',22,gold,True)
    txt(d,161,150,CASE['instruction'],24,white,lim=913)
    txt(d,34,211,'料箱位置',21,low,True)
    txt(d,161,213,loc,22,aqua,True,True)
    txt(d,414,211,'車輛',21,low,True)
    txt(d,480,213,car,22,white,True,True)
    txt(d,711,211,'運單',21,low,True)
    txt(d,782,213,wb,22,white,True,True)
    return im
@lru_cache(maxsize=4)
def filmimage(j):
    im=Image.new('RGB',(L,H),dark)
    x=motions[j];d=ImageDraw.Draw(im)
    txt(d,31,14,'情境四    /    AGV 達量搬運',25,white,True)
    txt(d,L-30,17,'Isaac Sim 運動學模擬    ·    G1-R008 實測參數重播',20,low,False,False,'r')
    with Image.open(take/'frames'/f'{j:05d}.jpg') as f:
        assert f.size==(L,740);im.paste(f,(0,56))
    k=x['name']
    im.paste(sidebar(k,x['cube'],x['count'],x['detected'],x['waybill'],x['bin_location'],x['car']),(0,796))
    return im
def movie1(reader):
    fps=10
    longer={'get_bin_load':7,'configure_shipping':7,'ROUTE_CONFIRMED':6,'CAMERA_READY':6,'ASSIGNED':6,
            'PLACED':2.5,'WAYBILL_CREATED':7,'AT_PICKUP':2.5,'LOADED':5,'ARRIVED':4,'DELIVERED':5,'COMPLETED':9}
    nums=[round(longer[x['name']]*fps) if x['name'] in longer else 1 if x['duration']==.0625 else round(x['duration']*fps*1.7) for x in motions]
    start=np.cumsum([0]+nums);total=int(start[-1]);final=total/fps
    points=[(0,1),(3,6),(7,10),(12.8,13),(14,15),(19.8,22)]

    # Match the original edit by event, even if a motion takes a few more frames.
    # Each anchor targets a reading line. The action label uses the recorded stack line.
    anchors = [
        ("CAMERA_RGB", 23), ("CAMERA_READY", 25), ("EMPTY_PICKUP", 26),
        ("ASSIGNED", 35), ("PICK_PLACE", 46), ("PICK_PLACE", 47), ("PICK_PLACE", 48),
        ("WAYBILL_CREATED", 49), ("AT_PICKUP", 56), ("LOAD_CARGO", 61),
        ("LOADED", 65), ("DELIVERY", 69), ("ARRIVED", 73), ("UNLOAD_CARGO", 76),
        ("DELIVERED", 80), ("RETURN", 83), ("COMPLETED", 87),
    ]
    starts = iter(i for i, x in enumerate(motions) if i == 0 or motions[i-1]["name"] != x["name"])
    cues = []
    for name, line in anchors:
        n = next((i for i in starts if motions[i]["name"] == name), None)
        if n is None:
            raise ValueError(f"Missing action: {name}")
        cues.append((n, line, name))
    for i, (n, line, name) in enumerate(cues):
        t = start[n] / fps
        points.append((t, line))
        if name in {"EMPTY_PICKUP", "DELIVERY", "RETURN"}:
            points.append((t + 5, motions[n]["line"]))
        elif name == "COMPLETED":
            points.append((final - 1, len(reader.raw)))
        elif name not in {"CAMERA_RGB", "CAMERA_READY", "PICK_PLACE"}:
            points.append((start[cues[i+1][0]] / fps - 1.05, motions[n]["line"]))
    assert all(a[0]<b[0] and a[1]<=b[1] for a,b in zip(points,points[1:]))
    positions=np.interp(np.arange(total)/fps,[x[0] for x in points],[reader.index[x[1]-1] for x in points])
    print('3D replay',total,final,flush=True)
    def layout(i):
        j=int(np.searchsorted(start,i,side='right'))-1;x=motions[j]
        line=x['line']
        tag=x['cube'] or x['order'] or 'BIN_BLUE'
        first=reader.raw[line-1][2].strip()
        second=actions[x['name']][2]
        if x['name'] in ('PICK_PLACE','PLACED'):second+=f"    |    BIN_BLUE: {x['count']} / 3"
        elif x['name'] in ('RETURN','DELIVERY','EMPTY_PICKUP'):second+='    |    '+x['car']
        elif x['name']=='CAMERA_RGB':second+=f"    |    detected = {x['detected']} / 10"
        top=sync('動作對應    /    第 '+str(line)+' 行',tag,first,second)
        return filmimage(j),top,float(positions[i])
    return fps, total, layout

def main():
    global take, motions
    parser = argparse.ArgumentParser(
        description="Compose a completed record_isaac.py take. Requires Pillow, NumPy, FFmpeg and Windows fonts.")
    parser.add_argument("--take", type=Path, default=Path("take"), help="Completed capture directory.")
    parser.add_argument("--output", type=Path, help="MP4 path. Existing files will be preserved.")
    parser.add_argument("--ffmpeg", default=shutil.which("ffmpeg"), help="FFmpeg executable with libx264.")
    args = parser.parse_args()
    if not args.ffmpeg:
        parser.error("Provide --ffmpeg or add FFmpeg to PATH.")
    if not __debug__:
        parser.error("Do not use -O. The edit relies on synchronization checks.")
    take = args.take.resolve()
    out = args.output or take / "01_情境四_AGV達量搬運_逐行程式碼.mp4"
    if out.exists():
        raise FileExistsError(out)
    motions = [json.loads(x) for x in (take / "timing.jsonl").read_text(encoding="utf8").splitlines()]
    order = json.loads((take / "done.json").read_text(encoding="utf8"))
    if ("CLOSED" not in (take / "capture.log").read_text(encoding="utf8")
            or not motions or motions[-1]["waybill"] != "COMPLETED" or not order["delivered"]
            or order["bin_id"] != "BIN_BLUE" or order["cube_ids"] != ["CUBE_08", "CUBE_09", "CUBE_10"]
            or motions[-1]["car"] != "READY" or motions[-1]["detected"] != 10):
        raise ValueError("This edit requires a complete G1-R008 capture.")
    for i, motion in enumerate(motions):
        if motion["n"] != i or not (take / "frames" / f"{i:05d}.jpg").is_file():
            raise ValueError(f"Missing or out-of-order frame {i}")
    reader = Reader()
    fps, total, layout = movie1(reader)
    frame = Image.new("RGB", (W, H), dark)
    previous = -1
    command = [
        args.ffmpeg, "-hide_banner", "-loglevel", "error", "-n", "-f", "rawvideo",
        "-pix_fmt", "rgb24", "-s", "1920x1080", "-r", str(fps), "-i", "pipe:0", "-an",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "16", "-threads", "5",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out),
    ]
    with subprocess.Popen(command, stdin=subprocess.PIPE) as proc:
        for i in range(total):
            left, top, pos = layout(i)
            assert previous <= pos and (previous < 0 or int(pos) - int(previous) <= 1)
            previous = pos
            frame.paste(left, (0, 0))
            reader.put(frame, pos, i / fps, total / fps, top)
            proc.stdin.write(frame.tobytes())
            if i % 360 == 0:
                print("Encoded frames:", i, "/", total, flush=True)
    if proc.returncode:
        raise subprocess.CalledProcessError(proc.returncode, command)
    print("Encoded", out, out.stat().st_size, flush=True)


if __name__ == "__main__":
    main()

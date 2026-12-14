#!/usr/bin/env python3
"""wave_svg.py -- draw an ILA CSV window as an inline SVG waveform (for the lesson page).
usage in python: svg(csv_path, first, last, [(probe_suffix, label, kind)], marks={sample:'text'})"""
import csv
def load(p):
    r=list(csv.reader(open(p))); h=[x.split('/')[-1] for x in r[0]]
    return {h[c]:[row[c] for row in r[2:]] for c in range(len(h))}
STATE={'0':'HDR','1':'COL','2':'PIX','3':'FTR','4':'DROP','5':'MARK'}
def svg(path,a,b,rows,marks=None,title=''):
    d=load(path); n=b-a+1; LW=130; W=900; cw=(W-LW-10)/n; RH=30; top=30
    H=top+RH*len(rows)+26
    o=[f'<svg viewBox="0 0 {W} {H}" class="wave" role="img" aria-label="{title}">']
    o.append(f'<text x="0" y="16" class="b">{title}</text>')
    for k in range(a,b+1):
        if (k-a)%5==0:
            x=LW+(k-a)*cw; o.append(f'<line x1="{x:.1f}" y1="{top-6}" x2="{x:.1f}" y2="{H-22}" class="grid"/><text x="{x+2:.1f}" y="{H-8}" class="s">{k}</text>')
    for m,t in (marks or {}).items():
        x=LW+(m-a)*cw; o.append(f'<line x1="{x:.1f}" y1="{top-8}" x2="{x:.1f}" y2="{H-22}" class="mark"/><text x="{x+3:.1f}" y="{top-10}" class="mk">{t}</text>')
    for i,(key,lab,kind) in enumerate(rows):
        col=[c for c in d if c.startswith(key)][0]; v=d[col][a:b+1]; y=top+i*RH; hi,lo=y+5,y+RH-7
        o.append(f'<text x="0" y="{y+RH/2+4}" class="lab">{lab}</text>')
        if kind=='bit':
            pts=[]
            for j,s in enumerate(v):
                yy=hi if s=='1' else lo; x0=LW+j*cw; x1=x0+cw
                if pts and pts[-1][1]!=yy: pts.append((x0,yy))
                pts+= [(x0,yy),(x1,yy)]
            o.append('<polyline class="sig" points="'+' '.join(f'{x:.1f},{y:.1f}' for x,y in pts)+'"/>')
        else:
            j=0
            while j<n:
                k=j
                while k+1<n and v[k+1]==v[j]: k+=1
                x0=LW+j*cw+1; x1=LW+(k+1)*cw-1; txt=STATE.get(v[j],v[j]) if kind=='state' else v[j]
                o.append(f'<path class="bus" d="M{x0+3:.1f},{hi} L{x1-3:.1f},{hi} L{x1:.1f},{(hi+lo)/2} L{x1-3:.1f},{lo} L{x0+3:.1f},{lo} L{x0:.1f},{(hi+lo)/2} Z"/>')
                if x1-x0>22: o.append(f'<text x="{(x0+x1)/2:.1f}" y="{(hi+lo)/2+4}" class="bt" text-anchor="middle">{txt}</text>')
                j=k+1
    o.append('</svg>'); return '\n'.join(o)

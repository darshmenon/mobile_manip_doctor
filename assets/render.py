"""Render terminal-style stills and a replay video from real doctor output."""
import subprocess, sys, os
from PIL import Image, ImageDraw, ImageFont
HERE = os.path.dirname(os.path.abspath(__file__))
F = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf', 18)
FB = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf', 18)
COL = {'OK': (80, 200, 120), 'WARN': (240, 190, 60), 'ERROR': (240, 90, 90),
       'SKIP': (150, 150, 150)}
W, H, LH, PAD = 1100, 780, 25, 24

def frame(cmd, lines):
    im = Image.new('RGB', (W, H), (24, 26, 31))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W, 34], fill=(45, 48, 56))
    for i, c in enumerate([(240, 90, 90), (240, 190, 60), (80, 200, 120)]):
        d.ellipse([14 + i * 22, 11, 26 + i * 22, 23], fill=c)
    d.text((W // 2 - 90, 8), 'mobile_manip_doctor', font=F, fill=(190, 190, 190))
    y = 48
    d.text((PAD, y), '$ ' + cmd, font=FB, fill=(230, 230, 230)); y += LH + 4
    for l in lines:
        w = l.split(' ', 1)[0]
        if w in COL:
            d.text((PAD, y), w, font=FB, fill=COL[w])
            d.text((PAD + 7 * 11, y), l[len(w):].lstrip(), font=F, fill=(215, 215, 215))
        elif l.strip().startswith('->'):
            d.text((PAD + 7 * 11, y), l.strip(), font=F, fill=(120, 170, 240))
        else:
            d.text((PAD, y), l, font=F, fill=(215, 215, 215))
        y += LH
    return im

def load(n):
    return [l.rstrip() for l in open(f'{HERE}/{n}.txt') if l.strip()]

cmd = 'mobile_manip_doctor --once 12 --hints'
for n in ('report_healthy', 'report_down'):
    frame(cmd, load(n)).save(f'{HERE}/{n}.png')

# replay video: both runs, one line at a time
os.makedirs('/tmp/mmd_frames', exist_ok=True)
i = 0
def emit(im, k=1):
    global i
    for _ in range(k):
        im.save(f'/tmp/mmd_frames/f{i:05d}.png'); i += 1
for n in ('report_healthy', 'report_down'):
    ls = load(n)
    emit(frame(cmd, []), 12)
    for j in range(1, len(ls) + 1):
        emit(frame(cmd, ls[:j]), 4)
    emit(frame(cmd, ls), 36)
subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', '12', '-i',
                '/tmp/mmd_frames/f%05d.png', '-c:v', 'libx264', '-pix_fmt', 'yuv420p',
                f'{HERE}/demo.mp4'], check=True)

"""Render terminal-style stills and a replay video from real doctor output.

Inputs are the captured runs in this folder (assets/<name>.txt); each run gets a
caption.  Output: <name>.png stills and demo.mp4 (1920x1080, 30 fps, crf 18).
"""
import os
import subprocess
import sys
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSansMono'
F = ImageFont.truetype(FONT + '.ttf', 30)
FB = ImageFont.truetype(FONT + '-Bold.ttf', 30)
FC = ImageFont.truetype(FONT + '-Bold.ttf', 38)
COL = {'OK': (80, 200, 120), 'WARN': (240, 190, 60), 'ERROR': (240, 90, 90),
       'SKIP': (150, 150, 150)}
W, H, LH, PAD, CW = 1920, 1080, 38, 48, 18
RUNS = [
    ('report_healthy', 'Healthy stack: every check passes'),
    ('report_down', 'Missing pieces: each problem comes with a fix hint'),
]
CMD = 'mobile_manip_doctor --once 12 --hints'


def frame(caption, lines, cursor=False):
    im = Image.new('RGB', (W, H), (24, 26, 31))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, W, 56], fill=(45, 48, 56))
    for i, c in enumerate([(240, 90, 90), (240, 190, 60), (80, 200, 120)]):
        d.ellipse([22 + i * 34, 18, 40 + i * 34, 36], fill=c)
    d.text((W // 2 - 150, 12), 'mobile_manip_doctor', font=F, fill=(190, 190, 190))
    d.text((PAD, 76), caption, font=FC, fill=(120, 170, 240))
    y = 150
    d.text((PAD, y), '$ ' + CMD + (' _' if cursor else ''), font=FB, fill=(235, 235, 235))
    y += LH + 8
    for ln in lines:
        w = ln.split(' ', 1)[0]
        if w in COL:
            d.text((PAD, y), w, font=FB, fill=COL[w])
            d.text((PAD + 7 * CW, y), ln[len(w):].lstrip(), font=F, fill=(215, 215, 215))
        elif ln.strip().startswith('->'):
            d.text((PAD + 7 * CW, y), ln.strip(), font=F, fill=(120, 170, 240))
        else:
            d.text((PAD, y), ln, font=F, fill=(215, 215, 215))
        y += LH
    return im


def load(n):
    return [ln.rstrip() for ln in open(f'{HERE}/{n}.txt') if ln.strip()]


def main():
    frames = '/tmp/mmd_frames'
    os.makedirs(frames, exist_ok=True)
    k = 0

    def emit(im, n=1):
        nonlocal k
        for _ in range(n):
            im.save(f'{frames}/f{k:05d}.png')
            k += 1

    for n, cap in RUNS:
        ls = load(n)
        frame(cap, ls).save(f'{HERE}/{n}.png')
        emit(frame(cap, [], True), 30)
        for j in range(1, len(ls) + 1):
            emit(frame(cap, ls[:j]), 6)
        emit(frame(cap, ls), 90)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', '30',
                    '-i', f'{frames}/f%05d.png', '-c:v', 'libx264', '-crf', '18',
                    '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
                    f'{HERE}/demo.mp4'], check=True)
    subprocess.run(['rm', '-rf', frames])


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""
Capture two X windows (a terminal and RViz) into a composed video, window by window.

Only the named windows are captured, by X window id (ImageMagick `import -window`), never the
whole screen. Each frame is laid out on a 1920x1080 canvas: the terminal alone until RViz opens,
then terminal and RViz side by side, with a caption bar.

The driver controls the recording through files in the state directory:
  phase   one line "<speed>|<caption>": playback speed-up for the frames that follow, and the
          caption shown under them (speed 1 = real time, e.g. while commands are typed)
  stop    created by the driver to end the recording

Usage: demo_window_recorder.py <state_dir> <terminal_title> <out.mp4>
"""

import os
import re
import subprocess
import sys
import time

from PIL import Image, ImageDraw, ImageFont

W, H, BAR = 1920, 1080, 56
TERM_W = 860
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
FONT_B = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def find_window(pattern):
    try:
        tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True,
                              timeout=3).stdout
    except subprocess.TimeoutExpired:
        return None
    for line in tree.splitlines():
        if re.search(pattern, line):
            return line.split()[0]
    return None


def grab(win):
    # A grab can block while its window is being destroyed (RViz at shutdown): time it out.
    try:
        r = subprocess.run(['import', '-window', win, 'png:-'], capture_output=True, timeout=3)
    except subprocess.TimeoutExpired:
        return None
    if r.returncode != 0 or not r.stdout:
        return None
    from io import BytesIO
    return Image.open(BytesIO(r.stdout)).convert('RGB')


def fit(img, box_w, box_h):
    s = min(box_w / img.width, box_h / img.height)
    return img.resize((max(1, int(img.width * s)), max(1, int(img.height * s))), Image.LANCZOS)


def compose(term, rviz, caption, speed, fonts):
    canvas = Image.new('RGB', (W, H), (17, 17, 17))
    area_h = H - BAR
    if rviz is None:
        t = fit(term, W - 40, area_h - 40)
        canvas.paste(t, ((W - t.width) // 2, (area_h - t.height) // 2))
    else:
        t = fit(term, TERM_W - 30, area_h - 30)
        canvas.paste(t, (15, (area_h - t.height) // 2))
        r = fit(rviz, W - TERM_W - 15, area_h - 30)
        canvas.paste(r, (TERM_W + (W - TERM_W - 15 - r.width) // 2, (area_h - r.height) // 2))
    d = ImageDraw.Draw(canvas)
    d.rectangle([0, area_h, W, H], fill=(0, 0, 0))
    d.text((20, area_h + 14), 'Autonomous Courier', font=fonts[1], fill=(120, 200, 120))
    x = 20 + d.textlength('Autonomous Courier', font=fonts[1]) + 30
    d.text((x, area_h + 14), caption, font=fonts[0], fill=(235, 235, 235))
    tag = 'real time' if speed == 1 else f'{speed:g}x speed'
    tw = d.textlength(tag, font=fonts[0])
    d.text((W - 20 - tw, area_h + 14), tag, font=fonts[0], fill=(180, 180, 180))
    return canvas


def main():
    state, term_title, out = sys.argv[1], sys.argv[2], sys.argv[3]
    frames = os.path.join(state, 'frames')
    os.makedirs(frames, exist_ok=True)
    fonts = (ImageFont.truetype(FONT, 24), ImageFont.truetype(FONT_B, 24))
    term_win = None
    for _ in range(60):
        term_win = find_window(re.escape(f'"{term_title}"'))
        if term_win:
            break
        time.sleep(0.5)
    if not term_win:
        sys.exit('terminal window not found')
    rviz_win, last_rviz_search = None, 0.0
    times, speeds, n = [], [], 0
    last_term = None
    while not os.path.exists(os.path.join(state, 'stop')):
        t0 = time.monotonic()
        try:
            speed_s, caption = open(os.path.join(state, 'phase')).read().strip().split('|', 1)
            speed = float(speed_s)
        except (OSError, ValueError):
            speed, caption = 1.0, ''
        if rviz_win is None and t0 - last_rviz_search > 1.5:
            rviz_win = find_window(r'nav\.rviz.* - RViz": \("rviz2"')
            last_rviz_search = t0
        term = grab(term_win) or last_term
        if term is None:
            time.sleep(0.2)
            continue
        last_term = term
        rviz = grab(rviz_win) if rviz_win else None
        if rviz_win and rviz is None:
            rviz_win = None  # RViz closed
        compose(term, rviz, caption, speed, fonts).save(
            os.path.join(frames, f'f{n:05d}.jpg'), quality=90)
        times.append(t0)
        speeds.append(speed)
        n += 1
        # Real-time phases need smooth typing; sped-up phases can be sampled more sparsely.
        time.sleep(max(0.0, (0.12 if speed == 1 else 0.4) - (time.monotonic() - t0)))
    if os.path.exists(os.path.join(state, 'abort')) or n == 0:
        sys.exit('recording aborted: no video written')
    times.append(time.monotonic())
    with open(os.path.join(state, 'concat.txt'), 'w') as f:
        for i in range(n):
            f.write(f"file 'frames/f{i:05d}.jpg'\nduration {(times[i + 1] - times[i]) / speeds[i]:.4f}\n")
        f.write(f"file 'frames/f{n - 1:05d}.jpg'\n")
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'concat', '-safe', '0',
                    '-i', os.path.join(state, 'concat.txt'), '-vf', 'fps=30',
                    '-c:v', 'libx264', '-preset', 'slow', '-crf', '25', '-tune', 'stillimage',
                    '-pix_fmt', 'yuv420p', out], check=True)
    total = sum((times[i + 1] - times[i]) / speeds[i] for i in range(n))
    print(f'wrote {out}: {n} frames, {times[-1] - times[0]:.0f} s wall, {total:.0f} s video')


if __name__ == '__main__':
    main()

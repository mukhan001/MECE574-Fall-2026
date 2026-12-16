# Joins the frames recorded by play.py into an mp4 with a status overlay (time, deliveries, centrifuge states, events).
#   python3 make_video.py frame_dir out.mp4 "title"
import sys, json, os, subprocess, imageio_ffmpeg
from PIL import Image, ImageDraw, ImageFont
src, out, title = sys.argv[1], sys.argv[2], sys.argv[3]
M = json.load(open(os.path.join(src, "frames.json"))); tmp = os.path.join(src, "ov"); os.makedirs(tmp, exist_ok=True)
def font(z):
    for f in ("/System/Library/Fonts/Supplemental/Arial.ttf", "/System/Library/Fonts/Helvetica.ttc"):
        if os.path.exists(f): return ImageFont.truetype(f, z)
    return ImageFont.load_default()
F1, F2 = font(30), font(22)
for i, m in enumerate(M["frames"]):
    im = Image.open(os.path.join(src, f"f{i:05d}.png")).convert("RGB"); W, H = im.size; im = im.resize((1600, int(1600*H/W)//2*2))
    d = ImageDraw.Draw(im, "RGBA"); d.rectangle((0, 0, im.size[0], 96), fill=(20, 33, 61, 215))
    d.text((24, 12), title, font=F1, fill=(247, 248, 245))
    d.text((24, 56), f"t = {m['t']:5.0f} s   delivered {m['delivered']}/{M['total']}   exception {m['exception']}   (x{M['speed']:.0f} speed)", font=F2, fill=(191, 208, 228))
    for k, (t, e) in enumerate(reversed(m["events"])):
        if m["t"]-t < 40: d.rectangle((im.size[0]-620, 110+k*40, im.size[0]-16, 146+k*40), fill=(194, 97, 26, 220)); d.text((im.size[0]-608, 115+k*40), f"{t:.0f} s  {e}", font=F2, fill=(255, 255, 255))
    im.save(os.path.join(tmp, f"o{i:05d}.png"))
subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-framerate", str(M["fps"]), "-i", os.path.join(tmp, "o%05d.png"), "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", out], check=True)
print("video", out, len(M["frames"]), "frames")

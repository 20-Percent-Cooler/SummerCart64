"""Counts isolated dark single-source-pixel specks in flat areas of 1920x1080 grabs (memory errors in an external scaler): speck.py PNG..."""
import sys, numpy as np
from PIL import Image, ImageFilter
R = 5
for p in sys.argv[1:]:
    im = Image.open(p).convert('L')
    full = np.asarray(im, np.float32)
    m = np.asarray(im.filter(ImageFilter.MedianFilter(9)), np.float32)
    H, W = 1050 - 2 * R, full.shape[1] - 2 * R
    a = full[R:R+H, R:R+W]; mm = m[R:R+H, R:R+W]
    ring = [full[R+dy:R+dy+H, R+dx:R+dx+W] for dy in (-R, 0, R) for dx in (-R, 0, R) if (dy, dx) != (0, 0)]
    flat = np.max([np.abs(n - mm) for n in ring], 0) < 10
    spot = (mm - a > 18) & flat
    # local minima only: one count per dot
    mn = np.asarray(Image.fromarray(full).filter(ImageFilter.MinFilter(5)), np.float32)[R:R+H, R:R+W]
    spot &= a <= mn
    print(p.split('/')[-1], 'specks', int(spot.sum()), 'flat', int(flat.sum()))

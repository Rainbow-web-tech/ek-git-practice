#!/usr/bin/env python3
"""逐面墙实测位置 vs 真值，判断是平移、拉伸还是旋转。

用法: python3 ~/carto_stage/wall_offsets.py <map.pgm>
"""
import sys
import os
import numpy as np
from PIL import Image

H_WALLS = [  # 水平墙: 名字, y真值, x范围
    ('外墙-南', -0.90, -0.95, 6.35),
    ('内墙-h1', 0.90, -0.90, 0.95),
    ('内墙-h2', 0.90, 2.65, 6.30),
    ('内墙-h3', 2.70, 0.85, 2.75),
    ('外墙-北', 6.30, -0.95, 6.35),
    ('内墙-h4', 4.50, 0.85, 2.75),
    ('内墙-h5', 4.50, 4.45, 6.30),
]
V_WALLS = [  # 垂直墙: 名字, x真值, y范围
    ('外墙-西', -0.90, -0.95, 6.35),
    ('外墙-东', 6.30, -0.95, 6.35),
    ('内墙-v1', 2.70, 4.45, 6.30),
    ('内墙-v2', 4.50, 2.65, 4.55),
]
BAND = 0.45


def read_yaml(path):
    out = {}
    with open(path) as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                out[k.strip()] = v.strip()
    return out


def main():
    pgm = os.path.abspath(sys.argv[1])
    a = np.array(Image.open(pgm))
    h, w = a.shape
    y = read_yaml(os.path.splitext(pgm)[0] + '.yaml')
    res = float(y.get('resolution', 0.05))
    ox, oy = [float(v) for v in y['origin'].strip('[]').split(',')[:2]]

    ys, xs = np.where(a <= 30)
    wx = ox + (xs + 0.5) * res
    wy = oy + (h - 1 - ys + 0.5) * res

    print(f'{"墙":<10}{"真值":>8}{"实测":>9}{"偏差":>9}   备注')
    print('-' * 50)
    for (name, yt, x0, x1) in H_WALLS:
        m = (wx >= x0) & (wx <= x1) & (np.abs(wy - yt) < BAND)
        if m.sum() < 5:
            print(f'{name:<10}{yt:>8.2f}{"无":>9}{"-":>9}   该带内几乎没有占据点')
            continue
        meas = float(np.median(wy[m]))
        print(f'{name:<10}{yt:>8.2f}{meas:>9.2f}{meas - yt:>+9.2f}   {int(m.sum())} px')
    for (name, xt, y0, y1) in V_WALLS:
        m = (wy >= y0) & (wy <= y1) & (np.abs(wx - xt) < BAND)
        if m.sum() < 5:
            print(f'{name:<10}{xt:>8.2f}{"无":>9}{"-":>9}   该带内几乎没有占据点')
            continue
        meas = float(np.median(wx[m]))
        print(f'{name:<10}{xt:>8.2f}{meas:>9.2f}{meas - xt:>+9.2f}   {int(m.sum())} px')
    return 0


if __name__ == '__main__':
    sys.exit(main())

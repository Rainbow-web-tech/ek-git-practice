#!/usr/bin/env python3
"""按迷宫真值逐段检查墙覆盖率 + 统计迷宫外的幽灵占据。

用法: python3 ~/carto_stage/wall_audit.py <map.pgm>
"""
import sys
import os
import numpy as np
from PIL import Image

# maze_spec.yaml 的真值墙：(名字, x0, y0, x1, y1)
WALLS = [
    ('外墙-南', -0.95, -0.90, 6.35, -0.90),
    ('外墙-北', -0.95, 6.30, 6.35, 6.30),
    ('外墙-西', -0.90, -0.95, -0.90, 6.35),
    ('外墙-东', 6.30, -0.95, 6.30, 6.35),
    ('内墙-h1', -0.90, 0.90, 0.95, 0.90),
    ('内墙-h2', 2.65, 0.90, 6.30, 0.90),
    ('内墙-h3', 0.85, 2.70, 2.75, 2.70),
    ('内墙-h4', 0.85, 4.50, 2.75, 4.50),
    ('内墙-h5', 4.45, 4.50, 6.30, 4.50),
    ('内墙-v1', 2.70, 4.45, 2.70, 6.30),
    ('内墙-v2', 4.50, 2.65, 4.50, 4.55),
]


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
    yml = os.path.splitext(pgm)[0] + '.yaml'
    a = np.array(Image.open(pgm))
    h, w = a.shape
    y = read_yaml(yml)
    res = float(y.get('resolution', 0.05))
    ox, oy = [float(v) for v in y['origin'].strip('[]').split(',')[:2]]
    occ = a <= 30

    def world_to_px(x, yy):
        return int((x - ox) / res), int(h - 1 - (yy - oy) / res)

    # 迷宫真值外框内/外
    inside = np.zeros_like(occ)
    for (name, x0, y0, x1, y1) in WALLS:
        pass
    X0, X1, Y0, Y1 = -1.05, 6.45, -1.05, 6.45
    gx = ox + np.arange(w) * res + res / 2
    gy = oy + (h - 1 - np.arange(h)) * res + res / 2
    in_x = (gx >= X0) & (gx <= X1)
    in_y = (gy >= Y0) & (gy <= Y1)
    inside = np.outer(in_y, in_x)

    n_occ = int(occ.sum())
    n_out = int((occ & ~inside).sum())
    print(f'占据像素总数 {n_occ}，其中迷宫外(幽灵墙) {n_out} = {100 * n_out / max(n_occ, 1):.1f}%')
    print()
    print('逐段墙覆盖率（沿真值线段每 2 cm 采样，命中半径 10 cm）：')
    print(f'{"墙段":<10}{"长度":>7}{"覆盖":>8}   判定')
    low = []
    for (name, x0, y0, x1, y1) in WALLS:
        length = float(np.hypot(x1 - x0, y1 - y0))
        n = max(int(length / 0.02), 2)
        hit = 0
        for t in np.linspace(0, 1, n):
            x = x0 + (x1 - x0) * t
            yy = y0 + (y1 - y0) * t
            px, py = world_to_px(x, yy)
            r = 2
            window = occ[max(0, py - r):py + r + 1, max(0, px - r):px + r + 1]
            if window.size and window.any():
                hit += 1
        ratio = hit / n
        flag = 'OK' if ratio >= 0.85 else ('缺失' if ratio < 0.5 else '残缺')
        if ratio < 0.85:
            low.append(name)
        print(f'{name:<10}{length:>6.2f}m{100 * ratio:>7.0f}%   {flag}')
    print()
    print('不达标墙段：', '、'.join(low) if low else '无，全部达标')
    return 0


if __name__ == '__main__':
    sys.exit(main())

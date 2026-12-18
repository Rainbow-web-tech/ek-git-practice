#!/usr/bin/env python3
"""对齐后审计：先网格搜索最佳平移，再看每段墙覆盖率。

判定逻辑：
  - 若存在一个平移让覆盖率整体很高  -> 图本身是对的，只是坐标系偏了（改 origin 即可）
  - 若怎么平移覆盖率都上不去      -> 图真的缺墙 / 变形

用法: python3 ~/carto_stage/wall_align_audit.py <map.pgm>
"""
import sys
import os
import numpy as np
from PIL import Image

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
OUT_R = 0.10   # 命中半径 m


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
    occ = a <= 30

    try:
        from scipy.ndimage import distance_transform_edt
    except ImportError:
        print('缺少 scipy，无法运行')
        return 1
    # 每个像素到最近占据像素的距离（单位 m）
    dist = distance_transform_edt(~occ) * res

    # 预采样所有墙点
    pts = []
    for (name, x0, y0, x1, y1) in WALLS:
        n = max(int(np.hypot(x1 - x0, y1 - y0) / 0.02), 2)
        ts = np.linspace(0, 1, n)
        pts.append((name, x0 + (x1 - x0) * ts, y0 + (y1 - y0) * ts))
    allx = np.concatenate([p[1] for p in pts])
    ally = np.concatenate([p[2] for p in pts])

    def coverage(dx, dy):
        px = np.round((allx - dx - ox) / res).astype(int)
        py = np.round((h - 1 - (ally - dy - oy) / res)).astype(int)
        ok = (px >= 0) & (px < w) & (py >= 0) & (py < h)
        d = np.full(len(px), 9.9)
        d[ok] = dist[py[ok], px[ok]]
        return d < OUT_R

    best = (-1, 0.0, 0.0)
    for dx in np.arange(-0.6, 0.61, 0.02):
        for dy in np.arange(-0.6, 0.61, 0.02):
            s = coverage(dx, dy).mean()
            if s > best[0]:
                best = (s, dx, dy)

    s0 = coverage(0, 0).mean()
    print(f'原始坐标(未平移) 总体覆盖率: {100 * s0:.0f}%')
    print(f'最佳平移 dx={best[1]:+.2f} m, dy={best[2]:+.2f} m  -> 总体覆盖率 {100 * best[0]:.0f}%')
    print()
    print(f'在最佳平移下逐段覆盖率：')
    ok_all = coverage(best[1], best[2])
    idx = 0
    low = []
    for (name, xs, ys) in pts:
        n = len(xs)
        seg = ok_all[idx:idx + n]
        idx += n
        r = seg.mean()
        flag = 'OK' if r >= 0.85 else ('缺失' if r < 0.5 else '残缺')
        if r < 0.85:
            low.append(name)
        print(f'  {name:<10}{100 * r:>5.0f}%  {flag}')
    print()
    print('不达标：', '、'.join(low) if low else '无')
    return 0


if __name__ == '__main__':
    sys.exit(main())

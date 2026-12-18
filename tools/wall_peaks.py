#!/usr/bin/env python3
"""打印占据像素的行/列直方图峰值，直接定位水平墙与垂直墙的真实坐标。"""
import sys
import os
import numpy as np
from PIL import Image


def read_yaml(path):
    out = {}
    with open(path) as f:
        for line in f:
            if ':' in line:
                k, v = line.split(':', 1)
                out[k.strip()] = v.strip()
    return out


def peaks(vals, coords, thresh, label, res):
    print(f'--- {label} ---')
    idx = np.where(vals >= thresh)[0]
    groups = []
    for i in idx:
        if groups and i - groups[-1][-1] <= 2:
            groups[-1].append(i)
        else:
            groups.append([i])
    keep = sorted(groups, key=lambda g: -vals[g].max())[:10]
    for g in sorted(keep, key=lambda g: coords[g].mean()):
        pos = coords[g].mean()
        print(f'  {pos:>7.2f} m   峰值 {int(vals[g].max()):>4} px   宽 {len(g) * res:.2f} m')


def main():
    pgm = os.path.abspath(sys.argv[1])
    a = np.array(Image.open(pgm))
    h, w = a.shape
    y = read_yaml(os.path.splitext(pgm)[0] + '.yaml')
    res = float(y.get('resolution', 0.05))
    ox, oy = [float(v) for v in y['origin'].strip('[]').split(',')[:2]]
    occ = a <= 30

    rowh = occ.sum(axis=1)
    colh = occ.sum(axis=0)
    ycoords = oy + (h - 1 - np.arange(h) + 0.5) * res
    xcoords = ox + (np.arange(w) + 0.5) * res
    thresh = max(int(0.5 / res), 5)   # 至少 0.5 m 长的墙

    print(f'画布 x[{ox:.2f}, {ox + w * res:.2f}]  y[{oy:.2f}, {oy + h * res:.2f}]')
    peaks(rowh, ycoords, thresh, '水平墙（按 y 排序）', res)
    peaks(colh, xcoords, thresh, '垂直墙（按 x 排序）', res)
    print()
    print('真值参考: 水平墙 y = -0.90, 0.90, 2.70, 4.50, 6.30')
    print('          垂直墙 x = -0.90, 2.70, 4.50, 6.30')
    return 0


if __name__ == '__main__':
    sys.exit(main())

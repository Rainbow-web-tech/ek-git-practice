#!/usr/bin/env python3
"""地图体检脚本：读 pgm + yaml，输出尺寸/占比/墙范围，并生成 3 倍放大预览图。

用法：
    python3 ~/carto_stage/check_map.py ~/rc2027_carto_ws/maps_carto/maze_carto2.pgm
"""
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


def main():
    if len(sys.argv) < 2:
        print('用法: python3 check_map.py <map.pgm>')
        return 1
    pgm = os.path.abspath(sys.argv[1])
    yml = os.path.splitext(pgm)[0] + '.yaml'

    a = np.array(Image.open(pgm))
    h, w = a.shape
    res = 0.05
    origin = [0.0, 0.0, 0.0]
    if os.path.isfile(yml):
        y = read_yaml(yml)
        res = float(y.get('resolution', 0.05))
        origin = [float(v) for v in y.get('origin', '[0,0,0]').strip('[]').split(',')]

    total = a.size
    occ = int((a <= 30).sum())
    free = int((a >= 240).sum())
    unk = total - occ - free

    print('=' * 52)
    print(f'文件      {os.path.basename(pgm)}  ({os.path.getsize(pgm)} 字节)')
    print(f'尺寸      {w} x {h} px   =  {w * res:.2f} x {h * res:.2f} m')
    print(f'分辨率    {res} m/px     原点 {origin}')
    print(f'占据(黑)  {100 * occ / total:5.1f}%')
    print(f'自由(白)  {100 * free / total:5.1f}%')
    print(f'未知(灰)  {100 * unk / total:5.1f}%')

    ys, xs = np.where(a <= 30)
    if len(xs):
        x0 = origin[0] + xs.min() * res
        x1 = origin[0] + (xs.max() + 1) * res
        y0 = origin[1] + (h - 1 - ys.max()) * res
        y1 = origin[1] + (h - ys.min()) * res
        print(f'墙体范围  x [{x0:.2f}, {x1:.2f}]   y [{y0:.2f}, {y1:.2f}]')
        print(f'墙跨度    {x1 - x0:.2f} x {y1 - y0:.2f} m')

    rows = (a <= 30).sum(axis=1)
    cols = (a <= 30).sum(axis=0)
    print(f'最黑一行  {int(rows.max())} px = {rows.max() * res:.2f} m')
    print(f'最黑一列  {int(cols.max())} px = {cols.max() * res:.2f} m')

    edge = {
        '北(第0行)': (a[0, :] <= 30).mean(),
        '南(末行)': (a[h - 1, :] <= 30).mean(),
        '西(第0列)': (a[:, 0] <= 30).mean(),
        '东(末列)': (a[:, w - 1] <= 30).mean(),
    }
    print('边界占据率 ' + '  '.join(f'{k}{100 * v:.0f}%' for k, v in edge.items()))

    out = os.path.splitext(pgm)[0] + '_view.png'
    Image.fromarray(a).convert('RGB').resize((w * 3, h * 3), Image.NEAREST).save(out)
    print(f'预览图    {out}')
    print('=' * 52)
    return 0


if __name__ == '__main__':
    sys.exit(main())

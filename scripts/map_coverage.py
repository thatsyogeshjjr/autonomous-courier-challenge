#!/usr/bin/env python3
"""Report the cell composition of a saved map (free / occupied / unknown).

Usage: python3 scripts/map_coverage.py maps/courier_map.yaml [--label L]
Appends a row to results/reports/m3_map_coverage.csv.
"""
import argparse
import csv
import os

import numpy as np
import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))


def read_pgm(path):
    with open(path, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        return np.frombuffer(f.read(), np.uint8).reshape(h, w)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map_yaml')
    ap.add_argument('--label', default='')
    a = ap.parse_args()
    meta = yaml.safe_load(open(a.map_yaml))
    img = read_pgm(os.path.join(os.path.dirname(a.map_yaml), meta['image']))
    res = meta['resolution']
    free, occ = int((img >= 254).sum()), int((img <= 1).sum())
    total = img.size
    row = {'label': a.label or os.path.basename(a.map_yaml), 'width_m': round(img.shape[1] * res, 2),
           'height_m': round(img.shape[0] * res, 2), 'free_m2': round(free * res * res, 1),
           'occupied_m2': round(occ * res * res, 1), 'known_pct': round(100 * (free + occ) / total, 1)}
    out = os.path.join(REPO, 'results', 'reports', 'm3_map_coverage.csv')
    new = not os.path.exists(out)
    with open(out, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)
    print(row)


if __name__ == '__main__':
    main()

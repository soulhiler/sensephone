#!/usr/bin/env python3
"""Распаковать архив для разбора скана (<скан>_razbor.zip, с 0.19) для tools/lf_replay.

    python3 tools/unpack_razbor.py <скан>_razbor.zip <папка>

Кадры в архиве лежат в JPEG (kf/kf_NNNN.jpg) — lf_replay читает PPM, поэтому они переводятся обратно.
Глубины (kf/kf_NNNN_depth_mm.pgm) и keyframes.csv — как есть. После распаковки:

    lf_replay <папка>/kf <папка>/live_log.txt new <папка вывода>
"""
import os
import sys
import zipfile

from PIL import Image


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    src, out = sys.argv[1], sys.argv[2]
    os.makedirs(out, exist_ok=True)
    root = os.path.realpath(out)
    n_jpg = 0
    with zipfile.ZipFile(src) as z:
        for info in z.infolist():
            if info.is_dir():
                continue
            name = os.path.normpath(info.filename)
            dst = os.path.realpath(os.path.join(out, name))
            if not dst.startswith(root + os.sep):   # пути вне папки не принимаем
                continue
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            with z.open(info) as f, open(dst, 'wb') as o:
                o.write(f.read())
            if dst.endswith('.jpg') and os.path.basename(os.path.dirname(dst)) == 'kf':
                Image.open(dst).convert('RGB').save(dst[:-4] + '.ppm')
                os.remove(dst)
                n_jpg += 1
    print('распаковано в %s; кадров JPEG → PPM: %d' % (out, n_jpg))
    print('дальше: lf_replay %s/kf %s/live_log.txt new <папка вывода>' % (out, out))
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""Exportar / leer mapas en formato map_server (PGM + YAML, modo trinary)."""
import os
import numpy as np
import yaml

OCC, FREE, UNK = 0, 254, 205


def recortar(occ, ox, oy, res, margen_m=0.5):
    """Recorta la grilla trinaria (0 libre, 100 ocupado, -1 desconocido) a la zona explorada + margen."""
    known = occ != -1
    rows = np.where(known.any(1))[0]; cols = np.where(known.any(0))[0]
    m = int(round(margen_m/res))
    r0, r1 = max(0, rows[0]-m), min(occ.shape[0], rows[-1]+1+m)
    c0, c1 = max(0, cols[0]-m), min(occ.shape[1], cols[-1]+1+m)
    return occ[r0:r1, c0:c1], ox + c0*res, oy + r0*res


def exportar(occ, ox, oy, res, ruta_base, margen_m=0.5):
    """Escribe <ruta_base>.pgm y <ruta_base>.yaml. Devuelve (pgm, yaml, forma)."""
    sub, ox2, oy2 = recortar(occ, ox, oy, res, margen_m)
    img = np.full(sub.shape, UNK, np.uint8); img[sub == 0] = FREE; img[sub == 100] = OCC
    img = np.flipud(img)                       # PGM: primera fila = y maxima
    pgm, yml = ruta_base + '.pgm', ruta_base + '.yaml'
    with open(pgm, 'wb') as f:
        f.write(b'P5\n# Creado por tpf_slam (FastSLAM) - resolucion %.3f m\n%d %d\n255\n' % (res, img.shape[1], img.shape[0]))
        f.write(img.tobytes())
    with open(yml, 'w') as f:
        f.write(f'image: {os.path.basename(pgm)}\nmode: trinary\nresolution: {res}\n'
                f'origin: [{ox2:.4f}, {oy2:.4f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return pgm, yml, sub.shape


def leer(ruta_yaml):
    """Lee PGM+YAML y devuelve (occ trinaria 0/100/-1 con fila 0 = y minima, ox, oy, res), como un OccupancyGrid."""
    cfg = yaml.safe_load(open(ruta_yaml))
    pgm = os.path.join(os.path.dirname(ruta_yaml), cfg['image'])
    with open(pgm, 'rb') as f:
        assert f.readline().strip() == b'P5'
        line = f.readline()
        while line.startswith(b'#'): line = f.readline()
        w, h = map(int, line.split()); f.readline()
        img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
    img = np.flipud(img)
    occ = np.full(img.shape, -1, np.int8)
    p = (255 - img)/255.0 if cfg.get('negate', 0) == 0 else img/255.0
    occ[p > cfg['occupied_thresh']] = 100
    occ[p < cfg['free_thresh']] = 0
    # En 'trinary' el desconocido (205) cae entre ambos umbrales -> -1
    return occ, cfg['origin'][0], cfg['origin'][1], cfg['resolution']

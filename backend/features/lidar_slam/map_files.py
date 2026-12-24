"""Read and write saved maps in nav2_map_server format (trinary PGM + YAML).

Pixels are uint8 with row 0 at the top: 0 occupied, 205 unknown, 254 free.
"""
import os
from pathlib import Path

import numpy as np

OCCUPIED, UNKNOWN, FREE = 0, 205, 254
MAX_CELLS = 4000 * 4000


class MapFileError(ValueError):
    pass


def read_yaml(yaml_path):
    meta = {}
    for line in Path(yaml_path).read_text().splitlines():
        if ':' in line and not line.lstrip().startswith('#'):
            key, value = line.split(':', 1)
            meta[key.strip()] = value.strip()
    try:
        origin = [float(v) for v in meta['origin'].strip('[]').split(',')]
        resolution = float(meta['resolution'])
        image = meta['image'].strip('"\'')
    except (KeyError, ValueError):
        raise MapFileError('Map YAML is missing image, resolution or origin.')
    return {'image': image, 'resolution': resolution, 'origin': origin[:3] + [0.0] * (3 - len(origin[:3])),
            'negate': meta.get('negate', '0') not in ('0', 'false'),
            'occupied_thresh': float(meta.get('occupied_thresh', 0.65)),
            'free_thresh': float(meta.get('free_thresh', 0.196))}


def read_map(yaml_path):
    """Map metadata and trinary pixels."""
    from PIL import Image
    meta = read_yaml(yaml_path)
    image = Path(meta['image'])
    if not image.is_absolute():
        image = Path(yaml_path).parent / image
    with Image.open(str(image)) as handle:
        raw = np.asarray(handle.convert('L'), dtype=np.float32)
    occupancy = (255.0 - raw) / 255.0
    if meta['negate']:
        occupancy = 1.0 - occupancy
    pixels = np.full(raw.shape, UNKNOWN, dtype=np.uint8)
    pixels[occupancy < meta['free_thresh']] = FREE
    pixels[occupancy > meta['occupied_thresh']] = OCCUPIED
    return dict(meta, width=int(raw.shape[1]), height=int(raw.shape[0]), pixels=pixels)


def snap(pixels):
    """Any grey levels to the three map values."""
    pixels = np.asarray(pixels, dtype=np.uint8)
    result = np.full(pixels.shape, UNKNOWN, dtype=np.uint8)
    result[pixels >= 230] = FREE
    result[pixels < 100] = OCCUPIED
    return result


def _atomic(path, data):
    path = Path(path)
    tmp = path.with_name('.%s.tmp' % path.name)
    with open(str(tmp), 'wb') as handle:
        handle.write(data)
    os.replace(str(tmp), str(path))


def write_map(yaml_path, pixels, resolution, origin):
    """Write PGM + YAML. The image is written first, so a reader never sees a YAML without it."""
    yaml_path = Path(yaml_path)
    pixels = snap(pixels)
    if pixels.ndim != 2 or pixels.size == 0 or pixels.size > MAX_CELLS:
        raise MapFileError('Map image has an invalid size.')
    image_path = yaml_path.with_suffix('.pgm')
    header = b'P5\n%d %d\n255\n' % (pixels.shape[1], pixels.shape[0])
    _atomic(image_path, header + pixels.tobytes())
    text = ('image: %s\nmode: trinary\nresolution: %.6f\norigin: [%.6f, %.6f, %.6f]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n') % (
        image_path.name, float(resolution), float(origin[0]), float(origin[1]), float(origin[2]))
    _atomic(yaml_path, text.encode())
    return image_path

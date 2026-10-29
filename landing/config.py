"""Load config.yaml once. `get(C, 'a.b')` raises on a missing key - no silent defaults."""
import os, yaml

PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config.yaml')


def load(path=PATH):
    with open(path) as fh:
        return yaml.safe_load(fh)


def get(cfg, dotted):
    node = cfg
    for part in dotted.split('.'):
        if not isinstance(node, dict) or part not in node:
            raise KeyError(f'{dotted!r} not in config.yaml')
        node = node[part]
    return node


def aim(cfg, markers):
    """Where the body origin lands, carrier frame (x forward, y left): the aim marker minus the
    lens offset, so the lens is over the marker at touchdown and a yaw turn moves nothing."""
    m = next(m for m in markers.values() if m.get('aim')); cam = get(cfg, 'vehicle.cam_xyz')
    return (m['x'] - cam[0], m['y'] + cam[1])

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

"""Entry point copied into an isolated Webots controller by practice_batch."""
import json
from pathlib import Path
import runpy
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from robot import config as cfg
import numpy as np

settings = json.loads((ROOT / 'practice-settings.json').read_text(encoding='utf-8'))
for key, value in settings['overrides'].items():
    setattr(cfg, key, value)
np.random.seed(settings['seed'])
sys.argv = [sys.argv[0], *settings.get('controller_args', [])]
(ROOT / 'runtime-settings.json').write_text(json.dumps({key: value for key, value in vars(cfg).items()
    if key.isupper() and isinstance(value, (str, float, int, bool, list, dict))}, indent=2), encoding='utf-8')

# Suppress only intermediate GUI rendering; retain the final map artifact.
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.pause = lambda *args, **kwargs: None
from robot.slam import visualization
OriginalViewer = visualization.MatplotlibMapViewer


class DeferredViewer:
    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs
        self.latest = None
        self.fig = self

    def update(self, *args, **kwargs):
        self.latest = (args, kwargs)

    def savefig(self, *args, **kwargs):
        if self.latest is not None:
            viewer = OriginalViewer(*self.args, **self.kwargs)
            viewer.update(*self.latest[0], **self.latest[1])
            viewer.fig.savefig(*args, **kwargs)
            viewer.close()

    def close(self):
        pass


visualization.MatplotlibMapViewer = DeferredViewer
runpy.run_path(str(Path(__file__).with_name('explorer_body.py')), run_name='__main__')

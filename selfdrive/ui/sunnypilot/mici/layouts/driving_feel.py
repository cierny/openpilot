from collections.abc import Callable

from openpilot.selfdrive.controls.lib import long_tune
from openpilot.selfdrive.ui.mici.widgets.button import BigMultiToggle, GreyBigButton
from openpilot.system.ui.widgets.scroller import NavScroller


class DrivingFeelLayoutMici(NavScroller):
  def __init__(self, back_callback: Callable):
    super().__init__()
    self.set_back_callback(back_callback)

    self._toggles = {key: BigMultiToggle(key, list(long_tune.OPTIONS), select_callback=lambda option, k=key: self._save(k, option))
                     for key in long_tune.DEFAULTS}
    self._scroller.add_widgets([
      *self._toggles.values(),
      GreyBigButton("", "changes apply when you stop or disengage"),
    ])
    self._refresh()

  def _save(self, key: str, option: str):
    try:
      long_tune.save(long_tune.load() | {key: long_tune.OPTIONS.index(option)})
    except OSError:
      self._refresh()  # show what is really stored

  def _refresh(self):
    for key, level in long_tune.load().items():
      self._toggles[key].set_value(long_tune.OPTIONS[level])

  def show_event(self):
    super().show_event()
    self._refresh()

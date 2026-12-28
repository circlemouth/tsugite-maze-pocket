from .captive import TRACKS
from .differential import DIFF
from .drive import DRIVES
from .ends import ENDS
from .gears import GEARS
from .junction import JUNCTION
from .links import LINKS
from .logic import LOGIC
from .orbit import ORBITS
from .signals import SIGNALS
from .spatial import SPACE
from .springs import SPRINGS
from .studies import STUDIES

units = tuple(
    sorted(
        ENDS
        + STUDIES
        + [JUNCTION]
        + SPACE
        + SIGNALS
        + LINKS
        + SPRINGS
        + [DIFF]
        + GEARS
        + TRACKS
        + DRIVES
        + LOGIC
        + ORBITS,
        key=lambda unit: unit.code,
    )
)
lookup = {u.code: u for u in units}

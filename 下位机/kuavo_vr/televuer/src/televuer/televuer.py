"""Protected loader for the TeleVuer implementation."""

from __future__ import annotations

import sys as _sys
from importlib.machinery import SourcelessFileLoader as _SourcelessFileLoader
from importlib.util import module_from_spec as _module_from_spec
from importlib.util import spec_from_loader as _spec_from_loader
from pathlib import Path as _Path


_PYC_PATH = _Path(__file__).with_name("_protected") / "televuer.pyc"
_LOADER = _SourcelessFileLoader(__name__, str(_PYC_PATH))
_SPEC = _spec_from_loader(__name__, _LOADER, origin=str(_PYC_PATH))

if _SPEC is None:
    raise ImportError(f"Cannot load protected module: {_PYC_PATH}")

_MODULE = _module_from_spec(_SPEC)
_MODULE.__package__ = __package__
_MODULE.__file__ = str(_PYC_PATH)

try:
    import vuer as _vuer
    if not hasattr(_vuer, "Vuer"):
        from vuer.server import Vuer as _Vuer
        _vuer.Vuer = _Vuer
except Exception:
    pass

_sys.modules[__name__] = _MODULE
_LOADER.exec_module(_MODULE)
globals().update(_MODULE.__dict__)

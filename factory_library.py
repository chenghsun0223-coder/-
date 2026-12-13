"""將英文 factory_library 匯入名稱連接到中文資料夾中的同一份工廠功能庫。"""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import sys


_package_root = Path(__file__).resolve().parent / "工廠共用功能庫"
_spec = spec_from_file_location(
    __name__, _package_root / "__init__.py",
    submodule_search_locations=[str(_package_root)],
)
if _spec is None or _spec.loader is None:
    raise ImportError(f"Factory library package is missing: {_package_root}")
_package = module_from_spec(_spec)
sys.modules[__name__] = _package
_spec.loader.exec_module(_package)

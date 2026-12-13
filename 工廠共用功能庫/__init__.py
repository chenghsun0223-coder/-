"""將中文分類資料夾對應到既有英文套件名稱，提供同一份工廠共用功能。"""
from importlib.machinery import PathFinder
from importlib.util import module_from_spec
import sys


# 保留既有英文匯入路徑，實際檔案依中文職責分類，無須複製功能程式。
_subpackage_folders = {
    "command_processing": "指令處理",
    "devices": "設備與物件",
    "arm_operations": "手臂作業",
    "agv_transport": "AGV運輸",
    "state_tracking": "狀態與紀錄",
    "simulator_bridge": "模擬器介接",
}
for _name, _folder in _subpackage_folders.items():
    _qualified_name = f"{__name__}.{_name}"
    if _qualified_name not in sys.modules:
        _spec = PathFinder.find_spec(f"{__name__}.{_folder}", __path__)
        if _spec is None:
            raise ImportError(f"Factory subpackage folder is missing: {_folder}")
        _spec.name = _qualified_name
        sys.modules[_qualified_name] = module_from_spec(_spec)
    setattr(sys.modules[__name__], _name, sys.modules[_qualified_name])

from .function_entry import *
from .function_entry import __all__

from __future__ import annotations
import importlib
import sys
from typing import TYPE_CHECKING

from ._bindings import *
from ._bindings import __version__

if TYPE_CHECKING:
    # Type checkers follow this import to upc.py, which star-imports the generated _bindings/upc.pyi stub, so
    # rby1_sdk.upc.* keeps its stub types instead of the plain ModuleType that importlib.import_module returns.
    from . import upc
else:
    # Rebinds rby1_sdk.upc from the extension submodule (set by the star import above) to the upc.py wrapper, which
    # re-exports it and adds Python helpers (leader_arm_model_path). `from . import upc` would return the extension
    # submodule unchanged at run time, because the package attribute already exists.
    upc = importlib.import_module(".upc", __name__)

# from ._robot_command import *

from typing import overload, Literal, Union


@overload
def create_robot(address: str, model_name: Literal["a"]) -> _bindings.Robot_A: ...
@overload
def create_robot(address: str, model_name: Literal["m"]) -> _bindings.Robot_M: ...
@overload
def create_robot(address: str, model_name: Literal["ub"]) -> _bindings.Robot_UB: ...
@overload
def create_robot(
    address: str, model_name: str
) -> Union[
    _bindings.Robot_A, _bindings.Robot_M, _bindings.Robot_UB
]: ...


def create_robot(address: str, model_name: str):
    """
    Create a robot instance for a specific RB-Y1 model.

    This function is a thin wrapper around the internal
    `_bindings._create_robot` and provides IDE/type checker
    support via overloads.

    Parameters
    ----------
    address : str
        Network address of the robot, e.g. "192.168.1.100:50051".
    model_name : str
        Robot model identifier (case-insensitive). Supported values are:

            - "a"   → Robot_A
            - "m"   → Robot_M
            - "ub"  → Robot_UB

    Returns
    -------
    Robot_A or Robot_M or Robot_UB
        Configured robot instance corresponding to the specified model.

    Raises
    ------
    RuntimeError
        If the model name is unknown or unsupported.

    See Also
    --------
    _bindings.create_robot_a : Directly create a Robot A instance.
    _bindings.create_robot_m : Directly create a Robot M instance.
    _bindings.create_robot_ub : Directly create a Robot UB instance.

    Examples
    --------
    >>> from rby1_sdk import create_robot
    >>> robot = create_robot("192.168.1.100:50051", "a")

    >>> robot = create_robot("192.168.1.100:50051", "ub")
    """
    return _bindings._create_robot(address, model_name)

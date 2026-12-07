""" ModalAI Starling 2 Max simulation model: paths, spec, and Genesis entry point. """

from pathlib import Path
from .params import load_params, model_names
from .drone import derive
from .rotors import rotors_for

__all__ = ["models_dir", "urdf_path", "sdf_path", "load_params", "derive", "model_names", "rotors_for", "payload_urdf_path", "tether_params"]

PACKAGE = "starling2max_description"

def models_dir() -> Path:
    """ models/ of colcon install if available, else the source tree """
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory(PACKAGE)) / "models"
        if share.is_dir():
            return share
    except Exception:
        pass
    return Path(__file__).resolve().parent.parent / "models"

def sdf_path(variant: str = "starling2max") -> Path:
    return models_dir() / variant / "model.sdf"

def urdf_path(variant: str = "starling2max") -> Path:
    path = models_dir() / variant / "model.urdf"
    if not path.is_file():
        raise FileNotFoundError(f"{path} (known models: {model_names()})")
    return path

def payload_urdf_path(variant: str) -> Path:
    """ payload URDF of a tether variant, e.g. 'starling2max_tether3x' """
    path = models_dir() / variant / "payload.urdf"
    if not path.is_file():
        raise FileNotFoundError(f"{path} (is {variant!r} a tether variant? known models: {model_names()})")
    return path

def tether_params(variant: str) -> dict:
    """ resolved tether context of a tether variant: count, cables (drone, payload) xyz pairs, plugin params, payload """
    from . import tether
    t = tether.derive(load_params(variant))["tether"]
    if t is None:
        raise ValueError(f"{variant!r} has no tether section")
    return t



# CONSIDER THIS??

# def genesis_morph(variant: str = "starling2max") -> Path:
#     """ gs.morph.Drone for this model; extra kwargs (pos, euler, ...) pass through """
#     import genesis as gs
#     rotors = rotors_for(load_params(variant), "genesis")
#     return gs.morphs.Drone(
#         file=str(urdf_path(variant)),
#         propellers_link_name=[f"prop{i}_link" for i in range(len(rotors))]
#         propellers_spin=[r.spin_sign for r in rotors],
#         **kwargs,
#     )
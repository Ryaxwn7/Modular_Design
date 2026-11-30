from importlib import import_module

__all__ = [
    "MJWPreConnectedUnitLocationsConfig",
    "MJWHomogeneousSwarm",
    "MJWSwarmConfig",
    "MJWSwarmPool",
]


def __getattr__(name: str) -> object:
    if name not in __all__:
        raise AttributeError(name)
    module = "mjw_swarm_config" if name == "MJWSwarmConfig" else "mjw_homogeneous_swarm"
    value = getattr(import_module(f"{__name__}.{module}"), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    return sorted(set(globals()) | set(__all__))

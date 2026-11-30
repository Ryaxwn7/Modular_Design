from importlib import import_module
from importlib.metadata import PackageNotFoundError, version

try:
    __version__ = version("swarmbots")
except PackageNotFoundError:
    __version__ = "0.0.0"

__all__ = [
    "ALL_BENCHMARK_IDS",
    "CORE_BENCHMARK_IDS",
    "CUSTOM_BENCHMARK_IDS",
    "EvaluationResult",
    "__version__",
    "evaluate_policy",
    "get_benchmark_spec",
    "list_benchmarks",
    "make_env",
    "make_scenario",
    "record_policy",
]


def __getattr__(name: str) -> object:
    """Keep CPU-only CAD and kinematics imports independent of the training runtime."""
    if name not in __all__:
        raise AttributeError(name)
    value = getattr(import_module("swarmbots.benchmark"), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    return sorted(set(globals()) | set(__all__))

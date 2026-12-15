"""Runtime contract and loader for the Isaac Sim bridge.

The SuperNav process must remain importable without Isaac Sim.  Isaac SDK
imports therefore live in a runtime driver loaded by the bridge process.  A
driver is a small object with ``open_scene``, ``handle`` and ``close_scene``
methods; the bridge owns the protocol and session bookkeeping around it.
"""

from __future__ import annotations

import importlib
import inspect
import os
from typing import Any, Mapping, Protocol


class IsaacRuntime(Protocol):
    def open_scene(self, payload: Mapping[str, Any]) -> Mapping[str, Any]: ...

    def handle(
        self,
        action: str,
        payload: Mapping[str, Any],
        session: Any,
    ) -> Mapping[str, Any]: ...

    def close_scene(self, session: Any) -> None: ...


class MissingIsaacRuntime:
    """Fail with an actionable message when no scene driver was configured."""

    def _error(self) -> None:
        module = os.environ.get("SUPERNAV_ISAAC_RUNTIME_MODULE", "")
        raise RuntimeError(
            "No Isaac Sim runtime driver is configured. Set "
            "SUPERNAV_ISAAC_RUNTIME_MODULE to a module that exposes "
            "create_runtime(config), or pass a runtime object to IsaacAdapter."
            + (f" Current module setting: {module!r}." if module else "")
        )

    def open_scene(self, payload: Mapping[str, Any]) -> Mapping[str, Any]:
        del payload
        self._error()
        return {}

    def handle(self, action: str, payload: Mapping[str, Any], session: Any) -> Mapping[str, Any]:
        del action, payload, session
        self._error()
        return {}

    def close_scene(self, session: Any) -> None:
        del session


def _call_factory(factory: Any, config: Mapping[str, Any]) -> Any:
    """Call factories written either as ``create_runtime()`` or with config."""
    try:
        signature = inspect.signature(factory)
    except (TypeError, ValueError):
        return factory(config)
    required = [
        parameter
        for parameter in signature.parameters.values()
        if parameter.kind in (parameter.POSITIONAL_ONLY, parameter.POSITIONAL_OR_KEYWORD)
        and parameter.default is parameter.empty
    ]
    return factory(config) if required else factory()


def load_runtime(config: Mapping[str, Any] | None = None) -> IsaacRuntime:
    """Load the configured driver without importing Isaac modules eagerly."""
    config = config or {}
    environment = config.get("environment", {}) if isinstance(config, Mapping) else {}
    module_name = str(
        (environment.get("runtime_module") if isinstance(environment, Mapping) else None)
        or os.environ.get("SUPERNAV_ISAAC_RUNTIME_MODULE", "")
    ).strip()
    if not module_name:
        return MissingIsaacRuntime()
    factory_name = str(
        (environment.get("runtime_factory") if isinstance(environment, Mapping) else None)
        or os.environ.get("SUPERNAV_ISAAC_RUNTIME_FACTORY", "create_runtime")
    ).strip()
    module = importlib.import_module(module_name)
    factory = getattr(module, factory_name, None)
    if factory is None:
        raise RuntimeError(
            f"Isaac runtime module {module_name!r} has no {factory_name}() factory"
        )
    runtime = _call_factory(factory, config)
    if not all(hasattr(runtime, name) for name in ("open_scene", "handle", "close_scene")):
        raise TypeError(
            f"Isaac runtime {module_name!r} must implement open_scene(), handle(), close_scene()"
        )
    return runtime


__all__ = ["IsaacRuntime", "MissingIsaacRuntime", "load_runtime"]

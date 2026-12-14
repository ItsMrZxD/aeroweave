"""Bring your own intruder controller (docs/byo-attacker-spec.md). Pure stdlib.

A scenario may name what flies an intruder:

    "attackers": {"intruder": {"code": "my_module.MyController", "args": {...}},
                  "3":        {"policy": "models/my-pilot.json"}}

attacker_factories() turns that block into factories for TeamRunner. A "policy" is
data. A "code" entry names Python to import, which runs it, so it is refused unless
the caller asks for it with allow_code=True.
"""

import copy
import importlib
import importlib.util
import inspect
import os
import sys
from pathlib import Path

from .controller import DroneController
from .scenario import ScenarioError, check_attackers, load_scenario

_POLICY_LOADER = Path(__file__).resolve().parents[2] / "tools" / "load_policy.py"


def attacker_factories(scenario, *, allow_code=False, policy_root=".", code_root="."):
    """{"intruder" or drone id: factory} from the scenario's "attackers" block.

    scenario: a path or a dict. policy_root: the folder "policy" paths start in.
    code_root: the folder "code" modules are looked for first (installed modules are
    found too). Neither may be left through a path or a link. Raises ScenarioError.
    """
    if not isinstance(scenario, dict):
        scenario = load_scenario(scenario)
    block = scenario.get("attackers", {})
    check_attackers(block, "attackers")
    teams = {d.get("id"): d.get("team") for d in scenario.get("drones", [])}

    entries = []            # every key is checked before anything is loaded
    for key, entry in block.items():
        if key == "intruder":
            entries.append((key, f"attackers.{key}", entry))
        elif type(key) is int or key.isdigit():     # else a comment key
            drone = int(key)
            if teams.get(drone) != "intruder":
                raise ScenarioError(f"attackers.{key}: there is no intruder drone {drone}")
            entries.append((drone, f"attackers.{key}", entry))
    if allow_code is not True:
        for _, where, entry in entries:
            if "code" in entry:
                raise ScenarioError(
                    f'{where}.code: "{entry["code"]}" is code, and loading it runs it. '
                    "If you trust this scenario, pass allow_code=True "
                    '(TeamRunner.run(..., attackers="allow"))')

    factories = {}
    for key, where, entry in entries:
        if "policy" in entry:
            factories[key] = _from_policy(entry["policy"], policy_root, f"{where}.policy")
        else:
            factories[key] = _from_code(entry["code"], entry.get("args", {}), code_root,
                                        f"{where}.code")
    return factories


def _inside(root, path, where):
    """root / path, refused if it leaves root. The text is checked first, so that a
    path to another machine is never even looked up."""
    full = Path(os.path.abspath(root / path))
    if not (full.is_relative_to(root) and full.resolve().is_relative_to(root)):
        raise ScenarioError(f'{where}: "{path}" leaves the folder {root}')
    return full


def _policy_tools():
    name = "aeroweave._load_policy"
    module = sys.modules.get(name)
    if module is None:
        spec = importlib.util.spec_from_file_location(name, _POLICY_LOADER)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        sys.modules[name] = module
    return module


def _from_policy(value, policy_root, where):
    path = _inside(Path(policy_root).resolve(), value, where)
    tools = _policy_tools()
    try:
        return tools.as_controller(tools.load_policy(path))
    except (OSError, ValueError, KeyError, TypeError, AttributeError) as e:
        raise ScenarioError(f'{where}: cannot load "{value}" '
                            f"({type(e).__name__}: {e})") from e


def _import(dotted, code_root, where):
    """The object a "module.Name" names."""
    parts = dotted.split(".")
    if len(parts) < 2 or not all(part.isidentifier() for part in parts):
        raise ScenarioError(f'{where}: "{dotted}" is not a dotted "module.Name"')
    *modules, name = parts
    root = Path(code_root).resolve()
    local = (root / modules[0]).is_dir() or (root / f"{modules[0]}.py").is_file()
    if local:
        for k in range(1, len(modules) + 1):
            base = Path(*modules[:k])
            for path in (base, base.with_name(base.name + ".py"), base / "__init__.py"):
                _inside(root, path, where)
        sys.path.insert(0, str(root))
        importlib.invalidate_caches()
    try:
        module = importlib.import_module(".".join(modules))
        target = getattr(module, name)
    except (ImportError, AttributeError) as e:
        raise ScenarioError(f'{where}: cannot import "{dotted}" ({e})') from e
    finally:
        if local:
            sys.path.remove(str(root))
    file = getattr(module, "__file__", None)
    if local and file and not Path(file).resolve().is_relative_to(root):
        raise ScenarioError(f'{where}: another module called "{module.__name__}" is '
                            f"already loaded, from {file}")
    return target


def _from_code(dotted, args, code_root, where):
    target = _import(dotted, code_root, where)
    if inspect.isclass(target):
        usable = issubclass(target, DroneController)
    else:
        usable = callable(target) and not isinstance(target, DroneController)
    if not usable:
        raise ScenarioError(f'{where}: "{dotted}" is neither a DroneController class '
                            "nor a function that makes one")
    return lambda: target(**copy.deepcopy(args))

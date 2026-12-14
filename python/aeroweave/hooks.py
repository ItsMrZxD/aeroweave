"""Experiment hooks (docs/design.md section 3).

A hook is any object with some of these methods; run(..., hooks=[hook]) calls them:

    reset(info)                       once, before the first step; info as for
                                      FleetController.reset, plus "seed"
    before_step(t, world_view)        before each control step; may inject faults
    after_step(t, truth, events)      after it: true States and that step's Events;
                                      may return a dict of extra metrics
    metrics()                         once, at the end; returns a dict

What after_step returns is kept (a later value of a key replaces an earlier one,
so a hook that wants a total returns the running total), metrics() is added on
top, and the result goes to metrics.json under "hooks" -> the hook's name (its
`name` attribute, else its class name). Hooks never see the controller.

InjectAt is a ready-made hook that starts one fault once.
"""


class WorldView:
    """What a hook may do with the world."""

    def __init__(self, world):
        self._world = world

    def time(self):
        return self._world.time()

    def truth(self):
        """Exact state, a list of State."""
        return self._world.truth()

    def inject(self, kind, drone_id, duration=0.0, strength=None, beam=0):
        """Start a fault (name or FAULT_* code) on a drone with the coming step.

        It injects now, every call; calling it every step re-starts the fault each
        step (so it lasts until `duration` after the last call). For a fault that
        starts once, use InjectAt or remember that you have injected it.

        duration <= 0: until the end of the run. strength None: the fault's default.
        """
        self._world.inject(kind, drone_id, duration, strength, beam)


class InjectAt:
    """A hook that starts one fault, once, at the first step with time >= t.

    kind, drone_id, duration, strength and beam are as for WorldView.inject (any
    fault name, "gps_jump" and "range_burst" included):
    run(..., hooks=[InjectAt(5.0, "gps_dropout", 0, duration=2.0)])
    """

    def __init__(self, t, kind, drone_id, duration=0.0, strength=None, beam=0):
        self.t = t
        self.fault = (kind, drone_id, duration, strength, beam)
        self.injected = False

    def reset(self, info):
        self.injected = False

    def before_step(self, t, world_view):
        # The tolerance covers step times such as 0.9999999999999999.
        if not self.injected and t >= self.t - 1e-9:
            self.injected = True
            world_view.inject(*self.fault)


class Hooks:
    """Calls a run's hooks and collects what they measure."""

    def __init__(self, hooks, world):
        self.hooks = list(hooks)
        self.view = WorldView(world)
        self.results = {}          # name -> dict
        self.names = []
        for hook in self.hooks:
            base = name = getattr(hook, "name", None) or type(hook).__name__
            number = 1
            while name in self.results:
                number += 1
                name = f"{base}_{number}"
            self.names.append(name)
            self.results[name] = {}

    def __bool__(self):
        return bool(self.hooks)

    def _each(self, method):
        for name, hook in zip(self.names, self.hooks):
            function = getattr(hook, method, None)
            if function is not None:
                yield name, function

    def reset(self, info):
        for _name, reset in self._each("reset"):
            reset(info)

    def before_step(self, t):
        for _name, before in self._each("before_step"):
            before(t, self.view)

    def after_step(self, t, truth, events):
        for name, after in self._each("after_step"):
            self._keep(name, after(t, list(truth), list(events)))

    def metrics(self):
        for name, final in self._each("metrics"):
            self._keep(name, final())
        return self.results

    def _keep(self, name, values):
        if values is None:
            return
        if not isinstance(values, dict):
            raise TypeError(f"hook {name} must return a dict or None, "
                            f"got {type(values).__name__}")
        self.results[name].update(values)

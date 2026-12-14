"""Many training episodes stepped together (docs/p3-spec.md, P3b).

    venv = AeroVecEnv("scenarios/3d/wall-hop.json", 8, seed=1)
    obs, infos = venv.reset()                       # lists, one entry per episode
    obs, rewards, terminated, truncated, infos = venv.step(actions)

VecEnv wraps AeroEnvs you made yourself; AeroVecEnv makes n of them from one
scenario. Everything comes back as lists with one entry per env, in env order.

Sub-envs are independent: env i starts from the seed `seed + i * SEED_STRIDE` and goes
on seed + 1, seed + 2, ... for its next episodes, so no two envs ever fly the same
seed. Env i of a vector env is therefore step for step the same as a single
AeroEnv(scenario, seed=seed + i * SEED_STRIDE) given the same actions.

Auto-reset: an env whose episode ends (terminated or truncated) is reset at once, so
the next step() needs no reset(). For that env the returned observation is the new
episode's first one; the old episode's last observation is info["final_observation"],
the new episode's reset info is info["reset_info"], and the rest of info (obs, truth,
metrics, ...) is that of the step that ended the old episode, as it came from
AeroEnv.step.

Sequential and deterministic by default. AeroVecEnv(processes=k) with k > 0 puts the
envs in k worker processes (stdlib multiprocessing, "spawn"), which gives exactly the
same results, faster for many or slow envs; scripts that use it need the usual
`if __name__ == "__main__":` guard, and the env arguments must be picklable.
"""

import multiprocessing
import traceback

from .env import AeroEnv

SEED_STRIDE = 1_000_003       # between the first seeds of two envs


def _seeds(base, n):
    return [base + i * SEED_STRIDE for i in range(n)]


class _Chunk:
    """Some envs, stepped one after the other in this process."""

    def __init__(self, envs):
        self.envs = list(envs)

    def reset(self, seeds):
        done = [env.reset(seed=seed) for env, seed in zip(self.envs, seeds)]
        return [obs for obs, _ in done], [info for _, info in done]

    def step(self, actions):
        results = []
        for env, action in zip(self.envs, actions):
            obs, reward, terminated, truncated, info = env.step(action)
            if terminated or truncated:
                info = dict(info)
                info["final_observation"] = obs
                obs, info["reset_info"] = env.reset()
            results.append((obs, reward, terminated, truncated, info))
        return results

    def close(self):
        for env in self.envs:
            env.close()


class _Local:
    """A _Chunk in this process, with the send / receive interface of _Remote."""

    def __init__(self, envs):
        self.chunk = _Chunk(envs)
        self._result = None

    def send(self, command, payload):
        self._result = getattr(self.chunk, command)(payload)

    def receive(self):
        return self._result

    def close(self):
        self.chunk.close()


def _serve(connection, scenario, kwargs, seeds):
    """The worker process: builds its envs, then answers commands until closed."""
    chunk = None
    try:
        chunk = _Chunk([AeroEnv(scenario, seed=seed, **kwargs) for seed in seeds])
        connection.send(("ok", None))
        while True:
            command, payload = connection.recv()
            if command == "close":
                break
            connection.send(("ok", getattr(chunk, command)(payload)))
    except EOFError:      # the parent went away
        pass
    except BaseException:
        try:
            connection.send(("error", traceback.format_exc()))
        except Exception:
            pass
    finally:
        if chunk is not None:
            chunk.close()
        connection.close()


class _Remote:
    """A _Chunk in a worker process."""

    def __init__(self, context, scenario, kwargs, seeds):
        self.connection, child = context.Pipe()
        self.process = context.Process(target=_serve, args=(child, scenario, kwargs, seeds),
                                       daemon=True)
        self.process.start()
        child.close()
        self.receive()      # wait until its envs are built

    def send(self, command, payload):
        self.connection.send((command, payload))

    def receive(self):
        try:
            status, value = self.connection.recv()
        except EOFError:
            raise RuntimeError("an AeroVecEnv worker process died") from None
        if status == "error":
            raise RuntimeError(f"an AeroVecEnv worker failed:\n{value}")
        return value

    def close(self):
        try:
            self.connection.send(("close", None))
        except (OSError, ValueError):
            pass
        self.process.join(timeout=10)
        if self.process.is_alive():
            self.process.terminate()
        self.connection.close()


class VecEnv:
    """AeroEnvs (or anything shaped like one) stepped together, module text above.

    envs: a list of envs, at least one. They must all take the same actions and give
    the same observation shape. The envs are owned by the VecEnv: close() closes them.
    """

    def __init__(self, envs, *, seed=0):
        envs = list(envs)
        self._init(len(envs), seed, [_Local(envs)], [len(envs)])
        self.envs = envs
        self.single_observation_space = envs[0].observation_space
        self.single_action_space = envs[0].action_space

    def _init(self, n, seed, backends, sizes):
        if n < 1:
            raise ValueError("a vector env needs at least one env")
        if type(seed) is not int:
            raise ValueError(f"seed must be a whole number, got {seed!r}")
        self.num_envs = n
        self.seed = seed
        self._backends = backends
        self._sizes = sizes
        self._started = False
        self._closed = False

    # -- the Gymnasium vector shape -------------------------------------------------

    def reset(self, seed=None):
        """Start every episode: (observations, infos), lists. seed: env i starts
        episode seed + i * SEED_STRIDE; without one, each env goes on with its own
        seeds (its first episode: the constructor's seed + i * SEED_STRIDE)."""
        self._check_open()
        if seed is None:
            seeds = [None] * self.num_envs
        elif type(seed) is not int:
            raise ValueError(f"seed must be a whole number, got {seed!r}")
        else:
            seeds = _seeds(seed, self.num_envs)
        obs, infos = self._call("reset", self._split(seeds))
        self._started = True
        return obs, infos

    def step(self, actions):
        """One control step in every env: (observations, rewards, terminated,
        truncated, infos), lists. An env that ends is reset at once (module text)."""
        self._check_open()
        if not self._started:
            raise RuntimeError("call reset() before step()")
        actions = list(actions)
        if len(actions) != self.num_envs:
            raise ValueError(f"step needs {self.num_envs} actions, got {len(actions)}")
        results = self._call("step", self._split(actions))
        obs, rewards, terminated, truncated, infos = (list(column) for column in zip(*results))
        return obs, rewards, terminated, truncated, infos

    def close(self):
        if self._closed:
            return
        self._closed = True
        for backend in self._backends:
            backend.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False

    def __len__(self):
        return self.num_envs

    # -- inside ---------------------------------------------------------------------

    def _check_open(self):
        if self._closed:
            raise RuntimeError("the vector env is closed")

    def _split(self, items):
        """One list per backend, in env order."""
        parts, at = [], 0
        for size in self._sizes:
            parts.append(items[at:at + size])
            at += size
        return parts

    def _call(self, command, parts):
        # Send to every backend first, so worker processes run side by side.
        for backend, part in zip(self._backends, parts):
            backend.send(command, part)
        answers = [backend.receive() for backend in self._backends]
        if command == "reset":
            return ([o for obs, _ in answers for o in obs],
                    [i for _, infos in answers for i in infos])
        return [row for rows in answers for row in rows]


class AeroVecEnv(VecEnv):
    """n AeroEnvs of one scenario (module text above).

    scenario, seed, and the keyword arguments of AeroEnv (drone, reward, action,
    observe, k_neighbours, render_mode, runs_dir, engine) are the same for every env;
    seed is the base seed (see SEED_STRIDE). processes: 0 (default) steps all envs in
    this process; k > 0 splits them over k worker processes (no engine= then).
    """

    def __init__(self, scenario, n, *, seed=0, processes=0, **env_kwargs):
        if type(n) is not int or n < 1:
            raise ValueError(f"n must be a whole number >= 1, got {n!r}")
        if type(processes) is not int or processes < 0:
            raise ValueError(f"processes must be a whole number >= 0, got {processes!r}")
        seeds = _seeds(seed, n) if type(seed) is int else None
        if seeds is None:
            raise ValueError(f"seed must be a whole number, got {seed!r}")
        backends, sizes = [], []
        try:
            if processes == 0:
                envs = [AeroEnv(scenario, seed=s, **env_kwargs) for s in seeds]
                backends, sizes = [_Local(envs)], [n]
                self.envs = envs
                probe = envs[0]
            else:
                if env_kwargs.get("engine") is not None:
                    raise ValueError("engine= cannot be sent to worker processes")
                probe = AeroEnv(scenario, seed=seed, **env_kwargs)
                self.envs = None
                context = multiprocessing.get_context("spawn")
                per = -(-n // min(processes, n))      # envs per worker, rounded up
                for at in range(0, n, per):
                    chunk = seeds[at:at + per]
                    backends.append(_Remote(context, scenario, env_kwargs, chunk))
                    sizes.append(len(chunk))
        except BaseException:
            for backend in backends:
                backend.close()
            raise
        self.single_observation_space = probe.observation_space
        self.single_action_space = probe.action_space
        if processes != 0:
            probe.close()
        self._init(n, seed, backends, sizes)

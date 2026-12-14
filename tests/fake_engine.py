"""A tiny pure-Python Engine for testing the runner without the DLL.

Not a physics model: a drone flies exactly at the commanded velocity. Every
drone sees every other one, and a radio message reaches everyone it is for at
the end of the next step.

M6: every message ends in a RadioOutcome. Tests can break things on purpose:
`radio` decides the fate of a message, `sense` changes the observations, `crash`
makes drones hit each other and `slow` makes a drone fly less than it is told.

M4 parts, all as simple as they can be: a ground link where every observation
arrives `lag` steps late and drones in `deaf` are never in reach; injected faults
only make events (drone_failure also stops the drone); a drone type with
"battery" loses hover_drain per second; a range finder reads max_range on every
beam, except beam 1, which is dead.
"""

import json
import math
import random

from aeroweave import (CMD_NONE, CMD_VELOCITY, DRONE_ACTIVE, DRONE_CRASHED, DRONE_LANDED,
                       EV_COLLISION, EV_DRONE_LOST, EV_END, EV_FAULT, EV_FAULT_END,
                       EV_GOAL_REACHED, FAULT_CODES, FAULT_DRONE_FAILURE, HIT_DRONE,
                       LINK_DOWNLINK, LINK_RADIO, LINK_UPLINK, LOST_BATTERY, LOST_CRASH,
                       LOST_FAILURE, OUT_DELIVERED, OUT_OUT_OF_RANGE, OUT_RECEIVER_GONE,
                       OUT_SENDER_GONE, Engine, EngineError, Envelope, Event, GroundObs,
                       Neighbour, Obs, RadioOutcome, State, World)

ALL_FLAGS = 0xF


class FakeEngine(Engine):
    name = "fake"

    def __init__(self, collide_at=(), noise=0.0, lag=1, deaf=(), radio=None,
                 sense=None, crash=None, slow=None):
        self.collide_at = set(collide_at)  # step numbers that cause a collision
        self.radio = radio          # (link, from, to, step) -> None or (outcome, cause)
        self.sense = sense          # (step, [Obs]) -> [Obs]
        self.crash = crash or {}    # step number -> [(drone, drone)] that collide
        self.slow = slow or {}      # drone -> share of the commanded velocity it flies
        self.noise = noise
        self.lag = lag                     # ground link delay, in steps
        self.deaf = set(deaf)              # drones the ground link never reaches
        self.worlds = []

    def version(self):
        return "0.0-fake"

    def create(self, scenario, seed=0, cheat=False):
        if isinstance(scenario, str):
            scenario = json.loads(scenario)
        world = FakeWorld(self, scenario, seed, 0.0 if cheat else self.noise)
        self.worlds.append(world)
        return world


class FakeWorld(World):
    has_ground_link = True
    has_radio_outcomes = True

    def __init__(self, engine, scenario, seed, noise):
        self.engine = engine
        self.scenario = scenario
        self.noise = noise
        self.rng = random.Random(seed)
        self.dt = 1.0 / scenario.get("control_hz", 50)
        self.steps = 0
        self.closed = False
        self.commands_seen = []
        # id -> [x, y, vx, vy]
        self.drones = {d["id"]: [float(d["x"]), float(d["y"]), 0.0, 0.0]
                       for d in sorted(scenario["drones"], key=lambda d: d["id"])}
        self.waypoints = {i: [] for i in self.drones}
        for w in scenario.get("mission", {}).get("waypoints", []):
            self.waypoints[w["drone"]].append(w)
        self.reached = {i: 0 for i in self.drones}
        self.queue = []
        self.outgoing = []
        self.incoming = []
        self.ended = False
        self.status = dict.fromkeys(self.drones, DRONE_ACTIVE)
        self.battery = dict.fromkeys(self.drones, 1.0)
        self.kinds = {d["id"]: scenario.get("drone_types", {}).get(d.get("type"), {})
                      for d in scenario["drones"]}
        self.injected = []         # (code, drone, duration), start with the next step
        self.running = []          # (end time, drone, code)
        self.ground_steps = 0      # calls of step_ground
        self.history = []          # observations per sense
        self.outcomes = []         # finalised, not yet read
        self.downlinks = []        # (sense number it arrives at, time sent, drone)
        self._sense()

    def _sense(self):
        n = lambda: self.rng.gauss(0.0, self.noise) if self.noise else 0.0
        ranges = self.ranges()
        self.obs = [Obs(i, ALL_FLAGS, x + n(), y + n(), vx, vy, 0.0, self.battery[i],
                        tuple(Neighbour(j, ox - x, oy - y, ovx - vx, ovy - vy, 0.0)
                              for j, (ox, oy, ovx, ovy) in self.drones.items() if j != i),
                        (), ranges.get(i, ()))
                    for i, (x, y, vx, vy) in self.drones.items()]
        if self.engine.sense:
            self.obs = self.engine.sense(self.steps, self.obs)
        status = dict(self.status)
        if "ground" in self.scenario:
            for i in self.drones:
                if status[i] != DRONE_ACTIVE:
                    continue
                fate = self._fate(LINK_DOWNLINK, i, -1)
                if fate:
                    self._outcome(self.time(), self.time(), LINK_DOWNLINK, -1, i, -1,
                                  *fate)
                    status[i] = None       # never reaches the station
                else:
                    self.downlinks.append((self.steps + self.engine.lag, self.time(), i))
            for due, sent, i in [d for d in self.downlinks if d[0] <= self.steps]:
                self.downlinks.remove((due, sent, i))
                self._outcome(sent, self.time(), LINK_DOWNLINK, -1, i, -1, OUT_DELIVERED)
        self.history.append((self.time(), self.obs, status))

    def _fate(self, link, from_id, to_id):
        """None if the message gets through, else (outcome, cause)."""
        if link != LINK_RADIO:
            drone = from_id if link == LINK_DOWNLINK else to_id
            if drone in self.engine.deaf:
                return OUT_OUT_OF_RANGE, 0
        if self.engine.radio:
            return self.engine.radio(link, from_id, to_id, self.steps)
        return None

    def _outcome(self, sent, done, link, msg_id, from_id, to_id, outcome, cause=0):
        self.outcomes.append(RadioOutcome(sent, done, link, msg_id, from_id, to_id,
                                          outcome, cause))

    def radio_outcomes(self):
        found, self.outcomes = self.outcomes, []
        return found

    def ranges(self):
        found = {}
        for i, kind in self.kinds.items():
            finder = kind.get("sensors", {}).get("range")
            if finder:
                far = finder.get("max_range", 20.0)
                found[i] = tuple(None if beam == 1 else far
                                 for beam in range(finder.get("beams", 4)))
        return found

    def inject(self, kind, drone_id, duration=0.0, strength=None, beam=0):
        code = FAULT_CODES.get(kind, kind)
        if code not in FAULT_CODES.values() or drone_id not in self.drones:
            raise EngineError(f"bad fault {kind!r} on drone {drone_id}", -1)
        self.injected.append((code, drone_id, duration))

    def _faults(self):
        """Start and end faults, at the start of a step."""
        now = self.time()
        for end, i, code in [f for f in self.running if f[0] <= now + 1e-9]:
            self.running.remove((end, i, code))
            self.queue.append(Event(now, EV_FAULT_END, i, -1, float(code)))
        for code, i, duration in self.injected:
            if self.status[i] != DRONE_ACTIVE:
                continue
            self.queue.append(Event(now, EV_FAULT, i, -1, float(code)))
            if duration > 0:
                self.running.append((now + duration, i, code))
            if code == FAULT_DRONE_FAILURE:
                self._lose(i, DRONE_CRASHED, LOST_FAILURE, now)
        self.injected = []

    def _lose(self, i, status, reason, now):
        self.status[i] = status
        self.drones[i][2:] = [0.0, 0.0]
        self.queue.append(Event(now, EV_DRONE_LOST, i, -1, float(reason)))

    def step_ground(self, commands):
        self.ground_steps += 1
        arrived = {}
        for i, c in dict(commands).items():
            fate = None
            if c.kind != CMD_NONE and i in self.drones:
                fate = self._fate(LINK_UPLINK, -1, i)
                self._outcome(self.time(), self.time(), LINK_UPLINK, -1, -1, i,
                              *(fate or (OUT_DELIVERED,)))
            if not fate:
                arrived[i] = c
        self.step(arrived)

    def ground_observations(self):
        if "ground" not in self.scenario:
            raise EngineError("no ground station", -1)
        found = []
        for i in self.drones:
            # The newest sense that is old enough and was made while the drone flew.
            for made, observations, status in reversed(
                    self.history[:max(0, len(self.history) - self.engine.lag)]):
                if i not in self.engine.deaf and status[i] == DRONE_ACTIVE:
                    obs = next(o for o in observations if o.drone_id == i)
                    age = self.time() - made
                    # The link carries the readings only.
                    found.append(GroundObs(Obs(i, obs.flags, obs.x, obs.y, obs.vx, obs.vy,
                                               obs.heading, obs.battery, age=age), age))
                    break
            else:
                found.append(GroundObs(Obs(i, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, age=-1.0),
                                       -1.0))
        return found

    def step(self, commands):
        if self.ended:
            raise EngineError("world is done", -1)
        commands = dict(commands)
        for i, c in commands.items():
            if i not in self.drones or c.kind not in (CMD_NONE, CMD_VELOCITY):
                raise EngineError(f"bad command for drone {i}", -1)
        self.commands_seen.append(commands)
        self._faults()
        for i, c in commands.items():
            if c.kind == CMD_VELOCITY and self.status[i] == DRONE_ACTIVE:
                share = self.engine.slow.get(i, 1.0)
                self.drones[i][2:] = [c.a * share, c.b * share]
        sent = self.time()
        resolved = []
        for msg_id, from_id, to_id in self.outgoing:
            if self.status[from_id] != DRONE_ACTIVE:
                self._outcome(sent, sent, LINK_RADIO, msg_id, from_id, to_id,
                              OUT_SENDER_GONE)
                continue
            for i in self.drones:
                if i == from_id or to_id not in (-1, i):
                    continue
                if to_id == -1 and self.status[i] != DRONE_ACTIVE:
                    continue
                fate = self._fate(LINK_RADIO, from_id, i)
                if fate:
                    self._outcome(sent, sent, LINK_RADIO, msg_id, from_id, i, *fate)
                else:
                    resolved.append((msg_id, from_id, i))
        self.outgoing = []
        self.steps += 1
        now = self.time()
        for a, b in self.engine.crash.get(self.steps, ()):
            if self.status[a] == self.status[b] == DRONE_ACTIVE:
                for i, other in sorted(((a, b), (b, a))):
                    self.queue.append(Event(now, EV_COLLISION, i, other, float(HIT_DRONE)))
                    self._lose(i, DRONE_CRASHED, LOST_CRASH, now)
        for i, d in self.drones.items():
            d[0] += d[2] * self.dt
            d[1] += d[3] * self.dt
            drain = self.kinds[i].get("battery", {}).get("hover_drain", 0.0)
            if drain and self.status[i] == DRONE_ACTIVE:
                self.battery[i] = max(0.0, self.battery[i] - drain * self.dt)
                if self.battery[i] == 0.0:
                    self._lose(i, DRONE_LANDED, LOST_BATTERY, now)
            if self.steps in self.engine.collide_at:
                self.queue.append(Event(now, EV_COLLISION, i, -1, 0.0))
            k = self.reached[i]
            if k < len(self.waypoints[i]):
                w = self.waypoints[i][k]
                if math.hypot(w["x"] - d[0], w["y"] - d[1]) <= w.get("radius", 1.0):
                    self.queue.append(Event(now, EV_GOAL_REACHED, i, -1, float(k)))
                    self.reached[i] += 1
        for msg_id, from_id, i in resolved:
            there = self.status[i] == DRONE_ACTIVE
            if there:
                self.incoming.append(Envelope(msg_id, from_id, i))
            self._outcome(sent, now, LINK_RADIO, msg_id, from_id, i,
                          OUT_DELIVERED if there else OUT_RECEIVER_GONE)
        mission = any(self.waypoints.values()) and all(
            self.reached[i] == len(w) for i, w in self.waypoints.items())
        reason = 0
        if now >= self.scenario["time_limit"] - 1e-9:
            reason = 1
        elif mission and self.scenario.get("end", {}).get("on_mission_done", True):
            reason = 2
        if reason:
            self.ended = True
            self.queue.append(Event(now, EV_END, -1, -1, float(reason)))
        self._sense()

    def send(self, messages):
        messages = list(messages)
        for msg_id, from_id, to_id in messages:
            if from_id not in self.drones or (to_id != -1 and to_id not in self.drones):
                raise EngineError(f"bad message {msg_id} to drone {to_id}", -1)
        self.outgoing += messages

    def received(self):
        found, self.incoming = self.incoming, []
        return found

    def observations(self):
        return list(self.obs)

    def truth(self):
        return [State(i, self.status[i], x, y, vx, vy, 0.0, 0.3, self.battery[i])
                for i, (x, y, vx, vy) in self.drones.items()]

    def events(self):
        found, self.queue = self.queue, []
        return found

    def time(self):
        return self.steps * self.dt

    def done(self):
        return self.ended

    def close(self):
        self.closed = True

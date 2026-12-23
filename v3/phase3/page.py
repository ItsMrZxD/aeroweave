"""Makes lab/dist/rulebook.html from results/exam.json and results/build.json. Every number
on the page comes from those files.

    python v3/phase3/page.py
"""

import html
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import rules  # noqa: E402
import search  # noqa: E402
import traffic  # noqa: E402

OUT = rules.ROOT / "lab" / "dist" / "rulebook.html"
SHIELD = rules.ROOT / "v3" / "phase4" / "results" / "summary.json"     # made by summary.py
CROWDING = HERE / "results" / "crowding.json"
EVERY = 10              # control steps between two pictures: 5 a second
PLACE = {"roundabout": "a roundabout round a tower", "corridor": "a corridor with side entries",
         "open": "an open crossing", "low": "a crossing under a low ceiling",
         "streets": "a crossing of two streets"}


class Watch:
    """Hook: where everyone is, in whole decimetres, and who is still flying."""

    def reset(self, info):
        self.frames, self.k = [], 0

    def before_step(self, t, world_view):
        pass

    def after_step(self, t, truth, events):
        if self.k % EVERY == 0:
            self.frames.append([v for s in truth for v in
                                (round(10 * s.x), round(10 * s.y), round(10 * s.z), s.status)])
        self.k += 1


def film(place, seed, level, book):
    watch = Watch()
    flight = traffic.fly(place, seed, level, rules.book_of(book), final=True, hooks=[watch])
    end = max([t for t in flight["times"] if t] or [0]) + 4         # nothing happens after that
    return {"fate": flight["fate"], "frames": watch.frames[:int(end * 5)]}


def films(exam, levels):
    """Per rule a flight where nobody crashes with the rulebook, but somebody does without
    this rule: the one with the most crashes, the first of them if several."""
    ours, out = exam["rulebook"], {}
    seeds = [(p, s) for p in traffic.LOCKED for s in traffic.EXAM_SEEDS[p]]
    whole = exam["arms"]["rulebook"]["failed_by_seed"]
    for name in exam["taking_out"]:
        less = exam["arms"][name]["failed_by_seed"]
        k = max(range(len(seeds)), key=lambda i: (less[i] if whole[i] == 0 else -1, -i))
        if whole[k] or not less[k]:
            continue
        place, seed = seeds[k]
        scenario, *_, = traffic.make_world(place, seed, levels[place])
        solid = [o["points"] if o["type"] == "polygon" else
                 [[o["x"], o["y"]], [o["x"] + o["w"], o["y"]], [o["x"] + o["w"], o["y"] + o["h"]],
                  [o["x"], o["y"] + o["h"]]] for o in scenario["obstacles"]]
        out[name] = {"place": PLACE[place], "seed": seed, "solid": solid,
                     "with": film(place, seed, levels[place], ours),
                     "without": film(place, seed, levels[place], exam["arms"][name]["book"])}
    return out


def hits(exam, levels):
    """What the crashed drones of the exam ran into, per arm and place: {"drone", "obstacle"}.
    Counted from the kept flights once, then read from results/exam_hits.json."""
    path = HERE / "results" / "exam_hits.json"
    if not path.exists():
        kept, out = search.Flights(1).done, {}
        for name, (book, options) in search.exam_arms(exam["rulebook"], exam["random_book"]).items():
            extra = "".join(f"|{k}={options[k]}" for k in sorted(options))
            out[name] = {}
            for place in traffic.LOCKED:
                count = {"drone": 0, "obstacle": 0, "other": 0, "pusher into a wall": 0}
                for seed in traffic.EXAM_SEEDS[place]:
                    f = kept[f"{place}|{seed}|{levels[place]}|{book}{extra}"]
                    for i, h in enumerate(f["hits"]):
                        if h:
                            what = h.split()[0]
                            count[what if what in count else "other"] += 1
                            count["pusher into a wall"] += what == "obstacle" and f["minds"][i] == "p"
                out[name][place] = count
        path.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8", newline="\n")
    return json.loads(path.read_text(encoding="utf-8"))


MARKS = {"a": "At least 40 % fewer failures than with no rules",
         "b": "Fewer failures than “everyone keeps right”",
         "c": "Fewer failures than the best random rulebook, found with as many flights",
         "d": "Trips at most 15 % longer than with no rules",
         "e": "Drones with pilots never seen before fail less too",
         "f": "Taking out any rule does not make it better",
         "g": "Better than no rules in each of the two places"}
ARMS = {"none": "No rules", "rulebook": "This rulebook", "random": "Best random rulebook",
        "keep right": "Everyone keeps right", "phase 0 rule": "Only “the higher one climbs”",
        "orca for all": "The same program (ORCA) in every drone"}


def percent(x):
    return f"{100 * x:.0f} %"


def proven(shield, rule_count):
    """The section "What is proven", from v3/phase4/results/summary.json. The word "proven"
    is written for a model only if the summary says its marks were met."""
    out = ["<h2>What is proven</h2>",
           "<p>There is also a shield that sits under any pilot. Its rule is: only enter space "
           "you have reserved and can stop in. It is not one of the rules above. The "
           f"{rule_count} rules above are tested, not proven.</p>"]
    say = out.append
    for model in (2, 3):
        m = shield[f"model{model}"]
        if not m["proven"]:
            say(f"<p class=rule>Shield on engine model {model}: tested only.</p>"
                "<p>The checks it has to pass are not all done.</p>")
            continue
        limits, flights = m["limits"], m["hostile"]
        position = int(100 * limits["position_m"]) / 100        # rounded down: not more
        say(f"<p class=rule>Shield on engine model {model}: the method is proven, the program is "
            "tested.</p>")
        say("<p>In the simulator, a drone with the shield touches no wall and no other shielded "
            "drone, as long as all of this is true:</p><ul>"
            f"<li>Its position reading is off by at most {position:.2f} m.</li>"
            + (f"<li>The wind is at most {limits['wind_m_s']:g} m/s.</li>" if model == 2 else
               f"<li>The wind is level and at most {limits['wind_m_s']:g} m/s, with no gusts.</li>")
            + (f"<li>Anything else that pushes it is at most {limits['push_m_s2']:g} m/s².</li>"
               if "push_m_s2" in limits else "<li>Nothing else pushes it.</li>")
            + "<li>Its motors are at full strength and nothing is broken.</li>"
            "<li>All drones have the shield and reserve space in one shared book.</li>"
            "<li>It is the drone the proof was written for, and it starts at rest with room "
            "to stop.</li>"
            + ("<li>It stays clear of the ground, roofs and ceiling. The claim is about level "
               "distance.</li>" if model == 3 else "") + "</ul>")
        say(f"<p>A program checks the numbers of the proof with exact fractions. Nobody outside this "
            f"project has reviewed the argument between them. {m['engine_ticks']:,} "
            f"engine steps agreed with it. In {flights['flights']:,} flights that tried to make "
            f"it crash, {flights['touched']:,} touched with the shield and "
            f"{flights['bare_touched']:,} without it. At 5.65 m/s it starts to brake at most "
            f"{m['first_braking_m']:.1f} m before a wall.</p>")
    four = shield.get("model4")
    if four:
        ways = four["ways"]
        watch, blind, bare = ways["watchman"], ways["no watchman"], ways["no shield"]
        say("<p class=rule>Shield on engine model 4: tested, not proven.</p>")
        say(f"<p>Model 4 has rotors, weight and air. Its {four['bodies']} drones are not the one "
            "the proof is about: within 2 s the shield’s picture of where one is can be wrong by "
            f"{four['nominal_place_worst_m']:.1f} m. The shield has a watchman that compares the "
            f"readings with that picture. It gave up in {watch['alarm_flights']:,} of "
            f"{watch['flights']:,} flights"
            + (f", half of those within {watch['median_first_alarm_s']:.2f} s"
               if watch["alarm_flights"] else "")
            + ". After giving up it tells the drone to stop and promises nothing. With the "
            f"watchman on, {watch['touched']:,} flights touched something. With it off, "
            f"{blind['touched']:,} of {blind['flights']:,} did. With no shield, "
            f"{bare['touched']:,} of {bare['flights']:,}.</p>")
    straight, right = shield["blocked"]["straight"], shield["blocked"]["keeping right"]
    if straight[1] and right[1]:
        say("<p>Safe is not the same as arriving. When shielded drones crossed a circle and flew "
            f"straight at their goals, {straight[0]} of {straight[1]} runs ended with drones "
            f"stuck for good. When they also kept right, {right[0]} of {right[1]} did.</p>")
    return out


def crowding(found):
    """The same places and seeds at every level of crowding, flown after the exam."""
    rows, exam = found["levels"], found["exam_level"]
    shares = [r["fewer"] for r in rows]
    out = [f"<p>How much they help depends on how crowded it is. The exam was flown at level {exam} of 0 to "
           f"{rows[-1]['level']}, set beforehand so that about a quarter of the drones fail without rules where the "
           f"rules were searched. From the loosest to the tightest level it is {percent(min(shares))} to "
           f"{percent(max(shares))} fewer. This was flown after the exam, because a reader asked.</p>",
           "<div class=wide><table><thead><tr><th>Level</th><th>Starts within</th><th>Failed without rules</th>"
           "<th>Failed with the rulebook</th><th>Fewer</th></tr></thead><tbody>"]
    for r in rows:
        side, height = list(r["starts"].values())[:2]
        out.append(f"<tr{' class=ours' if r['level'] == exam else ''}><td>{r['level']}</td><td>{side:g} m of the line, "
                   f"{height:g} m of one height</td><td>{r['failed']['none']:,} of {found['drones']:,}</td>"
                   f"<td>{r['failed']['rulebook']:,}</td><td>{percent(r['fewer'])}</td></tr>")
    return out + ["</tbody></table></div>"]


def make():
    exam = json.loads((HERE / "results" / "exam.json").read_text(encoding="utf-8"))
    build = json.loads((HERE / "results" / "build.json").read_text(encoding="utf-8"))
    levels, arms = search.levels(), exam["arms"]
    none, ours = arms["none"], arms["rulebook"]
    esc = html.escape
    against = exam["rulebook_against"]["none"]
    drones, flights = none["drones"], none["drones"] // traffic.DRONES
    parts = []
    say = parts.append
    say("<h1>A rulebook for shared sky</h1>")
    say("<p>What is the smallest set of rules that lets drones from different makers share a "
        "city’s air? This program flew "
        f"{build['flights']:,} simulated flights to find one, then took one exam in places and with "
        "pilots it had never used.</p>")
    low, high = against["reduction_interval"]
    more = against["reduction"] >= 0
    say(f"<p class=big>In the exam, {none['failed']:,} of {drones:,} drones crashed or never arrived "
        f"without rules, and {ours['failed']:,} with the rulebook: "
        f"{percent(abs(against['reduction']))} {'fewer' if more else 'more'} "
        f"(95 % interval {percent(low)} to {percent(high)}).</p>")
    if CROWDING.exists():
        parts += crowding(json.loads(CROWDING.read_text(encoding="utf-8")))
    hit = hits(exam, levels)

    def ran_into(arm, what):
        return sum(hit[arm][p][what] for p in traffic.LOCKED)

    say(f"<p>Crashes between two drones: {ran_into('none', 'drone'):,} drones without rules, "
        f"{ran_into('rulebook', 'drone'):,} with them. Of the {ours['failed']:,} that still fail, "
        f"{ran_into('rulebook', 'pusher into a wall'):,} are one kind of pilot: it pushes itself away from others "
        "and into a wall. No rule here is about walls.</p>")
    missed = [MARKS[m] for m, good in exam["marks"].items() if not good]
    say("<p>All seven pass marks, written down before the search, were met.</p>" if not missed else
        f"<p>{len(MARKS) - len(missed)} of 7 pass marks, written down before the search, were met. "
        "Missed: " + esc("; ".join(missed)) + ".</p>")

    book = rules.book_of(exam["rulebook"])
    say(f"<h2>The {len(book)} rules, in order</h2>" if len(book) > 1 else "<h2>The rule</h2>")
    say("<p>“Always” rules shape the plan. Of the others, the first that applies is followed. A drone "
        "with less than 2 m of room above or below goes the other way, or slows down.</p><ol>")
    for r in book:
        name = f"without {r.id}"
        say(f"<li><p class=rule>{esc(rules.sentence(r))}</p>")
        if name in exam["taking_out"]:
            c, arm = exam["taking_out"][name], arms[name]
            extra = arm["failed"] - ours["failed"]
            lo, hi = (-v * flights for v in reversed(c["fewer_per_seed_interval"]))
            cost = 100 * (ours["trip"] / arm["trip"] - 1)
            sure = "" if lo > 0 or hi < 0 else " This could be chance."
            say(f"<p>Without it {arm['failed']} drones fail instead of {ours['failed']}: "
                f"{abs(extra)} {'more' if extra >= 0 else 'fewer'} (95 % interval {lo:.0f} to {hi:.0f}).{sure} "
                f"Trips get {abs(cost):.1f} % {'longer' if cost > 0 else 'shorter'} with it.</p>")
            say(f"<p>Tested, not proven: {flights} flights in {PLACE['roundabout']} and {PLACE['corridor']}.</p>")
            say(f"<button type=button data-film=\"{esc(name)}\">Watch the crash that comes back without it"
                "</button><p class=nofilm hidden>In no flight of the exam did leaving out this rule alone "
                "bring back a crash.</p>")
        say("</li>")
    say("</ol>")
    say('''<section id="film" hidden aria-labelledby="filmTitle"><h2 id="filmTitle"></h2>
<div id="pair"><figure><figcaption>With all rules</figcaption><canvas id="with" aria-label="The flight with all rules, from above"></canvas></figure>
<figure><figcaption>Without this rule</figcaption><canvas id="without" aria-label="The same flight without this rule, from above"></canvas></figure></div>
<div class="row"><button type="button" id="play">Pause</button><input type="range" id="time" min="0" value="0" aria-label="Time"><output id="clock"></output></div>
<p>From above. The number is the height in metres. Red crosses crashed, and drones that arrive disappear.</p></section>''')

    say("<h2>Compared with</h2><div class=wide><table><thead><tr><th>In every drone</th><th>Failed</th>"
        "<th>Crashed</th><th>Trip time</th></tr></thead><tbody>")
    for a, title in ARMS.items():
        x = arms[a]
        say(f"<tr{' class=ours' if a == 'rulebook' else ''}><td>{title}</td><td>{x['failed']:,} of {x['drones']:,}</td>"
            f"<td>{x['crashed']:,}</td><td>{'' if x['trip'] is None else percent(x['trip'])}</td></tr>")
    say("</tbody></table></div><p>ORCA is not a rule but a program that everyone would have to share. It is "
        "here as a yardstick. Trip time is the median of drones that arrive both ways, no rules = 100 %.</p>"
        "<p>“Everyone keeps right” looks worse here than it may be: "
        f"{ran_into('keep right', 'obstacle'):,} of its {arms['keep right']['failed']:,} failures are drones that turned "
        "into a wall, and most of these pilots don’t see walls. In the roundabout, which has room, "
        f"{arms['keep right']['failed_by_place']['roundabout']} fail with it, {none['failed_by_place']['roundabout']} "
        f"without rules and {ours['failed_by_place']['roundabout']} with this rulebook.</p>")

    say("<h2>When some don’t follow the rules</h2><div class=wide><table><thead><tr><th>Drones that ignore every rule</th>"
        "<th>Failed without rules</th><th>Failed with the rulebook</th></tr></thead><tbody>")
    for share in (2, 4, 8):
        tail = "" if share == 2 else f", {share} of {traffic.DRONES} ignoring"
        a, b = arms["none" + tail], arms["rulebook" + tail]
        say(f"<tr><td>{share} of {traffic.DRONES}</td><td>{a['failed']:,} of {a['drones']:,}</td><td>{b['failed']:,}</td></tr>")
    say("</tbody></table></div>")

    say("<h2>The pass marks</h2><ul class=marks>")
    for m, good in exam["marks"].items():
        say(f"<li><b>{'Met' if good else 'Missed'}</b> {MARKS[m]}</li>")
    say("</ul>")
    used = ", ".join(PLACE[p] for p in traffic.DISCOVERY)
    if SHIELD.exists():
        parts += proven(json.loads(SHIELD.read_text(encoding="utf-8")), len(book))
    say("<h2>What this does not show</h2><ul>"
        "<li>It is a simulator. No real drone flew, and nothing here is a certificate.</li>"
        f"<li>The rules were found in {used}. Other places may need other rules.</li>"
        "<li>Every drone had to sense its neighbours’ position, height and speed within 25 m.</li>"
        "<li>The air a drone blows down is modelled too strong at a distance, and four of the bodies’ "
        "numbers are guesses by one common rule.</li>"
        "<li>Sending the higher one up and the lower one down is not a new idea: airliners do it too.</li></ul>")

    data = json.dumps(films(exam, levels), separators=(",", ":")).replace("</", "<\\/")
    page = (HERE / "page.html").read_text(encoding="utf-8")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(page.replace("<!--BODY-->", "\n".join(parts)).replace("/*FILMS*/null", data),
                   encoding="utf-8", newline="\n")
    print(f"{OUT}: {OUT.stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
    make()

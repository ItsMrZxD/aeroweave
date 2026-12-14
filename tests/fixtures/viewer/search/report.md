# Failure search: viewer-fixture

- Scenario: `tests/fixtures/viewer/scenario.json`
- Controller: `GoToWaypoint` from `examples/go_to_waypoint.py`
- Budget per method: 4 candidates, population 2, screen seeds [101], search seed 1
- Confirmation: up to 1 distinct failures drawn at random from each method; 4 fresh seeds per case, confirmed if the 95% interval of the failure rate starts at 0.25 or more
- Run time: 1 s with 1 worker(s)
- First generation: one Latin hypercube sample, the same for both methods

## Verdict

Repeatable failures found: 2 of 2 cases confirmed, within: wind_x 0 to 6, budget 4 per method, confirmation 4 fresh seeds per case, confirmed if the 95% interval of the failure rate starts at 0.25 or more.

## Confirmed failure rate per method

The share of each method's randomly drawn distinct failures that was confirmed.

| Method | Distinct failures | Drawn | Confirmed | Confirmed rate | 95% interval |
|---|---|---|---|---|---|
| ga | 2 | 1 | 1 | 100% | 21% to 100% |
| random | 2 | 1 | 1 | 100% | 21% to 100% |

The intervals overlap: no clear difference between GA and random.

## Genetic search against random search

| | GA | random |
|---|---|---|
| Evaluations | 4 | 4 |
| Invalid | 0 | 0 |
| Failing candidates | 4 | 4 |
| Distinct failures | 2 | 2 |
| Area under the distinct-failure curve | 7 | 7 |
| Cases sent to confirmation | 1 | 1 |
| Confirmed cases | 1 | 1 |

A distinct failure is a group of failing candidates with a gene distance below 0.15 and the same primary cause. A confirmation case is one method's randomly drawn distinct failure, re-run as its first candidate.

## Worst by badness (secondary)

The worst distinct failures on the screen runs, each shown as its worst candidate. Screen badness does not compare the methods: candidates have run on different numbers of seeds.

| # | Method | Evaluation | Badness | fail | incomplete | lost | gap | Seeds | First flagged factor | Confirmation case |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | ga | 0 | 1.67 | 1 | 0.333 | 0.333 | 0 | 1 | command_not_followed | - |
| 2 | ga | 1 | 1.67 | 1 | 0.333 | 0.333 | 0 | 1 | command_not_followed | 1 (confirmed) |

Weight check on these 2: rank correlation with the ranking under weights (1, 1, 1, 1) of (fail, incomplete, lost, gap).

- Weights (2, 1, 1, 1): not defined (fewer than 3 failures, or all tied)
- Weights (1, 1, 1, 2): not defined (fewer than 3 failures, or all tied)

The weight check could not be made in full.

## Confirmed cases

### Case 1 (ga, evaluation 1)

- Failure rate: 100% (4 of 4), 95% interval 51% to 100%
- First flagged factor: command_not_followed on the screen seeds; first failures on the confirm seeds: command_not_followed 4
- Badness 1.67, novelty 0.236
- Badness terms: fail 1, incomplete 0.333, lost 0.333, gap 0
- wind_x: 5.62
- Scenario: `found/viewer-fixture-1.json`
- Recorded failure: `runs/viewer-fixture-1__s1000`

### Case 2 (random, evaluation 1)

- Failure rate: 100% (4 of 4), 95% interval 51% to 100%
- First flagged factor: command_not_followed on the screen seeds; first failures on the confirm seeds: command_not_followed 4
- Badness 1.67, novelty 0.236
- Badness terms: fail 1, incomplete 0.333, lost 0.333, gap 0
- wind_x: 5.62
- Scenario: `found/viewer-fixture-2.json`
- Recorded failure: `runs/viewer-fixture-2__s1000`

## Not confirmed

None.

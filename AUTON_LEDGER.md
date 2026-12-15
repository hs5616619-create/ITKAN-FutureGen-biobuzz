# Auton ledger

What each auton is, and how it did on the robot. Newest results at the top.
Results are what we saw at practice. Add a line whenever a version is tested.

## Results

### Dec 15, 2026: the v6 batch (3-volley route)

Ranking from testing on the robot:

1. **HamzaSTv6c** is the best of the batch.
2. **HamzaSTv6** is second. It works, but it is slow.

HamzaSTv7 was made from v6c because of this result.

## What each auton is

All of these use the bang-bang flywheel and write a log.

### v6 batch: 3 volleys (start spot, second hive, second hive again)

Same route for all of them: intake on both pickup trips, turns in place, pauses at the pollen and the wait spot.

| Auton | Shooting |
|---|---|
| HamzaSTv6_proto | v6 shooting, but no intake, no turns in place, no pauses |
| HamzaSTv6 | one ball per stopper opening, with a pull-back before the stopper closes (test D) |
| HamzaSTv6a | v6 with no pull-back |
| HamzaSTv6b | v6 with less waiting between balls (150 ms closed, not 500 ms) |
| HamzaSTv6c | stopper opens once per volley and stays open; one push per ball, wait for speed between pushes |
| HamzaSTv6d | stopper opens once and all the balls are pushed through without stopping |

### v7

| Auton | What it is |
|---|---|
| HamzaSTv7 | HamzaSTv6c with a shorter ending: 2 paths to park after the third volley, not 4 |

### Earlier versions

| Auton | What it is |
|---|---|
| HamzaSTv2a | HamzaST route, HamzaST's own shooting (setVelocity), written as a simple list |
| HamzaSTv2b | HamzaST route, gentle-push shooting (test A) |
| HamzaSTv2c | HamzaST route, test D shooting |
| HamzaSTv3 | StaticAuto2 route (2 volleys from the same spot), test D shooting |
| HamzaSTv3a | v3, but turns in place before driving to the pollen |
| HamzaSTv4 | 2-volley route with the second volley at the second hive; turns while driving |
| HamzaSTv5 | v4, but turns in place |
| HamzaSTv5a | v5 with no pull-back |

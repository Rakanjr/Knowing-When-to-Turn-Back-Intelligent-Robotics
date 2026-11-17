# Control, odometry and battery validation

Date: 15 November 2026. Owner: Yuhao Huang.

## Scope and reproduction

Seven new offline checks use Jidnyesh's Controller and Odometry implementations
at commit aab189426f1afe9ff646c467d71653027f2aef60 with the existing battery.
The shared snapshot loader reads the reviewed source from fetched Git history.
The tests use synthetic scans and ideal wheel-angle increments (wheel speed
times elapsed time), not Webots physics or measured encoder motion. They do
not test slip, localisation, obstacle navigation success or full-loop stopping.

From the repository root:

```powershell
git fetch origin
& "$env:USERPROFILE\venvs\robotics\Scripts\python.exe" -B -m unittest robot.battery.test_battery robot.battery.test_particle_battery robot.battery.test_navigation_battery robot.battery.test_control_battery -v
```

Observed result: all 33 tests passed (26 previous checks + 7 new checks).
Git history is required; source ZIPs alone cannot reproduce snapshot tests.
After integration, replace pinned snapshots with production imports and rerun.

## New evidence

| Case | Observed/expected result |
|---|---|
| Straight command for 10 s | Ideal distance 1.5 m; charge falls from 100 to 99.15 |
| Reverse encoder motion, 1 m over 10 s | Signed odometry is -1 m; abs(forward) gives final charge 99.4 |
| Target behind, 2 s turn | Zero centre translation; nonzero rotation; final charge 99.98 |
| Close obstacle, 2 s avoidance turn | Zero centre translation; nonzero rotation; final charge 99.98 |
| Slow approach, one command held for 1 s | Ideal distance 0.1 m; charge use 0.06, above cruise-time prediction 0.05667 |
| No route, clear scan, 1 s | Battery enters RETURN, controller still drives forward; final charge 99.915 |
| Pose 0.2 m from charger | Battery declares DOCKED; controller alone would still command motion |

The slow-approach check holds one command for an ideal one-second interval; it
is not a closed-loop trajectory. Rotation consumes time charge only in the
current centre-distance model. There is no separate wheel-work/turn-energy term.

## Integration issues for the owners

### Missing route (Rakan and Jidnyesh; explorer integration owner)

An infinite route length makes Battery.update() enter RETURN, but an empty
path causes Controller.update() to wander forward when the scan is clear.
The passing test deliberately records this current hazard; it is not approval
of the recovery policy and does not prove a safe return.

Proposed discussion: when RETURN has no valid path, use an explicit recovery
policy such as stopping translation and requesting replanning, with a bounded
timeout/outcome. Agree this at the main-loop/planner/control boundary, because
the current controller receives no battery state. Empty exploration paths and
missing return paths must not automatically share a wandering policy. Once
agreed, replace the current-behaviour assertion with the desired recovery check.
Yuhao has not changed teammate files or the shared loop.

### Terminal-state stop

Battery docking radius is 0.25 m; the controller goal threshold is 0.15 m.
At 0.2 m, the main loop must override wheel commands when Battery reports
DOCKED (and likewise DEAD). The current explorer source has that override.
The new test verifies the boundary conditions, not execution of explorer.py;
verify actual physical stopping in the integrated Webots run.

### Return-energy estimate

Slowing and turning add elapsed time. Therefore route length divided by cruise
speed can underestimate actual return time. Collect predicted and actual return
charge use on practice worlds before choosing reserve parameters. These fixture
values are not parameter-tuning evidence.

## Progress boundary

No production runtime code, teammate files or shared settings changed. No new
Webots run was performed. Full-loop integration remains scheduled for 16-17
November and practice-world tuning with Kangbo for 18 November. AI assistance
was used to prepare, execute and document the checks.

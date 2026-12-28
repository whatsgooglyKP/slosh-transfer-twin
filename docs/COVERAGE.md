# Propellant-transfer stage coverage

Independent educational simulations. Not flight-qualified. Not SpaceX or NASA data or endorsement.

SpaceX-specific public statements are labeled separately from general NASA cryogenic fluid management. Representative assumptions are marked [REP].

| Stage | Simulation | Engine | Sources | Notes |
| --- | --- | --- | --- | --- |
| 1 Launch / campaign context | `stage-01-campaign` | Lumped bookkeeping | NASA OIG IG-26-004; NIST TN 2126-upd1 | Tanker load and heat leak are [REP]. More-than-10 tankers is from the OIG report. |
| 2 Depot storage and boil-off | `stage-02-boiloff` | Lumped energy balance | Simonini et al. 2024; NIST TN 2126-upd1 | 100-350 kPa band is from the cited depot-study discussion. Heat leak is [REP]. Starship boil-off rate is not public. |
| 3 Rendezvous and approach | `stage-03-rendezvous` | Clohessy-Wiltshire plus a slosh proxy | CW relative motion; Ars Technica 29 Apr 2024 | Orbit altitude 400 km is [REP]. Not the docked pendulum model. |
| 4 Docking | `stage-04-docking` | Contact envelope plus representative spring-damper | IDSS IDD Rev G Table 3.3.1.1-2 | IDSS is a stand-in. Starship docking limits are not public. |
| 5 Fluid coupling | `stage-05-coupling` | Misalignment / leak proxy | NASA cryocoupler note, 26 Jun 2026; ISCPT briefing | Leak curve is [REP]. |
| 6a Settling | `stage-06a-settling` | Dodge pendulum frequency and Bond number | Dodge 2000; NASA NTRS 20160008014; NIST LOX | Representative tank, not Starship geometry. |
| 6b Unsettled PMD | `stage-06b-pmd` | Screen bubble-point proxy | NASA ISCPT sequences | Bubble point is [REP]. |
| 7 Mass gauging | `stage-07-gauging` | Seeded noisy gauge | NASA ISCPT; RFMG IM-1 as context only | Not an RFMG implementation. |
| 8 Pressurization | `stage-08-pressure` | Donor/receiver pressure difference | Ars Technica 29 Apr 2024; Simonini 2024 | Playable delta-P band is [REP]. |
| 9 Line chilldown | `stage-09-chill-line` | Lumped wall cooling | ISCPT; Kutter NASA/TM-2006-214411 | UA and wall temperature are [REP]. |
| 10 Receiver chilldown | `stage-10-chv` | Charge-hold-vent sketch | NASA TM-104458; NIST TN 2126-upd1 | 440 R start is from the cited ground test. Wall mass is [REP]. |
| 11 Transfer and flow | `stage-11-transfer` | Docked C++ pendulum twin | Dodge 2000; representative stack | Same core as the validation tests, compiled to WASM for the game. |
| 12 Receiver venting | `stage-12-receiver` | Lumped pressure / fill | ISCPT; Chung et al. NVF discussion | Pressure gain is [REP]. |
| 13 Stop transfer | `stage-13-stop` | Fill target and ullage margin | ISCPT; RRM3 NTRS 20190027535 | Liquid-lock discussion is qualitative. |
| 14 Purge and disconnect | `stage-14-purge` | Line blowdown | ISCPT | Blowdown rate is [REP]. |
| 15 Undock and separation | `stage-15-separation` | Docked C++ pendulum twin | Representative stack | Separation is modeled as a lateral impulse on the twin. |
| 16 Faults and aborts | `stage-16-fault` | Pressure-rise abort drill | ISCPT hazard list | Abort clock is a game rule. |

## Full-mission campaign

Stages unlock in order after the previous stage meets its tolerances. That chain is the campaign. A single coupled time-domain run through every thermal and docking phase is not implemented.

## Gaps

- Basilisk cross-check was not run.
- SPHERES-Slosh and TechPort curves were not digitized.
- No public Starship tank geometry, boil-off rate, settling acceleration, or docking loads are used.
- Process stages other than 11 and 15 are lumped models, not CFD.
- Mass-flow momentum terms are neglected in the transfer twin.

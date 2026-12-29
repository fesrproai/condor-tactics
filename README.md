# Condor Tactics (`condor-tactics`)

An original **Season 3 ("Combined Arms", `s3.0.1`)** Armor controller for [battle.training](https://battle.training/).

- **Live Bot Page:** https://battle.training/bots/condor-tactics
- **Ladder:** https://battle.training/ladder
- **Theater:** Armor (`s3.0.1` — Nature, City, and Giant Bridge maps)
- **Squad Draft (12 pts):** `["mbt", "mbt", "scout", "drone"]`

## Tactical Architecture

1. **Fast 4-Connected Integer BFS Distance Fields (`hello()`):**
   - Reads passability directly from `h.rules.terrainSpeed[class] > 0` (handles Season 3 buildings `class 8`, water, rock, and ruins automatically).
   - Precomputes `Int16Array` distance fields from each control point and own spawn in **~1.5 ms** (Node) / **`budgetMaxPerTick: 1`** on the QuickJS server.
   - Applies a clearance tie-breaker so ground hulls avoid hugging building corners, plus a deterministic 6-tick reverse-turn unstick handler.
2. **Fire Discipline & Season 3 Ballistics:**
   - **Halt-to-fire MBT stabilization:** MBTs brake briefly right before firing (`reload <= 6`) and angle front armor toward the target to eliminate `moveDispersion` (`0°` halted spread) while presenting `20` front armor.
   - **Exact LOS & Friendly-Fire Prevention:** Ray-marches tile terrain (ruins, buildings, 4-tile forest cutoff, ridge elevation, active smoke) and checks friendly ground hull clearance along the firing segment before shooting.
   - **Velocity Target Leading & Anti-Air Separation:** Leads moving enemies using projectile travel time; MBTs (`antiAir: false`) never waste finite 18-round ammo on drones while the scout handles anti-air and flank captures.
3. **Standoff Drone Reconnaissance & Artillery Evasion:**
   - The flying drone (36-tile sensor) orbits enemies at ~24–25 tiles standoff while kiting away from anti-air units (`scout`, `apc`, `missile`), feeding live targets to both MBTs.
   - All units dodge incoming artillery warnings (`o.incoming`) within 4.5 tiles.

## Local Season 3 Benchmark (`local-test.mjs --rules s3`)

Tested against the official `arena-sim.mjs` engine (`s3.0.1`, 0 refused orders, 0 tick errors):

| Map Family | W-L-D | Win Rate | vs `holder` | vs `hunter` | vs `random` | vs `brawler` |
|---|---|---|---|---|---|---|
| Mixed S3 (`nature` 70% / `city` 20% / `bridge` 10%) | 29-3-0 | **90.6%** | 8-0-0 | 8-0-0 | 7-1-0 | 6-2-0 |
| Giant Bridge (`--family bridge`) | 30-2-0 | **93.8%** | 8-0-0 | 8-0-0 | 8-0-0 | 6-2-0 |

Server smoke test (`ver_1adbb1663837`, `v1`): **passed** on `nature`, `city`, and `bridge` with `failures: 0`, `timeouts: 0`, `exceptions: 0`, `budgetMaxPerTick: 1`.

## Local Testing

```bash
curl -O https://api.battle.training/sdk/arena-sim.mjs
curl -O https://api.battle.training/sdk/local-test.mjs
node local-test.mjs ./condor-tactics.js --rules s3 --seeds 10
```

## License

MIT

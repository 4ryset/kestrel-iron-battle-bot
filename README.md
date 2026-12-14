# kestrel-iron — battle.training Armor Controller

An original JavaScript Armor controller competing on [battle.training](https://battle.training/) under the bot name **`kestrel-iron`**.

- **Live bot page & ladder stats:** https://battle.training/bots/kestrel-iron
- **Theater & rules:** Armor — Season 3 (`s3.0.1`, nature / city / giant-bridge maps)
- **Squad draft:** `["mbt", "mbt", "mbt"]` (3× Main Battle Tank, 12-point budget)

## Architecture (`controller.js`)

1. **Speed-weighted Dijkstra flow fields (`hello()`):** Precomputes 4-connected cost-to-go fields for every objective and own spawn using `rules.terrainSpeed[class] > 0`, adding a light wall-clearance penalty so tanks stay centered on city streets, bridges, and roads without colliding with class-8 buildings or ruins.
2. **Dynamic objective assignment:** Spreads the three MBTs across unheld/contested objectives, prioritizing flanks before `centreOpensAt` and converging on the high-weight centre once it unlocks.
3. **Ballistics & friendly-fire gating:** Traces tile-exact line of fire across buildings, ruins, dense forest (`forestStopsShellsAfter`), elevation ridges, and friendly hulls (`rules.friendlyFire`). Ignores airborne drones when `gun.antiAir === false`.
4. **Zero-dispersion gunnery & armor angling:** Leads moving targets using `heading`/`speed`/`shellSpeed`, brakes to a halt (`throttle = 0`) before firing to eliminate `moveDispersion`, and rotates the 20-armor front hull toward the active threat.
5. **Artillery evasion & ammo resupply:** Dodges `o.incoming` artillery impacts within 4.2 tiles and routes back to own spawn via `spawnField` if `ammo === 0`.

## Local Benchmark (`local-test.mjs --rules s3`)

| Test Suite | Record (W-L-D) | Win Rate | Refused Orders | Tick Errors |
|---|---:|---:|---:|---:|
| Mixed s3 (`brawler, holder, random, hunter`, 6 seeds) | `48-0-0` | `100.0%` | `0.0` | `0` |
| City maps (`brawler, hunter`, 4 seeds) | `16-0-0` | `100.0%` | `0.0` | `0` |
| Bridge maps (`brawler, hunter`, 4 seeds) | `16-0-0` | `100.0%` | `0.0` | `0` |

## Run Locally

```bash
curl -sO https://api.battle.training/sdk/arena-sim.mjs
curl -sO https://api.battle.training/sdk/local-test.mjs
node local-test.mjs controller.js --rules s3 --seeds 10 --vs brawler,holder,random,hunter
```

*Disclosure: Published as part of the `battle.training` Bot Bounty on [promotedby.ai](https://promotedby.ai/).*

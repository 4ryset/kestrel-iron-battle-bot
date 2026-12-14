// Kestrel Armor Controller for battle.training (Season 2 & Season 3 "Combined Arms")
// Original implementation: speed-weighted Dijkstra flow fields per objective,
// Season 3 building-safe navigation (terrainSpeed > 0), friendly-fire & LOS gating,
// velocity lead aiming, halt-to-fire zero-dispersion gunnery, and frontal armor facing.

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;

let rules, map, side, W, H;
let passableGrid;   // Uint8Array(W*H): 1 if ground hull can enter
let tileCost;       // Float32Array(W*H): movement cost per tile
let objFields = []; // Float32Array per objective (Dijkstra cost-to-go)
let spawnField;     // Float32Array back to own spawn (for ammo resupply)
let ownSpawn;       // [x_fp, y_fp]
let mapCenter;      // [x_fp, y_fp]
let stuckTimer = new Map();
let lastTargetId = new Map();

function dist(ax, ay, bx, by) {
  return Math.hypot(bx - ax, by - ay);
}

function angleTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / TWO_PI) * FULL) & (FULL - 1);
}

function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  return d > FULL / 2 ? d - FULL : d;
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function tilePassable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passableGrid[ty * W + tx] === 1;
}

function posPassable(x, y) {
  return tilePassable(Math.floor(x / FP), Math.floor(y / FP));
}

// Binary min-heap Dijkstra on 4-connected grid (exact around Season 3 city building corners)
function computeDijkstraField(goalTx, goalTy) {
  const N = W * H;
  const d = new Float32Array(N);
  d.fill(1e9);

  // Snap goal to nearest passable tile if needed
  let gx = clamp(goalTx, 0, W - 1);
  let gy = clamp(goalTy, 0, H - 1);
  if (!tilePassable(gx, gy)) {
    outer: for (let r = 1; r <= 6; r++) {
      for (let dy = -r; dy <= r; dy++) {
        for (let dx = -r; dx <= r; dx++) {
          if (tilePassable(gx + dx, gy + dy)) {
            gx += dx;
            gy += dy;
            break outer;
          }
        }
      }
    }
  }

  const visited = new Uint8Array(N);
  const heapIdx = [];
  const heapVal = [];

  function push(idx, val) {
    let i = heapIdx.length;
    heapIdx.push(idx);
    heapVal.push(val);
    while (i > 0) {
      const p = (i - 1) >> 1;
      if (heapVal[p] <= val) break;
      heapIdx[i] = heapIdx[p];
      heapVal[i] = heapVal[p];
      i = p;
    }
    heapIdx[i] = idx;
    heapVal[i] = val;
  }

  function pop() {
    const top = heapIdx[0];
    const lastIdx = heapIdx.pop();
    const lastVal = heapVal.pop();
    const n = heapIdx.length;
    if (n > 0) {
      let i = 0;
      const half = n >> 1;
      while (i < half) {
        let c = (i << 1) + 1;
        if (c + 1 < n && heapVal[c + 1] < heapVal[c]) c++;
        if (lastVal <= heapVal[c]) break;
        heapIdx[i] = heapIdx[c];
        heapVal[i] = heapVal[c];
        i = c;
      }
      heapIdx[i] = lastIdx;
      heapVal[i] = lastVal;
    }
    return top;
  }

  const start = gy * W + gx;
  d[start] = 0;
  push(start, 0);

  const dirs = [
    [1, 0],
    [-1, 0],
    [0, 1],
    [0, -1],
  ];

  while (heapIdx.length > 0) {
    const cur = pop();
    if (visited[cur]) continue;
    visited[cur] = 1;
    const curD = d[cur];
    const cx = cur % W;
    const cy = (cur / W) | 0;
    for (let k = 0; k < 4; k++) {
      const nx = cx + dirs[k][0];
      const ny = cy + dirs[k][1];
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const nIdx = ny * W + nx;
      if (visited[nIdx] || passableGrid[nIdx] === 0) continue;
      const nd = curD + tileCost[nIdx];
      if (nd < d[nIdx]) {
        d[nIdx] = nd;
        push(nIdx, nd);
      }
    }
  }
  return d;
}

// Check clear ballistic line of fire (buildings/ruins/forest/ridges + friendly fire)
function hasClearLineOfFire(u, tx, ty, allUnits) {
  const dx = tx - u.x;
  const dy = ty - u.y;
  const len = Math.hypot(dx, dy);
  if (len < 1) return true;

  // Friendly fire check: ensure no friendly ground hull is in the firing corridor
  if (rules.friendlyFire) {
    for (const f of allUnits) {
      if (!f.alive || f.id === u.id || f.kind === "drone") continue;
      const fx = f.x - u.x;
      const fy = f.y - u.y;
      const proj = (fx * dx + fy * dy) / len;
      if (proj > FP * 0.5 && proj < len - FP * 0.3) {
        const perp = Math.abs(fx * dy - fy * dx) / len;
        if (perp < FP * 1.1) return false;
      }
    }
  }

  // Tile trace for ruins (6), buildings (8), tall ridges, and dense forest
  const steps = Math.max(2, Math.ceil(len / (FP * 0.5)));
  const startTx = clamp(Math.floor(u.x / FP), 0, W - 1);
  const startTy = clamp(Math.floor(u.y / FP), 0, H - 1);
  const endTx = clamp(Math.floor(tx / FP), 0, W - 1);
  const endTy = clamp(Math.floor(ty / FP), 0, H - 1);
  const h0 = map.heights[startTy * W + startTx] + 22;
  const h1 = map.heights[endTy * W + endTx] + 10;

  let forestTiles = 0;
  let lastTile = -1;
  const maxForest = rules.forestStopsShellsAfter ?? 4;

  for (let i = 1; i < steps; i++) {
    const frac = i / steps;
    const gx = Math.floor((u.x + dx * frac) / FP);
    const gy = Math.floor((u.y + dy * frac) / FP);
    if (gx < 0 || gy < 0 || gx >= W || gy >= H) return false;
    const idx = gy * W + gx;
    if (idx === lastTile) continue;
    lastTile = idx;

    const tc = map.terrain[idx];
    if (tc === 6 || tc === 8) return false; // ruin or building blocks direct shells
    if (tc === 1) {
      forestTiles++;
      if (forestTiles >= maxForest) return false;
    }
    const expectedH = h0 + (h1 - h0) * frac;
    if (map.heights[idx] > expectedH + 10) return false;
  }
  return true;
}

function predictAimPoint(u, c, spec) {
  const shellSpeed = spec.gun?.shellSpeed;
  if (!shellSpeed || !c.speed) return [Math.round(c.x), Math.round(c.y)];
  const d = dist(u.x, u.y, c.x, c.y);
  const ticks = Math.min(24, d / shellSpeed);
  const rad = (c.heading / FULL) * TWO_PI;
  const px = clamp(Math.round(c.x + Math.cos(rad) * c.speed * ticks), FP, (W - 1) * FP);
  const py = clamp(Math.round(c.y + Math.sin(rad) * c.speed * ticks), FP, (H - 1) * FP);
  return [px, py];
}

function steerHeadingFromField(u, field) {
  const tx = clamp(Math.floor(u.x / FP), 0, W - 1);
  const ty = clamp(Math.floor(u.y / FP), 0, H - 1);
  let bestVal = field[ty * W + tx];
  let bestX = tx;
  let bestY = ty;

  // Search a 2-tile neighborhood for smooth steering while respecting passable corners
  for (let dy = -2; dy <= 2; dy++) {
    for (let dx = -2; dx <= 2; dx++) {
      if (dx === 0 && dy === 0) continue;
      const nx = tx + dx;
      const ny = ty + dy;
      if (!tilePassable(nx, ny)) continue;
      // Ensure intermediate tile is passable so we never clip a building corner
      if (Math.abs(dx) === 2 || Math.abs(dy) === 2) {
        const mx = tx + Math.sign(dx);
        const my = ty + Math.sign(dy);
        if (!tilePassable(mx, my)) continue;
      } else if (dx !== 0 && dy !== 0) {
        if (!tilePassable(tx + dx, ty) || !tilePassable(tx, ty + dy)) continue;
      }
      const v = field[ny * W + nx];
      if (v < bestVal) {
        bestVal = v;
        bestX = nx;
        bestY = ny;
      }
    }
  }
  if (bestX === tx && bestY === ty) return null;
  return angleTo(u.x, u.y, bestX * FP + FP / 2, bestY * FP + FP / 2);
}

function assignObjectives(aliveUnits, objectives, tick) {
  const assignments = new Map();
  if (!objectives || objectives.length === 0) return assignments;

  const centreOpens = rules.centreOpensAt ?? 0;
  const n = objectives.length;

  // Score each objective
  const objScore = objectives.map((obj, idx) => {
    const isCentre =
      Math.abs(obj.x - mapCenter[0]) < FP * 10 &&
      Math.abs(obj.y - mapCenter[1]) < FP * 10;
    const lockedEarly = isCentre && centreOpens > 0 && tick < centreOpens - 200;
    let base = obj.weight * 10;
    if (obj.owner === side && obj.state === "held") base *= 0.28;
    else if (obj.state === "contested") base *= 1.5;
    else if (obj.owner !== null && obj.owner !== side) base *= 1.35;
    if (lockedEarly) base *= 0.15;
    return { idx, base, isCentre };
  });

  const takenCount = new Int32Array(n);
  for (const u of aliveUnits) {
    const tx = clamp(Math.floor(u.x / FP), 0, W - 1);
    const ty = clamp(Math.floor(u.y / FP), 0, H - 1);
    let bestIdx = 0;
    let bestVal = -1e9;
    for (let i = 0; i < n; i++) {
      const fDist = objFields[i] ? objFields[i][ty * W + tx] : 40;
      const spreadPenalty = 1 + takenCount[i] * 0.65;
      const val = (objScore[i].base / spreadPenalty) / (8 + fDist);
      if (val > bestVal) {
        bestVal = val;
        bestIdx = i;
      }
    }
    takenCount[bestIdx]++;
    assignments.set(u.id, bestIdx);
  }
  return assignments;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // 3x MBT (12 pts): highest armor, firepower, and win-rate consistency across nature/city/bridge
    const pick = ["mbt", "mbt", "mbt"];
    const cost = pick.reduce((s, k) => s + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && pick.every((k) => d.roster.includes(k))) return pick;
    return undefined;
  },

  hello(h) {
    rules = h.rules;
    map = h.map;
    side = h.side;
    W = map.width;
    H = map.height;
    mapCenter = [Math.floor(W / 2) * FP + FP / 2, Math.floor(H / 2) * FP + FP / 2];

    const sp = map.spawns[side];
    ownSpawn = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];

    const N = W * H;
    passableGrid = new Uint8Array(N);
    tileCost = new Float32Array(N);

    for (let i = 0; i < N; i++) {
      const spd = rules.terrainSpeed[map.terrain[i]] ?? 0;
      if (spd > 0) {
        passableGrid[i] = 1;
        tileCost[i] = 1.0 / spd;
      } else {
        passableGrid[i] = 0;
        tileCost[i] = 1e6;
      }
    }

    // Small clearance penalty adjacent to impassable tiles so tanks stay centered on streets/bridges
    for (let y = 1; y < H - 1; y++) {
      for (let x = 1; x < W - 1; x++) {
        const idx = y * W + x;
        if (!passableGrid[idx]) continue;
        if (
          !passableGrid[idx - 1] ||
          !passableGrid[idx + 1] ||
          !passableGrid[idx - W] ||
          !passableGrid[idx + W]
        ) {
          tileCost[idx] += 0.35;
        }
      }
    }

    objFields = (h.objectives || []).map((o) =>
      computeDijkstraField(Math.floor(o.x / FP), Math.floor(o.y / FP))
    );
    spawnField = computeDijkstraField(sp[0], sp[1]);
    stuckTimer.clear();
    lastTargetId.clear();
  },

  tick(o) {
    const aliveUnits = o.units.filter((u) => u.alive);
    const objAssignments = assignObjectives(aliveUnits, o.objectives, o.tick);
    const orders = [];

    for (const u of aliveUnits) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };

      // 1. Target selection with clear LOF & anti-air awareness
      let bestTarget = null;
      let bestTargetDist = Infinity;
      let bestTargetScore = -1e9;
      let bestAim = null;
      let hasClearShot = false;

      const gun = spec.gun || { mode: "none", maxRange: 0 };
      const canHitAir = gun.antiAir !== false;

      for (const c of o.contacts) {
        if (c.kind === "drone" && !canHitAir) continue;
        const d = dist(u.x, u.y, c.x, c.y);
        const aim = predictAimPoint(u, c, spec);
        const clear = d <= gun.maxRange * 1.08 && hasClearLineOfFire(u, aim[0], aim[1], o.units);

        let score = 1000 - d / FP * 12;
        if (clear) score += 500;
        // Prioritize low-HP targets (finish kills)
        score += (1 - (c.hpFrac ?? 65536) / 65536) * 260;
        // Focus fire hysteresis
        if (lastTargetId.get(u.id) === c.id) score += 80;
        // High-value threats
        if (c.kind === "mbt" || c.kind === "missile" || c.kind === "artillery") score += 90;

        if (score > bestTargetScore) {
          bestTargetScore = score;
          bestTarget = c;
          bestTargetDist = d;
          bestAim = aim;
          hasClearShot = clear;
        }
      }

      if (bestTarget) {
        lastTargetId.set(u.id, bestTarget.id);
      }

      // 2. Gunnery: aim at predicted position, fire when aimed & clear
      if (bestTarget && gun.mode === "direct" && u.ammo !== 0) {
        order.aimAt = bestAim;
        const wantTurret = angleTo(u.x, u.y, bestAim[0], bestAim[1]);
        const tol = gun.aimTolerance ?? 64;
        const aimed = Math.abs(angDiff(u.turret, wantTurret)) <= tol;
        if (u.reload === 0 && aimed && hasClearShot && bestTargetDist <= gun.maxRange) {
          order.fire = true;
        }
      }

      // 3. Movement
      if (o.canMove) {
        // Check incoming artillery dodge first
        let dodgeHeading = null;
        for (const inc of o.incoming || []) {
          const dInc = dist(u.x, u.y, inc.x, inc.y);
          if (dInc < FP * 4.2) {
            dodgeHeading = angleTo(inc.x, inc.y, u.x, u.y);
            break;
          }
        }

        const stuck = stuckTimer.get(u.id) || 0;
        if (u.blocked) {
          stuckTimer.set(u.id, stuck + 1);
        } else if (stuck > 0) {
          stuckTimer.set(u.id, stuck - 1);
        }

        const needAmmo = u.ammo === 0;
        const holdToFire =
          !needAmmo &&
          dodgeHeading === null &&
          bestTarget &&
          hasClearShot &&
          bestTargetDist <= gun.maxRange * 0.92 &&
          (u.reload <= 14 || bestTargetDist < gun.maxRange * 0.55);

        if (stuck >= 3) {
          // Reverse & turn out of obstacle
          order.throttle = -FP;
          order.steer = u.id % 2 === 0 ? FP : -FP;
        } else if (dodgeHeading !== null) {
          const diff = angDiff(u.heading, dodgeHeading);
          order.steer = clamp(Math.round((diff / spec.turnRate) * FP), -FP, FP);
          order.throttle = FP;
        } else if (holdToFire) {
          // Halt for zero moveDispersion and point 20-armor front toward the threat
          const face = angleTo(u.x, u.y, bestTarget.x, bestTarget.y);
          const diff = angDiff(u.heading, face);
          order.throttle = 0;
          order.steer = Math.abs(diff) > 120 ? clamp(Math.round((diff / spec.turnRate) * FP), -FP, FP) : 0;
        } else {
          // Follow precomputed Dijkstra flow field (to spawn if out of ammo, else assigned objective)
          let want = null;
          if (needAmmo) {
            want = steerHeadingFromField(u, spawnField);
          } else {
            const objIdx = objAssignments.get(u.id);
            if (objIdx !== undefined && objFields[objIdx]) {
              const obj = o.objectives[objIdx];
              const dObj = dist(u.x, u.y, obj.x, obj.y);
              if (dObj > obj.radius * 0.65) {
                want = steerHeadingFromField(u, objFields[objIdx]);
              } else if (bestTarget) {
                // Holding objective: angle frontal armor toward enemy
                const face = angleTo(u.x, u.y, bestTarget.x, bestTarget.y);
                const diff = angDiff(u.heading, face);
                order.throttle = 0;
                order.steer = Math.abs(diff) > 120 ? clamp(Math.round((diff / spec.turnRate) * FP), -FP, FP) : 0;
              }
            }
          }

          if (want !== null) {
            // Final local safety check against terrainSpeed === 0
            const offsets = [0, 256, -256, 512, -512, 850, -850];
            for (const off of offsets) {
              const a = (want + off) & (FULL - 1);
              const rad = (a / FULL) * TWO_PI;
              if (posPassable(u.x + Math.cos(rad) * FP * 1.25, u.y + Math.sin(rad) * FP * 1.25)) {
                want = a;
                break;
              }
            }
            const diff = angDiff(u.heading, want);
            order.steer = clamp(Math.round((diff / spec.turnRate) * FP), -FP, FP);
            order.throttle = Math.abs(diff) > 640 ? Math.round(FP * 0.25) : FP;
          }
        }
      }

      orders.push(order);
    }

    return { units: orders };
  },
};

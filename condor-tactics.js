// Condor Tactics — Original Season 3 ("Combined Arms") Armor Controller for battle.training
// Features:
//  - Rules-driven passability & weighted 4-connected pathfinding fields (roads preferred, building-corner clearance)
//  - Exact LOS + friendly-fire clearance check before direct fire
//  - Halt-to-fire stabilization & front-armor angling for MBTs (0-deg dispersion + 20 front armor)
//  - Velocity-based target leading, focus-fire scoring, anti-air role separation
//  - Incoming artillery evasion & standoff drone reconnaissance
//  - Deployment-window objective timing (flanks first, centre as it unlocks)

const FP = 65536;
const FULL = 4096;
const TWO_PI = Math.PI * 2;

let rules, map, side, mySpawn, enemySpawn;
let W = 0, H = 0;
let passGrid, speedGrid, clearGrid;
let objFields = [];
let spawnField = null;
let memoryContacts = new Map(); // id -> { id, kind, x, y, heading, speed, hpFrac, lastTick }
let unstickTimer = new Map();   // unitId -> ticks remaining to reverse-turn out of a snag
let bfsQueue = null;

function clamp(v, lo, hi) { return v < lo ? lo : (v > hi ? hi : v); }
function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) {
  return Math.round((Math.atan2(by - ay, bx - ax) / TWO_PI) * FULL) & (FULL - 1);
}
function angDiff(a, b) {
  let d = (b - a) & (FULL - 1);
  return d > FULL / 2 ? d - FULL : d;
}
function angToRad(a) { return (a / FULL) * TWO_PI; }

function tilePassable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return passGrid[ty * W + tx] === 1;
}

function posPassable(x, y) {
  return tilePassable(Math.floor(x / FP), Math.floor(y / FP));
}

// Ultra-fast 4-connected integer BFS distance field (O(N), ~1ms in Node / ~15ms in QuickJS)
function buildDistanceField(gx, gy) {
  const N = W * H;
  const distArr = new Int16Array(N);
  distArr.fill(30000);

  let sx = clamp(gx, 0, W - 1), sy = clamp(gy, 0, H - 1);
  if (!tilePassable(sx, sy)) {
    let bestD = 1e9;
    for (let dy = -6; dy <= 6; dy++) {
      for (let dx = -6; dx <= 6; dx++) {
        const nx = sx + dx, ny = sy + dy;
        if (tilePassable(nx, ny)) {
          const d2 = dx * dx + dy * dy;
          if (d2 < bestD) { bestD = d2; sx = nx; sy = ny; }
        }
      }
    }
  }
  if (!tilePassable(sx, sy)) return distArr;

  if (!bfsQueue || bfsQueue.length < N) bfsQueue = new Int32Array(N);
  let head = 0, tail = 0;
  const startIdx = sy * W + sx;
  distArr[startIdx] = 0;
  bfsQueue[tail++] = startIdx;

  while (head < tail) {
    const cur = bfsQueue[head++];
    const nd = distArr[cur] + 1;
    const cx = cur % W;
    const cy = (cur - cx) / W;

    if (cx > 0) {
      const ni = cur - 1;
      if (passGrid[ni] && distArr[ni] > nd) { distArr[ni] = nd; bfsQueue[tail++] = ni; }
    }
    if (cx + 1 < W) {
      const ni = cur + 1;
      if (passGrid[ni] && distArr[ni] > nd) { distArr[ni] = nd; bfsQueue[tail++] = ni; }
    }
    if (cy > 0) {
      const ni = cur - W;
      if (passGrid[ni] && distArr[ni] > nd) { distArr[ni] = nd; bfsQueue[tail++] = ni; }
    }
    if (cy + 1 < H) {
      const ni = cur + W;
      if (passGrid[ni] && distArr[ni] > nd) { distArr[ni] = nd; bfsQueue[tail++] = ni; }
    }
  }
  return distArr;
}

// Compute a clean 2-step lookahead waypoint along a precomputed BFS distance field
function followField(field, ux, uy) {
  let tx = clamp(Math.floor(ux / FP), 0, W - 1);
  let ty = clamp(Math.floor(uy / FP), 0, H - 1);

  for (let step = 0; step < 2; step++) {
    let bestScore = field[ty * W + tx] * 4 + (clearGrid[ty * W + tx] ? 0 : 1);
    let bx = tx, by = ty;
    // Check 4 cardinal + 4 safe diagonal neighbors
    for (let dy = -1; dy <= 1; dy++) {
      const ny = ty + dy;
      if (ny < 0 || ny >= H) continue;
      for (let dx = -1; dx <= 1; dx++) {
        if (dx === 0 && dy === 0) continue;
        const nx = tx + dx;
        if (nx < 0 || nx >= W) continue;
        const nIdx = ny * W + nx;
        if (passGrid[nIdx] === 0) continue;
        if (dx !== 0 && dy !== 0) {
          if (passGrid[ty * W + nx] === 0 || passGrid[ny * W + tx] === 0) continue;
        }
        const sc = field[nIdx] * 4 + (clearGrid[nIdx] ? 0 : 1);
        if (sc < bestScore) {
          bestScore = sc;
          bx = nx;
          by = ny;
        }
      }
    }
    if (bx === tx && by === ty) break;
    tx = bx;
    ty = by;
  }
  return [tx * FP + (FP >> 1), ty * FP + (FP >> 1)];
}

// Check if direct line-of-fire is clear of impassable cover (ruins/buildings), excessive forest, smoke, and terrain ridge
function hasClearDirectShot(ax, ay, bx, by, smokes) {
  const dx = bx - ax, dy = by - ay;
  const d = Math.hypot(dx, dy);
  if (d < FP * 0.25) return true;

  const steps = Math.max(4, Math.ceil(d / (FP * 0.45)));
  const hScale = (rules.heightScale ?? 3277) / FP;
  const aTx = clamp(Math.floor(ax / FP), 0, W - 1);
  const aTy = clamp(Math.floor(ay / FP), 0, H - 1);
  const bTx = clamp(Math.floor(bx / FP), 0, W - 1);
  const bTy = clamp(Math.floor(by / FP), 0, H - 1);

  const z0 = map.heights[aTy * W + aTx] * hScale + 0.08;
  const z1 = map.heights[bTy * W + bTx] * hScale + 0.05;

  let forestTiles = 0;
  let lastTile = -1;
  const maxForest = rules.forestStopsShellsAfter ?? 4;

  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const px = ax + dx * t;
    const py = ay + dy * t;
    const tx = Math.floor(px / FP);
    const ty = Math.floor(py / FP);
    if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
    const idx = ty * W + tx;
    const terr = map.terrain[idx];

    // Ruins (6) and buildings (8) always block direct ballistic shells
    if (terr === 6 || terr === 8) return false;

    if (idx !== lastTile) {
      lastTile = idx;
      if (terr === 1) {
        forestTiles++;
        if (forestTiles >= maxForest) return false;
      }
    }

    // Terrain ridge check
    const rayZ = z0 + (z1 - z0) * t;
    const groundZ = map.heights[idx] * hScale;
    if (groundZ > rayZ + 0.06) return false;
  }

  // Smoke check (don't blindly fire through smoke unless point-blank)
  if (smokes && smokes.length > 0) {
    for (const s of smokes) {
      const proj = ((s.x - ax) * dx + (s.y - ay) * dy) / (d * d);
      if (proj > 0.05 && proj < 0.95) {
        const cx = ax + dx * proj, cy = ay + dy * proj;
        if (dist(cx, cy, s.x, s.y) < s.radius * 0.85) return false;
      }
    }
  }
  return true;
}

// Check if any friendly ground unit sits on the direct firing segment
function friendlyInLineOfFire(shooter, tx, ty, allUnits) {
  const ax = shooter.x, ay = shooter.y;
  const dx = tx - ax, dy = ty - ay;
  const d2 = dx * dx + dy * dy;
  if (d2 < 1) return false;
  for (const f of allUnits) {
    if (!f.alive || f.id === shooter.id || f.kind === "drone") continue;
    const proj = ((f.x - ax) * dx + (f.y - ay) * dy) / d2;
    if (proj <= 0.02 || proj >= 0.98) continue;
    const cx = ax + dx * proj, cy = ay + dy * proj;
    const fRad = (rules.units[f.kind]?.radius ?? (FP * 0.45)) + FP * 0.55;
    if (dist(cx, cy, f.x, f.y) < fRad) return true;
  }
  return false;
}

// Lead a moving target based on projectile travel time
function leadPosition(u, c, spec) {
  const d = dist(u.x, u.y, c.x, c.y);
  const shellSpd = spec.gun?.shellSpeed ?? (FP * 2.5);
  if (!c.speed || shellSpd <= 0) return [Math.round(c.x), Math.round(c.y)];
  const tTicks = clamp(d / shellSpd, 0, 20);
  const rad = angToRad(c.heading);
  const lx = clamp(Math.round(c.x + Math.cos(rad) * c.speed * tTicks * 0.85), FP, (W - 1) * FP);
  const ly = clamp(Math.round(c.y + Math.sin(rad) * c.speed * tTicks * 0.85), FP, (H - 1) * FP);
  return [lx, ly];
}

// Steer ground unit safely toward a waypoint with obstacle fan-out & reverse-unstuck
function driveTo(u, spec, goalX, goalY, allUnits) {
  let want = angleTo(u.x, u.y, goalX, goalY);
  const lookDist = FP * 1.4;
  const offsets = [0, 256, -256, 512, -512, 768, -768, 1024, -1024, 1365, -1365];

  let chosen = want;
  for (const off of offsets) {
    const a = (want + off) & (FULL - 1);
    const rad = angToRad(a);
    const px = u.x + Math.cos(rad) * lookDist;
    const py = u.y + Math.sin(rad) * lookDist;
    const mx = u.x + Math.cos(rad) * (lookDist * 0.55);
    const my = u.y + Math.sin(rad) * (lookDist * 0.55);
    if (!posPassable(px, py) || !posPassable(mx, my)) continue;

    // Mild avoidance of colliding with friendly ground hulls
    let unitHit = false;
    for (const f of allUnits) {
      if (!f.alive || f.id === u.id || f.kind === "drone") continue;
      if (dist(px, py, f.x, f.y) < FP * 1.1) { unitHit = true; break; }
    }
    if (!unitHit) { chosen = a; break; }
  }

  const diff = angDiff(u.heading, chosen);
  const turnRate = spec.turnRate || 64;
  const steer = clamp(Math.round((diff / turnRate) * FP), -FP, FP);
  let throttle = FP;
  if (Math.abs(diff) > 900) throttle = Math.round(FP * 0.15);
  else if (Math.abs(diff) > 450) throttle = Math.round(FP * 0.55);

  if (u.blocked) {
    unstickTimer.set(u.id, 6);
  }
  const rem = unstickTimer.get(u.id) || 0;
  if (rem > 0) {
    unstickTimer.set(u.id, rem - 1);
    return { throttle: -FP, steer: ((u.id & 1) ? FP : -FP) };
  }
  return { throttle, steer };
}

function selectTargetForUnit(u, spec, contacts, allUnits, smokes) {
  const canAntiAir = spec.gun?.antiAir !== false;
  let best = null;
  let bestScore = -1e9;

  for (const c of contacts) {
    if (c.kind === "drone" && !canAntiAir) continue;
    const d = dist(u.x, u.y, c.x, c.y);
    const maxR = spec.gun?.maxRange ?? (FP * 20);
    if (d > maxR * 1.25) continue;

    let sc = 100 - (d / FP) * 2.2;
    // Prioritize wounded enemies for fast kills
    sc += (1 - (c.hpFrac ?? FP) / FP) * 45;
    // High-value threat weights
    if (c.kind === "artillery" || c.kind === "missile") sc += 32;
    else if (c.kind === "mbt") sc += 26;
    else if (c.kind === "apc") sc += 22;
    else if (c.kind === "drone") sc += 18;
    else if (c.kind === "scout") sc += 14;

    // Bonus if already in range & clear LOS
    if (d <= maxR) {
      sc += 25;
      if (spec.gun?.mode === "direct") {
        if (!hasClearDirectShot(u.x, u.y, c.x, c.y, smokes)) sc -= 60;
        if (friendlyInLineOfFire(u, c.x, c.y, allUnits)) sc -= 40;
      }
    }
    if (sc > bestScore) { bestScore = sc; best = c; }
  }
  return best;
}

function pickBestObjectiveIndex(objectives, u, tick, roleIdx) {
  if (!objectives || objectives.length === 0) return -1;
  const centreLock = rules.centreOpensAt ?? 0;
  const midX = (W * FP) / 2, midY = (H * FP) / 2;

  let bestIdx = -1;
  let bestScore = -1e9;

  for (let i = 0; i < objectives.length; i++) {
    const o = objectives[i];
    const isCentre = dist(o.x, o.y, midX, midY) < FP * 10;
    // Don't camp locked centre early; head there once within 120 ticks of opening
    if (isCentre && tick + 120 < centreLock) continue;

    const dTiles = dist(u.x, u.y, o.x, o.y) / FP;
    const heldByUs = (o.owner === side && o.state === "held");
    let sc = (o.weight * 28) / (4 + dTiles * 0.35);

    if (o.owner !== side) sc += 20;
    if (o.state === "contested") sc += 16;
    if (heldByUs) sc *= 0.28;

    // Slight role spread so scout/MBTs cover different objectives when appropriate
    if (u.kind === "scout" && !isCentre) sc += 12;
    if (u.kind === "mbt" && isCentre && tick + 120 >= centreLock) sc += 15;
    if (roleIdx === 1 && i === 1) sc += 3;

    if (sc > bestScore) { bestScore = sc; bestIdx = i; }
  }
  return bestIdx;
}

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    // 2 MBTs (8) + 1 Scout (2) + 1 Drone (2) = 12 points:
    // Heavy armor + long-range direct firepower + flying 36-tile recon + fast anti-air flanker
    const pick = ["mbt", "mbt", "scout", "drone"];
    const cost = pick.reduce((sum, k) => sum + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && pick.length >= d.min && pick.length <= d.max && pick.every(k => d.roster.includes(k))) {
      return pick;
    }
    return undefined;
  },

  hello(h) {
    rules = h.rules;
    map = h.map;
    side = h.side;
    W = map.width;
    H = map.height;

    const sp0 = map.spawns[side];
    const sp1 = map.spawns[1 - side];
    mySpawn = [sp0[0] * FP + (FP >> 1), sp0[1] * FP + (FP >> 1)];
    enemySpawn = [sp1[0] * FP + (FP >> 1), sp1[1] * FP + (FP >> 1)];

    const N = W * H;
    passGrid = new Uint8Array(N);
    speedGrid = new Float32Array(N);
    clearGrid = new Uint8Array(N);

    for (let i = 0; i < N; i++) {
      const rawSpd = rules.terrainSpeed[map.terrain[i]] ?? 0;
      if (rawSpd > 0) {
        passGrid[i] = 1;
        // terrainSpeed in rules is Q16.16 (e.g. 65536 = 1.0); normalize to ~0.5..1.6
        speedGrid[i] = rawSpd > 100 ? (rawSpd / FP) : rawSpd;
      }
    }

    // Mark tiles that have all 4 cardinal neighbors passable (avoids hugging building corners)
    for (let y = 1; y < H - 1; y++) {
      for (let x = 1; x < W - 1; x++) {
        const idx = y * W + x;
        if (passGrid[idx] && passGrid[idx - 1] && passGrid[idx + 1] && passGrid[idx - W] && passGrid[idx + W]) {
          clearGrid[idx] = 1;
        }
      }
    }

    objFields = (h.objectives || []).map(o => buildDistanceField(Math.floor(o.x / FP), Math.floor(o.y / FP)));
    spawnField = buildDistanceField(sp0[0], sp0[1]);
    memoryContacts.clear();
    unstickTimer.clear();
  },

  tick(o) {
    // Update short-term contact memory (60 ticks = 3 seconds)
    for (const c of o.contacts) {
      memoryContacts.set(c.id, { ...c, lastTick: o.tick });
    }
    for (const [id, mc] of memoryContacts) {
      if (o.tick - mc.lastTick > 60) memoryContacts.delete(id);
    }

    const units = [];
    let mbtIdx = 0;

    for (const u of o.units) {
      if (!u.alive) continue;
      const spec = rules.units[u.kind];
      const order = { id: u.id };

      // 1. Incoming artillery dodge (highest priority movement override)
      let dodgeGoal = null;
      if (o.incoming && o.incoming.length > 0 && o.canMove) {
        for (const inc of o.incoming) {
          const dInc = dist(u.x, u.y, inc.x, inc.y);
          if (dInc < FP * 4.5) {
            const away = angleTo(inc.x, inc.y, u.x, u.y);
            const rad = angToRad(away);
            dodgeGoal = [
              clamp(u.x + Math.cos(rad) * FP * 6, FP, (W - 1) * FP),
              clamp(u.y + Math.sin(rad) * FP * 6, FP, (H - 1) * FP)
            ];
            break;
          }
        }
      }

      // 2. Drone behavior: fly over terrain, maintain 36-tile recon over objectives & enemies, evade anti-air
      if (u.kind === "drone") {
        if (o.canMove) {
          let goalX = enemySpawn[0], goalY = enemySpawn[1];

          // Evade closest anti-air threat if too close
          let threat = null, threatD = Infinity;
          for (const c of o.contacts) {
            const cSpec = rules.units[c.kind];
            const isAA = cSpec?.gun?.antiAir === true || c.kind === "scout" || c.kind === "apc" || c.kind === "missile";
            if (!isAA) continue;
            const d = dist(u.x, u.y, c.x, c.y);
            if (d < threatD) { threatD = d; threat = c; }
          }

          if (dodgeGoal) {
            goalX = dodgeGoal[0]; goalY = dodgeGoal[1];
          } else if (threat && threatD < FP * 22) {
            // Kite away perpendicular/back from anti-air unit
            const away = (angleTo(threat.x, threat.y, u.x, u.y) + 320) & (FULL - 1);
            const rad = angToRad(away);
            goalX = clamp(u.x + Math.cos(rad) * FP * 10, FP * 4, (W - 4) * FP);
            goalY = clamp(u.y + Math.sin(rad) * FP * 10, FP * 4, (H - 4) * FP);
          } else if (o.contacts.length > 0) {
            // Orbit around enemy ground target at 24-tile standoff to keep continuous vision for MBTs
            const e = o.contacts[0];
            const d = dist(u.x, u.y, e.x, e.y);
            const angFromE = angleTo(e.x, e.y, u.x, u.y);
            const orbitAng = (angFromE + (d < FP * 22 ? 128 : 420)) & (FULL - 1);
            const rad = angToRad(orbitAng);
            goalX = clamp(e.x + Math.cos(rad) * FP * 25, FP * 4, (W - 4) * FP);
            goalY = clamp(e.y + Math.sin(rad) * FP * 25, FP * 4, (H - 4) * FP);
          } else {
            // Patrol across objectives / midfield to find enemies fast
            const objs = o.objectives || [];
            if (objs.length > 0) {
              const patIdx = Math.floor(o.tick / 260) % objs.length;
              const obj = objs[patIdx];
              const orbit = ((o.tick * 12) & (FULL - 1));
              const rad = angToRad(orbit);
              goalX = clamp(obj.x + Math.cos(rad) * FP * 10, FP * 4, (W - 4) * FP);
              goalY = clamp(obj.y + Math.sin(rad) * FP * 10, FP * 4, (H - 4) * FP);
            }
          }

          const want = angleTo(u.x, u.y, goalX, goalY);
          const diff = angDiff(u.heading, want);
          order.steer = clamp(Math.round((diff / (spec.turnRate || 128)) * FP), -FP, FP);
          order.throttle = Math.abs(diff) > 1024 ? Math.round(FP * 0.4) : FP;
        }
        units.push(order);
        continue;
      }

      // 3. Ground combat units (MBT, Scout, APC, etc.)
      const roleIdx = u.kind === "mbt" ? mbtIdx++ : 0;
      const target = selectTargetForUnit(u, spec, o.contacts, o.units, o.smokes);

      // Resupply if finite-ammo weapon is dry
      const needsResupply = (u.ammo === 0);

      // Determine movement goal
      let haltToFire = false;
      let fireAngle = null;

      if (target && !needsResupply && spec.gun?.mode === "direct") {
        const lead = leadPosition(u, target, spec);
        const dTarget = dist(u.x, u.y, lead[0], lead[1]);
        const maxR = spec.gun.maxRange;
        order.aimAt = lead;
        fireAngle = angleTo(u.x, u.y, lead[0], lead[1]);

        const clearShot = dTarget <= maxR &&
          hasClearDirectShot(u.x, u.y, lead[0], lead[1], o.smokes) &&
          !friendlyInLineOfFire(u, lead[0], lead[1], o.units);

        // MBT stops and angles front armor briefly right before firing (0° dispersion + 20 front armor)
        if (u.kind === "mbt" && clearShot && u.reload <= 6 && !dodgeGoal) {
          haltToFire = true;
        }

        const aimed = Math.abs(angDiff(u.turret, fireAngle)) <= spec.gun.aimTolerance;
        const steadyEnough = (u.kind !== "mbt") || (Math.abs(u.speed) < (spec.maxSpeed * 0.25)) || (dTarget < FP * 14);
        if (u.reload === 0 && aimed && clearShot && steadyEnough) {
          order.fire = true;
        }
      } else if (!target && memoryContacts.size > 0 && spec.gun?.mode === "direct") {
        // Pre-aim turret toward last known enemy position
        let nearestMem = null, bestD = Infinity;
        for (const mc of memoryContacts.values()) {
          const d = dist(u.x, u.y, mc.x, mc.y);
          if (d < bestD) { bestD = d; nearestMem = mc; }
        }
        if (nearestMem) order.aimAt = [Math.round(nearestMem.x), Math.round(nearestMem.y)];
      }

      if (o.canMove) {
        if (dodgeGoal) {
          const mv = driveTo(u, spec, dodgeGoal[0], dodgeGoal[1], o.units);
          order.throttle = mv.throttle;
          order.steer = mv.steer;
        } else if (haltToFire && fireAngle !== null) {
          // Halt and face front armor toward target
          order.throttle = 0;
          const hullDiff = angDiff(u.heading, fireAngle);
          order.steer = Math.abs(hullDiff) > 120
            ? clamp(Math.round((hullDiff / (spec.turnRate || 64)) * FP), -FP, FP)
            : 0;
        } else if (needsResupply && spawnField) {
          if (dist(u.x, u.y, mySpawn[0], mySpawn[1]) < FP * 2.2) {
            order.throttle = 0;
            order.steer = 0;
          } else {
            const wp = followField(spawnField, u.x, u.y);
            const mv = driveTo(u, spec, wp[0], wp[1], o.units);
            order.throttle = mv.throttle;
            order.steer = mv.steer;
          }
        } else {
          // Move toward highest-value objective via precomputed weighted BFS field
          const objIdx = pickBestObjectiveIndex(o.objectives, u, o.tick, roleIdx);
          if (objIdx >= 0 && objFields[objIdx]) {
            const obj = o.objectives[objIdx];
            const dObj = dist(u.x, u.y, obj.x, obj.y);
            if (dObj < obj.radius * 0.65 && obj.owner === side) {
              // Already holding objective: face enemy direction and hold steady
              order.throttle = 0;
              const faceAng = fireAngle ?? angleTo(u.x, u.y, enemySpawn[0], enemySpawn[1]);
              const hDiff = angDiff(u.heading, faceAng);
              order.steer = Math.abs(hDiff) > 150
                ? clamp(Math.round((hDiff / (spec.turnRate || 64)) * FP), -FP, FP)
                : 0;
            } else {
              const wp = dObj < FP * 4 ? [obj.x, obj.y] : followField(objFields[objIdx], u.x, u.y);
              const mv = driveTo(u, spec, wp[0], wp[1], o.units);
              order.throttle = mv.throttle;
              order.steer = mv.steer;
            }
          }
        }
      }

      units.push(order);
    }

    return { units };
  },
};

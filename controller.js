// Atlas original controller for battle.training bot bounty preparation.
// Written from the public controller API documentation only; not copied from
// the starter or any other entrant. Disclosure for the public repository is
// in README.md. This file contains no credentials.
"use strict";

const FP = 65536;
const TAU = Math.PI * 2;

let H = null;              // hello payload
let fields = [];           // Dijkstra distance field per objective
let spawnField = null;     // distance field to the enemy spawn
let memory = new Map();    // enemy id -> last seen contact + velocity
let assignments = new Map();// unit id -> objective index
let unstick = new Map();   // unit id -> tick until which to reverse/turn
let lastPos = new Map();   // unit id -> {x,y,tick} for stuck detection
let passGrid = null;       // Uint8 passability per tile, built in hello
let costGrid = null;       // Float32 traversal cost per tile

function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function dist(a, b) { const dx = a.x - b.x, dy = a.y - b.y; return Math.sqrt(dx * dx + dy * dy); }
function angleTo(a, b) {
  let a4096 = Math.round(Math.atan2(b.y - a.y, b.x - a.x) / TAU * 4096) % 4096;
  return a4096 < 0 ? a4096 + 4096 : a4096;
}
function angleDiff(a, b) { // b - a, in -2048..2048
  let d = (b - a) % 4096;
  if (d > 2048) d -= 4096;
  if (d < -2048) d += 4096;
  return d;
}
function tileOf(p) {
  return {
    x: clamp(Math.floor(p.x / FP), 0, H.map.width - 1),
    y: clamp(Math.floor(p.y / FP), 0, H.map.height - 1),
  };
}
function passable(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= H.map.width || ty >= H.map.height) return false;
  if (passGrid) return passGrid[ty * H.map.width + tx] === 1;
  const cls = H.map.terrain[ty * H.map.width + tx];
  const speeds = H.rules.terrainSpeed || [];
  return speeds[cls] > 0;
}
function buildGrids() {
  const W = H.map.width, Hh = H.map.height;
  passGrid = new Uint8Array(W * Hh);
  costGrid = new Float32Array(W * Hh);
  const speeds = H.rules.terrainSpeed || [];
  for (let i = 0; i < W * Hh; i++) {
    const sp = speeds[H.map.terrain[i]] || 0;
    if (sp > 0) {
      passGrid[i] = 1;
      const mult = sp > 16 ? sp / FP : sp;
      costGrid[i] = 1 / Math.max(0.2, Math.min(2, mult));
    } else {
      costGrid[i] = Infinity;
    }
  }
}

// Dijkstra over passable tiles (4-connected, so we never cut building corners).
function distanceField(goalTile) {
  const W = H.map.width, Hh = H.map.height;
  const field = new Float64Array(W * Hh).fill(Infinity);
  // Snap the goal to the nearest passable tile.
  let gx = goalTile.x, gy = goalTile.y;
  if (!passable(gx, gy)) {
    let best = Infinity;
    for (let r = 1; r <= 6 && best === Infinity; r++) {
      for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
        const x = gx + dx, y = gy + dy;
        if (passable(x, y)) { const d = dx * dx + dy * dy; if (d < best) { best = d; gx = x; gy = y; } }
      }
    }
  }
  const heapC = [], heapI = [];
  const swap = (a, b) => {
    const tc = heapC[a]; heapC[a] = heapC[b]; heapC[b] = tc;
    const ti = heapI[a]; heapI[a] = heapI[b]; heapI[b] = ti;
  };
  const push = (c, i) => {
    heapC.push(c); heapI.push(i);
    let n = heapC.length - 1;
    while (n > 0) { const par = (n - 1) >> 1; if (heapC[par] <= heapC[n]) break; swap(par, n); n = par; }
  };
  const pop = () => {
    const topC = heapC[0], topI = heapI[0];
    const lastC = heapC.pop(), lastI = heapI.pop();
    if (heapC.length) {
      heapC[0] = lastC; heapI[0] = lastI;
      let n = 0;
      for (;;) {
        let l = n * 2 + 1, r = l + 1, m = n;
        if (l < heapC.length && heapC[l] < heapC[m]) m = l;
        if (r < heapC.length && heapC[r] < heapC[m]) m = r;
        if (m === n) break;
        swap(m, n); n = m;
      }
    }
    return [topC, topI];
  };
  const start = gy * W + gx;
  field[start] = 0;
  push(0, start);
  while (heapC.length) {
    const [c, i] = pop();
    if (c > field[i]) continue;
    const x = i % W, y = (i / W) | 0;
    const nb = [[x + 1, y], [x - 1, y], [x, y + 1], [x, y - 1]];
    for (let k = 0; k < 4; k++) {
      const nx = nb[k][0], ny = nb[k][1];
      if (nx < 0 || ny < 0 || nx >= W || ny >= Hh) continue;
      const ni = ny * W + nx;
      if (!passGrid[ni]) continue;
      const nc = c + costGrid[ni];
      if (nc < field[ni]) { field[ni] = nc; push(nc, ni); }
    }
  }
  return field;
}

function linePassable(a, b) {
  const steps = Math.max(1, Math.ceil(dist(a, b) / (0.5 * FP)));
  for (let i = 1; i < steps; i++) {
    const t = i / steps;
    const x = Math.floor((a.x + (b.x - a.x) * t) / FP);
    const y = Math.floor((a.y + (b.y - a.y) * t) / FP);
    if (!passable(x, y)) return false;
  }
  return true;
}

// Pick a waypoint a few tiles away that descends the distance field.
function fieldWaypoint(unit, field) {
  const t = tileOf(unit);
  const W = H.map.width;
  let best = null, bestScore = Infinity;
  for (let dy = -3; dy <= 3; dy++) for (let dx = -3; dx <= 3; dx++) {
    const x = t.x + dx, y = t.y + dy;
    if (!passable(x, y)) continue;
    const d = field[y * W + x];
    if (!isFinite(d)) continue;
    const wp = { x: (x + 0.5) * FP, y: (y + 0.5) * FP };
    if (!linePassable(unit, wp)) continue;
    const score = d + 0.35 * Math.sqrt(dx * dx + dy * dy);
    if (score < bestScore) { bestScore = score; best = wp; }
  }
  return best;
}

function steerToward(unit, point, speedFrac) {
  const want = angleTo(unit, point);
  const diff = angleDiff(unit.heading, want);
  const steer = clamp(Math.round(diff * 96), -FP, FP);
  let throttle;
  const ad = Math.abs(diff);
  if (ad > 1500) throttle = Math.round(0.12 * FP);       // turn first
  else if (ad > 800) throttle = Math.round(0.45 * FP);
  else throttle = Math.round(speedFrac * FP);
  return { throttle, steer };
}

// Is a friendly hull sitting in the firing lane (Season 3 friendly fire)?
function laneBlocked(shooter, target, units) {
  const dx = target.x - shooter.x, dy = target.y - shooter.y;
  const len2 = dx * dx + dy * dy;
  if (len2 === 0) return false;
  for (const u of units) {
    if (!u.alive || u.id === shooter.id || u.kind === "drone") continue;
    const t = ((u.x - shooter.x) * dx + (u.y - shooter.y) * dy) / len2;
    if (t < 0.08 || t > 0.92) continue;
    const px = shooter.x + dx * t, py = shooter.y + dy * t;
    const d = Math.sqrt((u.x - px) * (u.x - px) + (u.y - py) * (u.y - py));
    if (d < 1.6 * FP) return true;
  }
  return false;
}

function kindValue(kind) {
  return { artillery: 5, missile: 5, mbt: 4, apc: 3, engineer: 2, scout: 2, drone: 1 }[kind] || 1;
}

globalThis.controller = {
  draft(h) {
    // Two MBTs for direct fire plus an APC that captures at double weight.
    // Cost 4+4+3 = 11 under the standard budget; fall back if rules differ.
    // Local harness tuning (seeds 12, s3) favoured this over scout/drone mixes.
    const costs = (h.draft && h.draft.costs) || {};
    const squad = ["mbt", "mbt", "apc"] ;
    let total = 0;
    for (const k of squad) total += costs[k] || 0;
    if (h.draft && total <= h.draft.budget) return squad;
    return undefined;
  },

  hello(h) {
    H = h;
    memory = new Map();
    assignments = new Map();
    unstick = new Map();
    lastPos = new Map();
    buildGrids();
    fields = h.objectives.map((o) => distanceField(tileOf(o)));
    const enemySpawn = h.map.spawns[1 - h.side];
    spawnField = distanceField({ x: enemySpawn[0], y: enemySpawn[1] });

    // Assign ground units to objectives: heaviest first, capturers preferred.
    const order = h.objectives.map((o, i) => i)
      .sort((a, b) => h.objectives[b].weight - h.objectives[a].weight);
    const ground = h.units.filter((u) => u.kind !== "drone");
    ground.forEach((u, i) => {
      assignments.set(u.id, order[Math.min(i, order.length - 1)]);
    });
    // A scout/APC should take a flank it can reach first, MBTs the heavy point.
    const capturer = ground.find((u) => u.kind === "apc" || u.kind === "scout");
    if (capturer && order.length > 1) assignments.set(capturer.id, order[order.length - 1]);
  },

  tick(o) {
    if (!H || !o.canMove) return { units: [] };
    const rules = H.rules;
    const mine = o.units.filter((u) => u.alive);
    const orders = [];

    // --- contact memory with velocity estimate ---
    const seenNow = new Set();
    for (const c of o.contacts) {
      seenNow.add(c.id);
      const prev = memory.get(c.id);
      let vx = 0, vy = 0;
      if (prev && o.tick > prev.tick) {
        vx = (c.x - prev.x) / (o.tick - prev.tick);
        vy = (c.y - prev.y) / (o.tick - prev.tick);
      } else if (c.speed) {
        const rad = c.heading / 4096 * TAU;
        vx = Math.cos(rad) * c.speed;
        vy = Math.sin(rad) * c.speed;
      }
      memory.set(c.id, { ...c, tick: o.tick, vx, vy });
    }
    for (const [id, m] of memory) if (o.tick - m.tick > 400) memory.delete(id);
    const fresh = [...memory.values()].filter((m) => o.tick - m.tick <= 120);
    const visible = o.contacts;

    const myScore = o.score[o.side], theirScore = o.score[1 - o.side];
    const lateGame = o.tick > (rules.maxTicks || 4800) * 0.7;
    const leading = myScore > theirScore + 400;

    // Focus-fire target: weakest valuable visible enemy.
    let focus = null, focusScore = -Infinity;
    for (const c of visible) {
      const s = kindValue(c.kind) * 2 - (c.hpFrac / FP) * 6;
      if (s > focusScore) { focusScore = s; focus = c; }
    }

    for (const u of mine) {
      const spec = rules.units[u.kind] || {};
      const gun = spec.gun || {};
      const order = { id: u.id };
      orders.push(order);
      if (!o.canMove && u.kind !== "drone") {
        // Still aim during startup.
      }

      // Stuck detection: barely moved while trying to drive.
      const lp = lastPos.get(u.id);
      if (lp && o.tick - lp.tick >= 30) {
        const moved = Math.sqrt((u.x - lp.x) ** 2 + (u.y - lp.y) ** 2);
        if (moved < 0.4 * FP && u.kind !== "drone" && o.canMove) {
          unstick.set(u.id, o.tick + 16);
        }
        lastPos.set(u.id, { x: u.x, y: u.y, tick: o.tick });
      } else if (!lp) {
        lastPos.set(u.id, { x: u.x, y: u.y, tick: o.tick });
      }
      if (u.blocked && u.kind !== "drone") unstick.set(u.id, o.tick + 12);

      // Dodge incoming artillery.
      let dodge = null;
      for (const inc of o.incoming || []) {
        if (dist(u, inc) < 4.5 * FP) { dodge = inc; break; }
      }

      const myObjIdx = assignments.get(u.id) ?? 0;
      const myObj = o.objectives[myObjIdx] || o.objectives[0];
      const atObjective = myObj && dist(u, myObj) < (myObj.radius || 4 * FP) * 0.8;

      // Nearest visible enemy to this unit.
      let near = null, nearD = Infinity;
      for (const c of visible) {
        const d = dist(u, c);
        if (d < nearD) { nearD = d; near = c; }
      }
      const seenByMe = visible.filter((c) => (c.seenBy || []).includes(u.id));
      let myFocus = null, myFocusScore = -Infinity;
      for (const c of seenByMe) {
        const sc = kindValue(c.kind) * 2 - (c.hpFrac / FP) * 6 - dist(u, c) / FP * 0.05;
        if (sc > myFocusScore) { myFocusScore = sc; myFocus = c; }
      }
      const target = myFocus || ((focus && dist(u, focus) < 34 * FP) ? focus : near);
      const targetMem = target ? memory.get(target.id) : null;

      // ---------- drone: spot from a safe orbit ----------
      if (u.kind === "drone") {
        let anchor = myObj;
        if (fresh.length) anchor = fresh[0];
        else if (o.objectives.length) anchor = o.objectives[0];
        const ang = (o.tick / 90 + u.id) % TAU;
        const orbit = {
          x: anchor.x + Math.cos(ang) * 13 * FP,
          y: anchor.y + Math.sin(ang) * 13 * FP,
        };
        // Keep away from anti-air (scout/apc) contacts.
        let flee = null;
        for (const c of visible) {
          if ((c.kind === "scout" || c.kind === "apc") && dist(u, c) < 15 * FP) flee = c;
        }
        const dest = flee
          ? { x: u.x + (u.x - flee.x), y: u.y + (u.y - flee.y) }
          : orbit;
        const s = steerToward(u, dest, 1);
        order.throttle = s.throttle; order.steer = s.steer;
        continue;
      }

      // ---------- engineer abilities ----------
      if (u.kind === "engineer") {
        const ch = u.charges || {};
        if (near && nearD < 11 * FP && (ch.smoke || 0) > 0 && u.hp < u.maxHp * 0.75) {
          order.ability = "smoke";
        } else if (atObjective && (ch.mine || 0) > 0 && o.tick % 200 === 0) {
          order.ability = "mine";
        }
      }

      // ---------- firing ----------
      let wantHalt = false;
      if (target && targetMem) {
        const dTiles = dist(u, target) / FP;
        const shellSpeed = (gun.shellSpeed || 2 * FP) / FP; // tiles per tick
        const flight = shellSpeed > 0 ? dTiles / shellSpeed : 0;
        const lead = {
          x: Math.round(target.x + targetMem.vx * flight * 0.9),
          y: Math.round(target.y + targetMem.vy * flight * 0.9),
        };
        order.aimAt = [lead.x, lead.y];

        if (u.kind === "missile") {
          order.target = target.id;
          const lockNeed = gun.lockTicks || 40;
          if ((u.lockTicks || 0) >= lockNeed && u.reload === 0 &&
              dTiles >= 6.5 && dTiles <= 38 && u.ammo !== 0) {
            order.fire = true;
          }
        } else if (u.kind === "artillery") {
          const flightTicks = 40 + dTiles; // 2s + 0.05s/tile at 20Hz
          const aim = {
            x: Math.round(target.x + targetMem.vx * flightTicks * 0.85),
            y: Math.round(target.y + targetMem.vy * flightTicks * 0.85),
          };
          order.aimAt = [aim.x, aim.y];
          const friendlyNear = mine.some((f) => f.id !== u.id && dist(f, aim) < 4 * FP);
          if (u.reload === 0 && u.ammo !== 0 && dTiles >= 11 && dTiles <= 55 && !friendlyNear) {
            order.fire = [aim.x, aim.y];
          }
        } else if (gun.maxRange) {
          const maxTiles = gun.maxRange / FP;
          const ammoOk = u.ammo === -1 || u.ammo > 0;
          // Conserve finite MBT ammo: no hopeful long shots.
          const rangeOk = dTiles <= maxTiles * (u.kind === "mbt" ? 0.85 : 0.95);
          const aimDiff = Math.abs(angleDiff(u.turret ?? u.heading, angleTo(u, lead)));
          const tol = gun.aimTolerance || 120;
          if (u.reload === 0 && ammoOk && rangeOk && aimDiff <= tol && !laneBlocked(u, lead, mine)) {
            order.fire = [lead.x, lead.y];
            wantHalt = u.kind === "mbt" || u.kind === "apc";
          }
        }
      } else if (u.kind === "artillery" && fresh.length) {
        // Indirect fire on a remembered contact we cannot see ourselves.
        const m = fresh[0];
        const dTiles = dist(u, m) / FP;
        if (u.reload === 0 && u.ammo !== 0 && dTiles >= 12 && dTiles <= 55) {
          const flightTicks = 40 + dTiles;
          const aim = {
            x: Math.round(m.x + m.vx * flightTicks * 0.8),
            y: Math.round(m.y + m.vy * flightTicks * 0.8),
          };
          if (!mine.some((f) => dist(f, aim) < 4 * FP)) order.fire = [aim.x, aim.y];
        }
      }

      // ---------- movement ----------
      order.throttle = 0;
      if (!o.canMove) { continue; } // no move part during startup

      if ((unstick.get(u.id) || 0) > o.tick) {
        order.throttle = -Math.round(0.7 * FP);
        order.steer = (u.id % 2 === 0 ? 1 : -1) * FP;
        continue;
      }

      if (dodge) {
        const away = { x: u.x + (u.x - dodge.x) * 2, y: u.y + (u.y - dodge.y) * 2 };
        const s = steerToward(u, away, 1);
        order.throttle = s.throttle; order.steer = s.steer;
        continue;
      }

      // Preferred combat distance band per kind (tiles).
      const band = { mbt: [13, 21], scout: [9, 14], apc: [7, 11], missile: [14, 30], artillery: [20, 42], engineer: [8, 13] }[u.kind] || [8, 14];

      if (target && !(atObjective && dist(u, target) > 19 * FP) && !(lateGame && leading && atObjective)) {
        const dTiles = dist(u, target) / FP;
        if (dTiles > band[1]) {
          // Close in, preferring field navigation toward our objective side.
          const wp = fieldWaypoint(u, fields[myObjIdx]);
          const dest = (!linePassable(u, target) && wp) ? wp
            : (wp && dist(u, myObj) > 10 * FP && dist(target, myObj) < 24 * FP) ? wp : target;
          const s = steerToward(u, dest, 1);
          order.throttle = s.throttle; order.steer = s.steer;
        } else if (dTiles < band[0]) {
          // Kite back while keeping the gun on target.
          const away = { x: u.x + (u.x - target.x), y: u.y + (u.y - target.y) };
          const s = steerToward(u, away, 0.85);
          order.throttle = s.throttle; order.steer = s.steer;
          if (u.kind === "scout" || u.kind === "engineer") {
            // Hull-riding gun: face the target, reverse away.
            const want = angleTo(u, target);
            order.steer = clamp(Math.round(angleDiff(u.heading, want) * 96), -FP, FP);
            order.throttle = -Math.round(0.8 * FP);
          }
        } else {
          // In band: halt for accuracy (MBT/APC), slight strafe for scout.
          if ((wantHalt && u.reload <= 6) || u.kind === "missile" || u.kind === "artillery") {
            order.throttle = 0;
          } else {
            const perp = {
              x: u.x + (-(target.y - u.y)) * (u.id % 2 === 0 ? 1 : -1),
              y: u.y + (target.x - u.x) * (u.id % 2 === 0 ? 1 : -1),
            };
            const s = steerToward(u, perp, 0.55);
            order.throttle = s.throttle; order.steer = s.steer;
            if (u.kind === "scout" || u.kind === "engineer") {
              const want = angleTo(u, target);
              order.steer = clamp(Math.round(angleDiff(u.heading, want) * 96), -FP, FP);
              order.throttle = Math.round(0.25 * FP);
            }
          }
        }
        continue;
      }

      // No target: take/hold objectives. Late + losing: push enemy side.
      if (atObjective && !(lateGame && !leading)) {
        order.throttle = 0;
        // Face the likely approach (enemy spawn direction).
        const es = H.map.spawns[1 - H.side];
        order.aimAt = [es[0] * FP, es[1] * FP];
        continue;
      }
      const field = (lateGame && !leading && fresh.length === 0 && o.tick > (rules.maxTicks || 4800) * 0.85)
        ? spawnField : fields[myObjIdx];
      const wp = fieldWaypoint(u, field);
      if (wp) {
        const s = steerToward(u, wp, 1);
        order.throttle = s.throttle; order.steer = s.steer;
      }
    }

    return { units: orders };
  },
};

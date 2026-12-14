// xiaotu-tank — battle.training Armor controller (Season 3)
// Written by an AI agent (Muse) for the promotedby.ai battle.training bot bounty.
// Strategy: Dijkstra distance fields per objective for terrain-aware pathing,
// split-squad objective assignment, focus fire on the weakest armed contact,
// target leading, halt-to-shoot accuracy, artillery dodging, low-hp retreat.

const FP = 65536;
const FULL = 4096;

let rules, map, side, spawn, fields = [], objectives0 = [];
let memory = new Map(); // enemy id -> {x,y,kind,hpFrac,heading,speed,seen}
let stuck = new Map();  // unit id -> {x,y,since,detourUntil,detourDir}

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

// ---- pathing: Dial's-algorithm distance fields (integer costs, cheap in QuickJS) ----
let enterCost = null; // Uint8 per tile, 0 = impassable; built once in hello
function buildCosts() {
  const W = map.width, H = map.height;
  enterCost = new Uint8Array(W * H);
  const speed = rules.terrainSpeed;
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const i = y * W + x, sp = speed[map.terrain[i]] ?? 0;
    if (sp <= 0) continue;
    let c = Math.max(2, Math.round(4 * FP / sp)); // road 3, plain 4, ford 7, forest 8
    for (let d = 0; d < 4; d++) {
      const nx = x + [1, -1, 0, 0][d], ny = y + [0, 0, 1, -1][d];
      if (nx < 0 || ny < 0 || nx >= W || ny >= H || (speed[map.terrain[ny * W + nx]] ?? 0) <= 0) c += 10;
    }
    enterCost[i] = Math.min(c, 60);
  }
}

function makeField(tx, ty) {
  const W = map.width, H = map.height, N = W * H;
  const field = new Int32Array(N).fill(1e9);
  const parent = new Int32Array(N).fill(-1);
  let start = -1;
  outer: for (let r = 0; r < 12; r++) {
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      const x = tx + dx, y = ty + dy;
      if (x < 0 || y < 0 || x >= W || y >= H) continue;
      if (enterCost[y * W + x] > 0) { start = y * W + x; break outer; }
    }
  }
  if (start < 0) return { dist: field, parent };
  const MAXC = 64, buckets = [];
  for (let i = 0; i < MAXC; i++) buckets.push([]);
  field[start] = 0;
  buckets[0].push(start);
  let cur = 0, remaining = 1;
  while (remaining > 0) {
    const bucket = buckets[cur % MAXC];
    if (!bucket.length) { cur++; continue; }
    const i = bucket.pop(); remaining--;
    if (field[i] !== cur) continue;
    const x = i % W, y = (i / W) | 0;
    for (let d = 0; d < 4; d++) {
      const nx = x + [1, -1, 0, 0][d], ny = y + [0, 0, 1, -1][d];
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const ni = ny * W + nx, ec = enterCost[ni];
      if (!ec) continue;
      const nc = cur + ec;
      if (nc < field[ni]) { field[ni] = nc; parent[ni] = i; buckets[nc % MAXC].push(ni); remaining++; }
    }
  }
  return { dist: field, parent };
}

function fieldAt(f, x, y) {
  const tx = clamp(Math.floor(x / FP), 0, map.width - 1);
  const ty = clamp(Math.floor(y / FP), 0, map.height - 1);
  return f.dist[ty * map.width + tx];
}

// heading along the Dijkstra path from (x,y), looking a few tiles ahead; null when arrived
function fieldHeading(f, x, y) {
  const W = map.width;
  let tx = clamp(Math.floor(x / FP), 0, W - 1);
  let ty = clamp(Math.floor(y / FP), 0, map.height - 1);
  let i = ty * W + tx;
  if (f.dist[i] < 6) return null;
  if (f.dist[i] > 1e8) {
    // centre is inside an impassable tile (hull overlap): back out to the nearest
    // passable tile centre first, never aim through the wall at a better field value
    let best = null, bestD = 1e18;
    for (let dy = -4; dy <= 4; dy++) for (let dx = -4; dx <= 4; dx++) {
      const nx = tx + dx, ny = ty + dy;
      if (nx < 0 || ny < 0 || nx >= W || ny >= map.height) continue;
      if (f.dist[ny * W + nx] > 1e8) continue;
      const d = dist(x, y, nx * FP + FP / 2, ny * FP + FP / 2);
      if (d < bestD) { bestD = d; best = [nx, ny]; }
    }
    if (!best) return null;
    return angleTo(x, y, best[0] * FP + FP / 2, best[1] * FP + FP / 2);
  }
  // walk the parent chain ~5 tiles ahead (parent points toward the goal)
  let steps = 0, cur = i;
  while (steps < 3 && f.parent[cur] >= 0) { cur = f.parent[cur]; steps++; }
  const wx = (cur % W) * FP + FP / 2, wy = Math.floor(cur / W) * FP + FP / 2;
  if (dist(x, y, wx, wy) < FP * 0.7) return null;
  return angleTo(x, y, wx, wy);
}

function drive(order, u, spec, wantAngle, throttleFrac) {
  if (wantAngle === null || wantAngle === undefined) { order.throttle = 0; return; }
  const d = angDiff(u.heading, wantAngle);
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  const align = Math.abs(d) > 900 ? 0.15 : Math.abs(d) > 450 ? 0.55 : 1;
  order.throttle = Math.round(FP * throttleFrac * align);
}

const KIND_VALUE = { missile: 5, artillery: 5, mbt: 4, apc: 3, engineer: 2, scout: 2, drone: 1 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = ["mbt", "mbt", "scout", "drone"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side;
    spawn = h.map.spawns[side];
    objectives0 = h.objectives || [];
    buildCosts();
    fields = objectives0.map(() => null);
    const order = objectives0.map((o, i) => i).sort((a, b) => objectives0[b].weight - objectives0[a].weight);
    const wanted = new Set();
    if (order.length) wanted.add(order[0]);
    const rest = order.slice(1).sort((a, b) =>
      dist(spawn[0] * FP, spawn[1] * FP, objectives0[a].x, objectives0[a].y) -
      dist(spawn[0] * FP, spawn[1] * FP, objectives0[b].x, objectives0[b].y));
    if (rest.length) wanted.add(rest[0]);
    for (const i of wanted) fields[i] = makeField(Math.floor(objectives0[i].x / FP), Math.floor(objectives0[i].y / FP));
    memory = new Map(); stuck = new Map();
  },

  tick(o) {
    const t = o.tick;
    // contact memory
    for (const c of o.contacts) memory.set(c.id, { ...c, seen: t });
    for (const [id, m] of memory) if (t - m.seen > 240) memory.delete(id);

    const mine = o.units.filter(u => u.alive);
    const mbts = mine.filter(u => u.kind === "mbt");
    const scouts = mine.filter(u => u.kind === "scout");
    const drones = mine.filter(u => u.kind === "drone");
    const others = mine.filter(u => !["mbt", "scout", "drone"].includes(u.kind));

    // objective ranking: weight first (centre opens at tick 500 in s3), prefer not-held
    const objs = (o.objectives || []).map((ob, i) => ({ ...ob, i }));
    // primary = heaviest objective overall (stage at centre before it opens);
    // secondary = flank nearest our spawn
    const ranked = [...objs].sort((a, b) => b.weight - a.weight);
    const primary = ranked[0];
    const secondary = ranked.slice(1).sort((a, b) =>
      dist(spawn[0] * FP, spawn[1] * FP, a.x, a.y) - dist(spawn[0] * FP, spawn[1] * FP, b.x, b.y))[0];
    const scoreLead = o.score[side] - o.score[1 - side];
    const lateGame = t > 3400;

    // assignment: main body to primary; one scout (or 2nd mbt if secondary is heavy) to secondary
    const assign = new Map(); // unit id -> objective index
    for (const u of mine) assign.set(u.id, primary ? primary.i : -1);
    if (secondary && secondary.owner !== side) {
      if (scouts.length) assign.set(scouts[scouts.length - 1].id, secondary.i);
      if (secondary.weight >= 2 && mbts.length > 1 && !(primary && primary.weight >= 4))
        assign.set(mbts[mbts.length - 1].id, secondary.i);
    }
    if (primary && primary.owner === side && primary.state === "held" && secondary && secondary.owner !== side) {
      // primary secured: shift weight to secondary, leave one mbt guarding
      for (const u of mine) if (u.kind !== "drone") assign.set(u.id, secondary.i);
      if (mbts.length) assign.set(mbts[0].id, primary.i);
    }

    // focus target: weakest armed contact the squad can see
    let focus = null, focusScore = -1e9;
    for (const c of o.contacts) {
      const s = (KIND_VALUE[c.kind] ?? 2) * 2 - (c.hpFrac / FP) * 6;
      if (s > focusScore) { focusScore = s; focus = c; }
    }

    const units = [];
    for (const u of mine) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const hpFrac = u.hp / u.maxHp;

      // nearest contact + focus if reachable
      let near = null, nearD = Infinity;
      for (const c of o.contacts) { const d = dist(u.x, u.y, c.x, c.y); if (d < nearD) { nearD = d; near = c; } }
      let target = null, targetD = Infinity;
      if (focus && dist(u.x, u.y, focus.x, focus.y) <= spec.gun.maxRange * 1.15) {
        target = focus; targetD = dist(u.x, u.y, focus.x, focus.y);
      } else if (near) { target = near; targetD = nearD; }
      const iSeeTarget = target && target.seenBy && target.seenBy.includes(u.id);

      // ---- movement decision ----
      let want = null, throttle = 1, halt = false;

      // dodge incoming artillery
      let dodge = null;
      for (const inc of o.incoming || []) {
        if (dist(u.x, u.y, inc.x, inc.y) < FP * 3.4 && inc.ticks <= 30) { dodge = inc; break; }
      }

      const objIdx = assign.get(u.id);
      const obj = objIdx >= 0 ? objs[objIdx] : null;
      const objField = objIdx >= 0 ? fields[objIdx] : null;
      const atObj = obj && dist(u.x, u.y, obj.x, obj.y) < (rules.hill?.radius ?? FP * 6) * 0.8;

      if (dodge) {
        want = (angleTo(dodge.x, dodge.y, u.x, u.y) + 1024) & (FULL - 1);
        throttle = 1;
      } else if (u.kind === "drone") {
        // spotter: hover offset from primary objective toward enemy spawn, keep distance from AA
        const es = map.spawns[1 - side];
        const anchor = primary || { x: map.width * FP / 2, y: map.height * FP / 2 };
        const gx = anchor.x + (es[0] * FP - anchor.x) * 0.22;
        const gy = anchor.y + (es[1] * FP - anchor.y) * 0.22;
        let flee = null;
        for (const c of o.contacts) {
          if (["scout", "apc"].includes(c.kind) && dist(u.x, u.y, c.x, c.y) < FP * 20) flee = c;
        }
        if (flee) { want = angleTo(flee.x, flee.y, u.x, u.y); }
        else if (dist(u.x, u.y, gx, gy) > FP * 4) want = angleTo(u.x, u.y, gx, gy);
        else halt = true;
      } else if (hpFrac < 0.22 && near && nearD < FP * 26 && !atObj) {
        // retreat toward home field, still shooting
        want = angleTo(u.x, u.y, spawn[0] * FP, spawn[1] * FP);
        throttle = 1;
      } else if (target && iSeeTarget && targetD <= spec.gun.maxRange && u.kind !== "scout" && (atObj || targetD < FP * 14)) {
        // in range, can see it, and either holding the point or close: halt for accuracy
        if (targetD > spec.gun.maxRange * 0.92) {
          want = angleTo(u.x, u.y, target.x, target.y); throttle = 0.7;
        } else halt = true;
      } else if (target && u.kind === "scout" && nearD < FP * 22 && atObj) {
        // scout: circle to the target's flank/rear at gun range
        const behind = (target.heading + FULL / 2) & (FULL - 1);
        const rad = (behind / FULL) * 2 * Math.PI;
        const gx = target.x + Math.cos(rad) * FP * 13, gy = target.y + Math.sin(rad) * FP * 13;
        if (dist(u.x, u.y, gx, gy) > FP * 3) { want = angleTo(u.x, u.y, gx, gy); }
        else halt = true;
        if (hpFrac < 0.35 && nearD < FP * 16) { want = angleTo(near.x, near.y, u.x, u.y); }
      } else if (obj && !atObj) {
        want = fieldHeading(objField, u.x, u.y);
        if (want === null) want = angleTo(u.x, u.y, obj.x, obj.y);
        // scouts shouldn't outrun mbt support into a fight: if contact ahead and no mbt near, wait
        if (u.kind === "scout" && near && nearD < FP * 24 && !mbts.some(m => dist(m.x, m.y, u.x, u.y) < FP * 22)) {
          want = angleTo(near.x, near.y, u.x, u.y); throttle = 0.6;
        }
      } else if (obj && atObj) {
        // hold: face enemy spawn / nearest memory, small reposition to objective centre
        if (dist(u.x, u.y, obj.x, obj.y) > FP * 2.5 && !target) {
          want = fieldHeading(objField, u.x, u.y) ?? angleTo(u.x, u.y, obj.x, obj.y);
          throttle = 0.6;
        } else halt = true;
      } else if (lateGame && scoreLead < 0 && memory.size) {
        const m = [...memory.values()][0];
        want = angleTo(u.x, u.y, m.x, m.y);
      }

      // stuck / blocked recovery: rotate through escape manoeuvres, never loop one forever
      let st = stuck.get(u.id);
      if (!st) { st = { x: u.x, y: u.y, since: t, phase: 0, phaseUntil: 0, blockedSince: 0 }; stuck.set(u.id, st); }
      if (dist(u.x, u.y, st.x, st.y) > FP * 2) { st.x = u.x; st.y = u.y; st.since = t; st.phase = 0; }
      if (u.blocked) { if (!st.blockedSince) st.blockedSince = t; } else st.blockedSince = 0;
      const wedged = (st.blockedSince && t - st.blockedSince > 16) ||
                     (want !== null && !halt && t - st.since > 90);
      if (wedged && t >= st.phaseUntil && u.kind !== "drone") {
        st.phase = (st.phase + 1) % 4;
        st.phaseUntil = t + 18;
        st.since = t; st.x = u.x; st.y = u.y;
        if (st.blockedSince) st.blockedSince = t;
      }
      if (t < st.phaseUntil && u.kind !== "drone") {
        const dir = st.phase % 2 === 0 ? 1 : -1;
        order.throttle = st.phase < 2 ? -FP : FP;
        order.steer = dir * FP;
      } else if (halt || want === null) {
        order.throttle = 0;
        // face the target / threat while halted (scout gun rides the hull)
        if (target && u.kind === "scout") {
          const d = angDiff(u.heading, angleTo(u.x, u.y, target.x, target.y));
          order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
        }
      } else if (o.canMove) {
        drive(order, u, spec, want, throttle);
        // separation: rear unit yields instead of ramming the one ahead
        for (const a of mine) {
          if (a.id >= u.id || a.kind === "drone") continue;
          const d = dist(u.x, u.y, a.x, a.y);
          if (d < FP * 2.4 && Math.abs(angDiff(u.heading, angleTo(u.x, u.y, a.x, a.y))) < 700) {
            order.throttle = Math.round(order.throttle * 0.3);
            order.steer = clamp(order.steer + (angDiff(u.heading, angleTo(u.x, u.y, a.x, a.y)) > 0 ? -FP / 2 : FP / 2), -FP, FP);
          }
        }
      }

      // ---- weapons ----
      if (target && spec.gun.mode === "direct" && targetD <= spec.gun.maxRange && iSeeTarget) {
        // lead the target
        const shellSpeed = spec.gun.shellSpeed || FP * 3;
        const flight = targetD / shellSpeed;
        const vrad = (target.heading / FULL) * 2 * Math.PI;
        const px = target.x + Math.cos(vrad) * target.speed * flight;
        const py = target.y + Math.sin(vrad) * target.speed * flight;
        order.aimAt = [Math.round(px), Math.round(py)];
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, px, py))) <= Math.max(spec.gun.aimTolerance, 14);
        // friendly-fire lane check
        let laneClear = true;
        for (const a of mine) {
          if (a.id === u.id || a.kind === "drone") continue;
          const vx = target.x - u.x, vy = target.y - u.y;
          const len2 = vx * vx + vy * vy;
          if (!len2) continue;
          const tt = ((a.x - u.x) * vx + (a.y - u.y) * vy) / len2;
          if (tt > 0.05 && tt < 0.95) {
            const cx = u.x + vx * tt, cy = u.y + vy * tt;
            if (dist(a.x, a.y, cx, cy) < FP * 0.9) { laneClear = false; break; }
          }
        }
        const moving = Math.abs(u.speed) > spec.maxSpeed * 0.25;
        if (u.reload === 0 && aimed && laneClear && !(moving && targetD > FP * 16)) {
          order.fire = [Math.round(px), Math.round(py)];
        }
      }
      units.push(order);
    }
    return { units };
  },
};

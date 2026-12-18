// wen-legend — battle.training Armor controller (Season 3 aware, Season 2 compatible)
//
// Design: two MBTs plus a missile carrier (12 pts). Halted, focus-firing MBTs in an
// 18-24 tile band, guided missiles with a sticky lock from behind them, staging short
// of the heavy centre objective and entering as it opens; BFS distance
// fields over passable terrain (terrainSpeed > 0, so buildings are avoided) for
// objective pathing; contact memory with target leading; range-band kiting with
// hulls kept facing the threat; artillery dodging; friendly-fire lane checks.

const FP = 65536;
const FULL = 4096;
const CONFIG = {
  draft: ["mbt", "mbt", "missile"],
  mbtBand: [18, 24],        // tiles: preferred MBT engagement range
  scoutBand: [14, 17.5],
  centrePushTick: 500,      // stage short of the centre, enter as it opens (s3: tick 500)
};

let R, MAP, SIDE, W, H;
let fields = [];            // BFS distance field per objective index
let spawnField = null;
let spawn = [0, 0], enemySpawn = [0, 0];
let memory = new Map();     // enemy id -> {kind,x,y,vx,vy,hpFrac,last}
let unitState = new Map();  // own id -> {reverseUntil, steerSign, smokeAt}
let lastSay = -999;
const NB = [[-1, 0], [1, 0], [0, -1], [0, 1], [-1, -1], [1, -1], [-1, 1], [1, 1]];

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round((Math.atan2(by - ay, bx - ax) / (2 * Math.PI)) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function tileOf(x, y) { return [clamp(Math.floor(x / FP), 0, W - 1), clamp(Math.floor(y / FP), 0, H - 1)]; }
function passTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= W || ty >= H) return false;
  return (R.terrainSpeed[MAP.terrain[ty * W + tx]] ?? 0) > 0;
}
function passableAt(x, y) { const [tx, ty] = tileOf(x, y); return passTile(tx, ty); }

// BFS distance field (4-connected, so no corner cutting between buildings)
function bfsField(gx, gy) {
  const field = new Int32Array(W * H).fill(-1);
  let [sx, sy] = tileOf(gx, gy);
  if (!passTile(sx, sy)) {
    outer: for (let r = 1; r < 12; r++)
      for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++)
        if (passTile(sx + dx, sy + dy)) { sx += dx; sy += dy; break outer; }
  }
  const q = new Int32Array(W * H);
  let qh = 0, qt = 0;
  field[sy * W + sx] = 0; q[qt++] = sy * W + sx;
  while (qh < qt) {
    const cur = q[qh++], cx = cur % W, cy = (cur / W) | 0, d = field[cur] + 1;
    if (cx > 0 && field[cur - 1] < 0 && passTile(cx - 1, cy)) { field[cur - 1] = d; q[qt++] = cur - 1; }
    if (cx < W - 1 && field[cur + 1] < 0 && passTile(cx + 1, cy)) { field[cur + 1] = d; q[qt++] = cur + 1; }
    if (cy > 0 && field[cur - W] < 0 && passTile(cx, cy - 1)) { field[cur - W] = d; q[qt++] = cur - W; }
    if (cy < H - 1 && field[cur + W] < 0 && passTile(cx, cy + 1)) { field[cur + W] = d; q[qt++] = cur + W; }
  }
  return field;
}

// descend the field a few tiles and return a waypoint centre (FP coords)
function waypoint(field, x, y, steps) {
  let [cx, cy] = tileOf(x, y);
  if (!field || field[cy * W + cx] < 0) return null;
  for (let s = 0; s < steps; s++) {
    const cur = field[cy * W + cx];
    if (cur === 0) break;
    let bx = cx, by = cy, bd = cur;
    for (let k = 0; k < 8; k++) {
      const nx = cx + NB[k][0], ny = cy + NB[k][1];
      if (nx < 0 || ny < 0 || nx >= W || ny >= H) continue;
      const d = field[ny * W + nx];
      if (d >= 0 && d < bd) {
        // diagonal steps need both orthogonal neighbours passable (corner rule)
        if (nx !== cx && ny !== cy && (!passTile(nx, cy) || !passTile(cx, ny))) continue;
        bd = d; bx = nx; by = ny;
      }
    }
    if (bx === cx && by === cy) break;
    cx = bx; cy = by;
  }
  return [(cx + 0.5) * FP, (cy + 0.5) * FP];
}

function lineClear(ax, ay, bx, by) {
  const d = dist(ax, ay, bx, by), n = Math.max(1, Math.floor(d / (FP * 0.7)));
  for (let i = 1; i < n; i++) {
    const t = i / n;
    if (!passableAt(ax + (bx - ax) * t, ay + (by - ay) * t)) return false;
  }
  return true;
}

// steer/throttle toward a point; faceOverride keeps the hull pointed elsewhere (kiting)
function drive(order, u, tx, ty, opts = {}) {
  const spec = R.units[u.kind];
  const st = unitState.get(u.id);
  if (opts.tick !== undefined && st && opts.tick < st.reverseUntil) {
    order.throttle = -FP;
    order.steer = st.steerSign * FP;
    return;
  }
  let want = angleTo(u.x, u.y, tx, ty);
  const dTiles = dist(u.x, u.y, tx, ty) / FP;
  // obstacle fan for direct (non-field) movement, ground units only
  if (!spec.air && !opts.path && dTiles > 1.2) {
    const offsets = [0, 256, -256, 512, -512, 768, -768, 1024, -1024];
    for (const off of offsets) {
      const a = (want + off) & (FULL - 1), rad = (a / FULL) * 2 * Math.PI;
      const px = u.x + Math.cos(rad) * FP * 2.2, py = u.y + Math.sin(rad) * FP * 2.2;
      if (passableAt(px, py) && passableAt(u.x + Math.cos(rad) * FP * 1.1, u.y + Math.sin(rad) * FP * 1.1)) { want = a; break; }
    }
  }
  const face = opts.face !== undefined ? opts.face : want;
  const d = angDiff(u.heading, face);
  order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
  // throttle component along hull facing
  const moveDiff = angDiff(face, want);
  let thr = Math.cos((moveDiff / FULL) * 2 * Math.PI);
  if (Math.abs(angDiff(u.heading, want)) > 1400 && opts.face === undefined) thr = 0.15;
  const scale = opts.scale !== undefined ? opts.scale : 1;
  order.throttle = clamp(Math.round(thr * scale * FP), -FP, FP);
  if (dTiles < 0.8 && !opts.keepGoing) order.throttle = 0;
}

function leadPoint(u, c, tick) {
  const spec = R.units[u.kind];
  const shell = spec.gun.shellSpeed || FP;
  const age = Math.min(tick - c.last, 60);
  const px = c.x + c.vx * age, py = c.y + c.vy * age;
  const t = dist(u.x, u.y, px, py) / Math.max(shell, 1);
  return [Math.round(px + c.vx * t * 0.92), Math.round(py + c.vy * t * 0.92)];
}

const KIND_VALUE = { artillery: 34, missile: 34, mbt: 30, apc: 24, engineer: 20, scout: 16, drone: 10 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const pick = CONFIG.draft;
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    if (cost <= d.budget && pick.length >= d.min && pick.length <= d.max &&
        pick.every(k => d.roster.includes(k))) return pick.slice();
    return undefined;
  },

  hello(h) {
    R = h.rules; MAP = h.map; SIDE = h.side; W = MAP.width; H = MAP.height;
    memory = new Map(); unitState = new Map(); lastSay = -999;
    const sp = MAP.spawns[SIDE], esp = MAP.spawns[1 - SIDE];
    spawn = [sp[0] * FP, sp[1] * FP];
    enemySpawn = [esp[0] * FP, esp[1] * FP];
    fields = (h.objectives || []).map(o => bfsField(o.x, o.y));
    spawnField = bfsField(spawn[0], spawn[1]);
  },

  tick(o) {
    const tick = o.tick;
    const mine = o.units.filter(u => u.alive);
    for (const u of mine) if (!unitState.has(u.id))
      unitState.set(u.id, { reverseUntil: -1, steerSign: u.id % 2 ? 1 : -1, smokeAt: -999, lastBlocked: -999 });

    // contact memory with velocity from heading+speed
    for (const c of o.contacts) {
      const rad = (c.heading / FULL) * 2 * Math.PI;
      memory.set(c.id, {
        id: c.id, kind: c.kind, x: c.x, y: c.y,
        vx: Math.cos(rad) * c.speed, vy: Math.sin(rad) * c.speed,
        hpFrac: c.hpFrac, last: tick, seen: true,
      });
    }
    for (const [id, m] of memory) {
      if (!o.contacts.some(c => c.id === id)) m.seen = false;
      if (tick - m.last > 400) memory.delete(id);
    }
    const seen = [], remembered = [];
    for (const m of memory.values()) {
      if (m.seen) seen.push(m);
      if (tick - m.last <= 240) remembered.push(m);
    }

    // squad centroid (ground)
    const ground = mine.filter(u => !R.units[u.kind].air);
    let cx = spawn[0], cy = spawn[1];
    if (ground.length) {
      cx = ground.reduce((s, u) => s + u.x, 0) / ground.length;
      cy = ground.reduce((s, u) => s + u.y, 0) / ground.length;
    }

    // squad focus target: valuable, wounded, near the squad
    let focus = null, focusScore = -1e9;
    for (const m of seen) {
      const d = dist(cx, cy, m.x, m.y) / FP;
      const s = (KIND_VALUE[m.kind] || 15) + (1 - m.hpFrac / FP) * 46 - d * 0.55;
      if (s > focusScore) { focusScore = s; focus = m; }
    }

    // objectives: centre = heaviest, flanks = the rest
    const objs = o.objectives || [];
    let centreIdx = -1, centreW = -1;
    objs.forEach((ob, i) => { if (ob.weight > centreW) { centreW = ob.weight; centreIdx = i; } });
    const centre = centreIdx >= 0 ? objs[centreIdx] : null;
    let nearFlankIdx = -1, nearFlankD = 1e18;
    objs.forEach((ob, i) => {
      if (i === centreIdx) return;
      const d = dist(spawn[0], spawn[1], ob.x, ob.y);
      if (d < nearFlankD) { nearFlankD = d; nearFlankIdx = i; }
    });
    const centreOpens = (R.objectives && R.objectives.centreOpensAt) || 0;
    const pushCentre = tick >= Math.max(CONFIG.centrePushTick, centreOpens - 70);
    const myScore = o.score[SIDE], foeScore = o.score[1 - SIDE];
    const lateBehind = tick > 3400 && myScore < foeScore;

    const orders = [];
    let scoutSeen = 0, mbtSeen = 0;

    for (const u of mine) {
      const spec = R.units[u.kind];
      const st = unitState.get(u.id);
      const order = { id: u.id };
      const hpFrac = u.hp / u.maxHp;

      if (u.blocked && tick - st.lastBlocked > 25 && !spec.air) {
        st.reverseUntil = tick + 9;
        st.steerSign = -st.steerSign;
        st.lastBlocked = tick;
      }

      // ---- pick this unit's target ----
      let target = null;
      const gun = spec.gun;
      const canHitAir = gun.antiAir || u.kind === "scout" || u.kind === "apc" || u.kind === "missile";
      let pool = seen.filter(m => m.kind !== "drone" || canHitAir);
      if (u.kind === "missile") {
        const heavy = pool.filter(m => m.kind !== "drone" && m.kind !== "scout");
        if (heavy.length) pool = heavy;
      }
      // missile lock stickiness: switching targets resets the 2.5s lock
      if (u.kind === "missile" && u.lockTarget) {
        const locked = pool.find(m => m.id === u.lockTarget);
        if (locked) target = locked;
      }
      if (!target && focus && pool.includes(focus) &&
          !(u.kind === "missile" && (focus.kind === "drone" || focus.kind === "scout") &&
            pool.some(m => m.kind !== "drone" && m.kind !== "scout"))) target = focus;
      else {
        let bs = -1e9;
        for (const m of pool) {
          const d = dist(u.x, u.y, m.x, m.y) / FP;
          const s = (KIND_VALUE[m.kind] || 15) + (1 - m.hpFrac / FP) * 40 - d * 0.8;
          if (s > bs) { bs = s; target = m; }
        }
      }
      const tDist = target ? dist(u.x, u.y, target.x, target.y) / FP : 1e9;

      // ---- default goal by role ----
      let goal = null, goalField = null, goalScale = 1;
      const roleIdx = u.kind === "scout" ? scoutSeen++ : u.kind === "mbt" ? mbtSeen++ : 0;

      if (spec.air) {
        // drone: spot over the centre, biased toward the enemy, away from AA
        const base = centre || { x: (spawn[0] + enemySpawn[0]) / 2, y: (spawn[1] + enemySpawn[1]) / 2 };
        const dirx = enemySpawn[0] - spawn[0], diry = enemySpawn[1] - spawn[1];
        const dl = Math.hypot(dirx, diry) || 1;
        let gx = base.x + (dirx / dl) * FP * 9, gy = base.y + (diry / dl) * FP * 9;
        // orbit slowly so it is a harder target and sweeps sensors
        const orb = (tick / 20) * 0.55 + u.id;
        gx += Math.cos(orb) * FP * 5; gy += Math.sin(orb) * FP * 5;
        for (const m of seen) {
          if (m.kind === "scout" || m.kind === "apc" || m.kind === "missile") {
            const d = dist(u.x, u.y, m.x, m.y) / FP;
            if (d < 24) { gx += (u.x - m.x) / FP * FP * 0.8; gy += (u.y - m.y) / FP * FP * 0.8; }
          }
        }
        goal = [gx, gy];
      } else if (u.kind === "scout") {
        if (!pushCentre && nearFlankIdx >= 0 && roleIdx === 0) {
          goalField = fields[nearFlankIdx];
          goal = [objs[nearFlankIdx].x, objs[nearFlankIdx].y];
        } else if (centre && centre.owner === SIDE && centre.state === "held" && !seen.length && tick > 1500 && roleIdx === 0) {
          // centre secure and quiet: scout raids the far flank
          let farIdx = -1, farD = -1;
          objs.forEach((ob, i) => { if (i !== centreIdx) { const d = dist(spawn[0], spawn[1], ob.x, ob.y); if (d > farD) { farD = d; farIdx = i; } } });
          if (farIdx >= 0) { goalField = fields[farIdx]; goal = [objs[farIdx].x, objs[farIdx].y]; }
        }
        if (!goal && centre) { goalField = fields[centreIdx]; goal = [centre.x, centre.y]; }
      } else if (u.kind === "artillery") {
        // park well behind the squad centroid, away from contacts
        const back = 26;
        const dirx = cx - enemySpawn[0], diry = cy - enemySpawn[1];
        const dl = Math.hypot(dirx, diry) || 1;
        goal = [cx + (dirx / dl) * FP * back * 0.4, cy + (diry / dl) * FP * back * 0.4];
        if (target && tDist < 16) goal = [u.x * 2 - target.x, u.y * 2 - target.y];
        if (u.ammo === 0) { goalField = spawnField; goal = spawn; }
      } else if (u.kind === "missile") {
        if (centre) {
          goalField = fields[centreIdx];
          // sit behind the MBTs on our side of the point, inside lock range of it
          const dirx = spawn[0] - centre.x, diry = spawn[1] - centre.y;
          const dl = Math.hypot(dirx, diry) || 1;
          const back = pushCentre ? 9 : (centre.radius / FP) + 12;
          goal = [centre.x + (dirx / dl) * FP * back, centre.y + (diry / dl) * FP * back];
        }
        if (u.ammo === 0) { goalField = spawnField; goal = spawn; }
      } else {
        // mbt / apc / engineer: centre is the prize; stage short of it before it opens
        if (centre) {
          goalField = fields[centreIdx];
          if (!pushCentre) {
            const dirx = spawn[0] - centre.x, diry = spawn[1] - centre.y;
            const dl = Math.hypot(dirx, diry) || 1;
            const stage = (centre.radius / FP) + 7 + roleIdx * 3;
            goal = [centre.x + (dirx / dl) * FP * stage, centre.y + (diry / dl) * FP * stage];
          } else {
            // spread inside the capture radius, APC dead centre for double weight
            const lat = u.kind === "apc" ? 0 : (roleIdx % 2 ? 1 : -1) * Math.min(3.2, centre.radius / FP * 0.55);
            const dirx = enemySpawn[0] - spawn[0], diry = enemySpawn[1] - spawn[1];
            const dl = Math.hypot(dirx, diry) || 1;
            goal = [centre.x + (-diry / dl) * FP * lat, centre.y + (dirx / dl) * FP * lat];
          }
        }
        if (lateBehind && centre && centre.owner === (1 - SIDE) && u.kind === "scout") {
          // handled above; ground heavies keep contesting centre
        }
        if (u.kind === "mbt" && u.ammo === 0) { goalField = spawnField; goal = spawn; }
      }

      // ---- combat movement overrides ----
      let halt = false;
      if (target && !spec.air && o.canMove) {
        const face = angleTo(u.x, u.y, target.x, target.y);
        if (u.kind === "mbt") {
          const [lo, hi] = CONFIG.mbtBand;
          const readySoon = u.reload <= 12;
          if (tDist > hi) { goal = [target.x, target.y]; goalField = null; }
          else if (tDist < lo) {
            // reverse away, hull facing the threat (front armour, no dispersion while halted to fire)
            if (u.reload === 0) halt = true;
            else { goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; order._face = face; goalScale = 0.85; }
          } else if (readySoon) halt = true;
          else if (centre && pushCentre && dist(u.x, u.y, centre.x, centre.y) > centre.radius) {
            // in band but not on the point: keep taking the point during reload
          } else {
            // sidestep slowly during reload to spoil enemy aim, stay in band
            const sideSign = (u.id % 2 ? 1 : -1) * (Math.floor(tick / 90) % 2 ? 1 : -1);
            const rad = (face / FULL) * 2 * Math.PI;
            goal = [u.x - Math.sin(rad) * FP * 6 * sideSign, u.y + Math.cos(rad) * FP * 6 * sideSign];
            goalField = null; order._face = face; goalScale = 0.45;
          }
          if (hpFrac < 0.3 && tDist < 20 && u.reload > 30) {
            goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; order._face = face; halt = false;
          }
        } else if (u.kind === "scout") {
          const [lo, hi] = CONFIG.scoutBand;
          if (hpFrac < 0.45 && tDist < 22) { goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; }
          else if (tDist > hi && target.kind !== "mbt") { goal = [target.x, target.y]; goalField = null; }
          else if (tDist < lo) { goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; }
          else if (u.reload <= 4) halt = true;
        } else if (u.kind === "apc") {
          if (tDist <= 13.5 && u.reload <= 6) halt = true;
          else if (tDist > 20 && centre && centre.owner !== SIDE) { /* keep taking centre */ }
        } else if (u.kind === "missile") {
          if (tDist < 18) { goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; }
          else if (tDist > 38) { goal = [target.x, target.y]; goalField = null; }
          else halt = true;
        } else if (u.kind === "engineer") {
          if (hpFrac < 0.5 && tDist < 18) { goal = [u.x * 2 - target.x, u.y * 2 - target.y]; goalField = null; }
        }
      }

      // dodge incoming artillery
      for (const inc of o.incoming || []) {
        const d = dist(u.x, u.y, inc.x, inc.y) / FP;
        if (d < 5.5 && !spec.air) {
          const away = angleTo(inc.x, inc.y, u.x, u.y);
          const rad = (away / FULL) * 2 * Math.PI;
          goal = [u.x + Math.cos(rad) * FP * 8, u.y + Math.sin(rad) * FP * 8];
          goalField = null; halt = false; goalScale = 1;
        }
      }

      // ---- movement order ----
      if (o.canMove && !halt && goal) {
        let tx = goal[0], ty = goal[1], viaPath = false;
        if (goalField && !spec.air) {
          const wp = waypoint(goalField, u.x, u.y, 6);
          if (wp && dist(u.x, u.y, goal[0], goal[1]) / FP > 4) {
            if (lineClear(u.x, u.y, wp[0], wp[1])) { tx = wp[0]; ty = wp[1]; viaPath = true; }
            else {
              const wp2 = waypoint(goalField, u.x, u.y, 2);
              if (wp2) { tx = wp2[0]; ty = wp2[1]; viaPath = true; }
            }
          }
        }
        drive(order, u, tx, ty, { tick, path: viaPath, scale: goalScale, face: order._face });
        delete order._face;
      } else if (halt) {
        order.throttle = 0;
        if (target) {
          const face = angleTo(u.x, u.y, target.x, target.y);
          const d = angDiff(u.heading, face);
          order.steer = clamp(Math.round((d / spec.turnRate) * FP), -FP, FP);
        }
      }

      // ---- weapons ----
      if (target && gun.mode === "direct" && u.kind !== "missile") {
        const aim = leadPoint(u, target, tick);
        order.aimAt = aim;
        const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, aim[0], aim[1]))) <= Math.max(24, gun.aimTolerance * 0.55);
        const range = gun.maxRange / FP;
        // friendly-fire lane check (s3): ally between us and the target
        let laneClear = true;
        if (R.friendlyFire) {
          for (const a of ground) {
            if (a.id === u.id) continue;
            const vx = target.x - u.x, vy = target.y - u.y;
            const wx = a.x - u.x, wy = a.y - u.y;
            const len2 = vx * vx + vy * vy;
            if (len2 === 0) continue;
            const t = (wx * vx + wy * vy) / len2;
            if (t > 0.08 && t < 0.95) {
              const px = u.x + vx * t, py = u.y + vy * t;
              if (dist(a.x, a.y, px, py) < FP * 1.05) { laneClear = false; break; }
            }
          }
        }
        const movingFast = Math.abs(u.speed) > spec.maxSpeed * 0.55;
        if (u.reload === 0 && u.ammo !== 0 && aimed && tDist <= range && laneClear && !(movingFast && u.kind === "mbt")) {
          if (lineClear(u.x, u.y, target.x, target.y) || tDist < 12) order.fire = true;
        }
      } else if (u.kind === "missile" && target) {
        order.target = target.id;
        order.aimAt = [target.x, target.y];
        const locked = u.lockTarget === target.id && u.lockTicks >= (gun.lockTicks || 40);
        if (u.reload === 0 && locked && tDist >= gun.minRange / FP && tDist <= gun.maxRange / FP && u.ammo !== 0)
          order.fire = true;
      } else if (u.kind === "artillery") {
        // fire at the best remembered cluster, leading by flight time
        let best = null, bs = -1e9;
        for (const m of remembered) {
          if (m.kind === "drone") continue;
          const d = dist(u.x, u.y, m.x, m.y) / FP;
          if (d < gun.minRange / FP + 2 || d > gun.maxRange / FP - 2) continue;
          let cluster = 0;
          for (const n of remembered) if (dist(m.x, m.y, n.x, n.y) / FP < 4) cluster++;
          const s = cluster * 22 + (KIND_VALUE[m.kind] || 15) - (tick - m.last) * 0.25;
          if (s > bs) { bs = s; best = m; }
        }
        if (best && u.reload === 0 && u.ammo !== 0) {
          const d = dist(u.x, u.y, best.x, best.y) / FP;
          const flight = 40 + d; // ticks: 2s + 0.05s/tile at 20Hz
          const age = Math.min(tick - best.last, 40);
          const ax = Math.round(best.x + best.vx * (age + flight) * 0.85);
          const ay = Math.round(best.y + best.vy * (age + flight) * 0.85);
          // do not splash our own squad
          let safe = true;
          for (const a of ground) if (dist(a.x, a.y, ax, ay) / FP < 5) { safe = false; break; }
          if (safe) order.fire = [ax, ay];
        }
        if (target && tDist <= 8 && u.reload2 === 0) order.fire = true;
      } else if (spec.secondary && target && tDist <= spec.secondary.maxRange / FP && u.reload2 === 0) {
        order.fire = true;
      }

      // engineer abilities
      if (u.kind === "engineer" && u.charges) {
        if (u.charges.smoke > 0 && target && tDist < 17 && hpFrac < 0.75 && tick - st.smokeAt > 300) {
          order.ability = "smoke"; st.smokeAt = tick;
        } else if (u.charges.mine > 0 && centre && dist(u.x, u.y, centre.x, centre.y) < centre.radius &&
                   centre.owner === SIDE && !seen.length && tick > 700 && tick - st.smokeAt > 200) {
          order.ability = "mine"; st.smokeAt = tick;
        }
      }

      orders.push(order);
    }

    const out = { units: orders };
    if (tick - lastSay >= 400) {
      lastSay = tick;
      out.say = pushCentre ? "wen-legend: taking the centre, focus fire" : "wen-legend: flank first, staging for centre";
    }
    return out;
  },
};

(function () {
  const CELL = 0.5;
  const LIMIT = 14.5;
  const ROBOT_RADIUS = 0.72;
  const shelves = [-6, -2, 2, 6].flatMap(y => [
    { minX: -12.5, maxX: -3.5, minY: y - 1.05, maxY: y + 1.05 },
    { minX: 3.5, maxX: 12.5, minY: y - 1.05, maxY: y + 1.05 }
  ]);
  const barriers = [
    { minX: -0.98, maxX: 0.98, minY: 0.52, maxY: 5.48 },
    { minX: -0.98, maxX: 0.98, minY: -5.48, maxY: -0.52 }
  ];
  const obstacles = shelves.concat(barriers);
  const key = (x, y) => `${x},${y}`;
  const xy = (cell) => ({ x: cell.x * CELL, y: cell.y * CELL });
  const blocked = (cell) => {
    const p = xy(cell);
    return Math.abs(p.x) > LIMIT || Math.abs(p.y) > LIMIT || obstacles.some(o =>
      p.x >= o.minX - ROBOT_RADIUS && p.x <= o.maxX + ROBOT_RADIUS &&
      p.y >= o.minY - ROBOT_RADIUS && p.y <= o.maxY + ROBOT_RADIUS
    );
  };
  const toCell = (p) => ({ x: Math.round(p.x / CELL), y: Math.round(p.y / CELL) });

  function route(start, goal) {
    const first = toCell(start), last = toCell(goal);
    if (blocked(first) || blocked(last)) return [];
    const open = [{ ...first, g: 0, f: 0 }];
    const cameFrom = new Map();
    const costs = new Map([[key(first.x, first.y), 0]]);
    const closed = new Set();
    const moves = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1],
      [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];
    while (open.length) {
      open.sort((a, b) => a.f - b.f);
      const current = open.shift(), currentKey = key(current.x, current.y);
      if (current.x === last.x && current.y === last.y) {
        const result = [{ x: last.x, y: last.y }];
        let cursor = currentKey;
        while (cameFrom.has(cursor)) {
          cursor = cameFrom.get(cursor);
          const [x, y] = cursor.split(',').map(Number);
          result.push({ x, y });
        }
        return result.reverse().map(xy);
      }
      if (closed.has(currentKey)) continue;
      closed.add(currentKey);
      for (const [dx, dy, step] of moves) {
        const next = { x: current.x + dx, y: current.y + dy }, nextKey = key(next.x, next.y);
        if (closed.has(nextKey) || blocked(next)) continue;
        if (dx && dy && (blocked({ x: current.x + dx, y: current.y }) || blocked({ x: current.x, y: current.y + dy }))) continue;
        const score = costs.get(currentKey) + step;
        if (score >= (costs.get(nextKey) ?? Infinity)) continue;
        cameFrom.set(nextKey, currentKey);
        costs.set(nextKey, score);
        open.push({ ...next, g: score, f: score + Math.hypot(last.x - next.x, last.y - next.y) });
      }
    }
    return [];
  }

  const stations = [
    { x: -12, y: -8 }, { x: -12, y: 8 }, { x: 12, y: 0 },
    { x: -2, y: 0 }, { x: 2, y: 0 }, { x: -2, y: 7 }, { x: 2, y: -7 },
    { x: -2, y: -7 }, { x: 2, y: 7 }, { x: -12, y: 0 }, { x: 12, y: 8 }, { x: 12, y: -8 }
  ];
  const seedFor = (text) => Array.from(text).reduce((n, c) => (n * 31 + c.charCodeAt(0)) >>> 0, 2166136261);

  function createRobot(id, start, seed) {
    const robot = { id, x: start.x, y: start.y, theta: 0, battery: 75 + (seed % 24),
      route: [], goal: null, speed: 0, priority: 0.45 + (seed % 45) / 100,
      tasks: 0, targetIndex: seed % stations.length, lastTarget: -1, wait: 0 };
    assignGoal(robot, seed);
    return robot;
  }

  function assignGoal(robot, seed) {
    let target = (robot.targetIndex + 1 + (seed % (stations.length - 1))) % stations.length;
    if (target === robot.lastTarget) target = (target + 3) % stations.length;
    for (let n = 0; n < stations.length; n++) {
      const candidate = (target + n) % stations.length;
      const planned = route(robot, stations[candidate]);
      if (planned.length > 1) {
        robot.lastTarget = robot.targetIndex;
        robot.targetIndex = candidate;
        robot.goal = stations[candidate];
        robot.route = planned.slice(1);
        robot.wait = 0;
        robot.speed = 0;
        return;
      }
    }
  }

  function createFleet(ids) {
    const starts = [{ x: -12, y: -8 }, { x: 12, y: 0 }, { x: -2, y: 0 }, { x: 12, y: 8 }, { x: -12, y: 8 }, { x: 2, y: 0 }, { x: -2, y: -8 }, { x: 2, y: 8 }, { x: 12, y: -8 }, { x: -12, y: 0 }, { x: 2, y: -7 }, { x: -2, y: 7 }];
    return Object.fromEntries(ids.map((id, i) => [id, createRobot(id, starts[i % starts.length], seedFor(id))]));
  }

  function createRobotAt(id, index) {
    const starts = [{ x: -12, y: -8 }, { x: 12, y: 0 }, { x: -2, y: 0 }, { x: 12, y: 8 }, { x: -12, y: 8 }, { x: 2, y: 0 }, { x: -2, y: -8 }, { x: 2, y: 8 }, { x: 12, y: -8 }, { x: -12, y: 0 }, { x: 2, y: -7 }, { x: -2, y: 7 }];
    return createRobot(id, starts[index % starts.length], seedFor(id));
  }

  function step(fleet, dt, scale, isPaused) {
    let completed = 0;
    if (isPaused) return completed;
    Object.values(fleet).forEach(robot => {
      robot.battery = Math.max(8, robot.battery - dt * 0.008);
      if (robot.route.length) {
        const next = robot.route[0], dx = next.x - robot.x, dy = next.y - robot.y;
        const distance = Math.hypot(dx, dy), travel = Math.min(distance, 0.72 * scale * dt);
        if (distance < 0.04 || travel >= distance) {
          robot.x = next.x; robot.y = next.y; robot.route.shift();
        } else {
          robot.x += dx / distance * travel; robot.y += dy / distance * travel;
        }
        robot.theta = Math.atan2(dy, dx);
        robot.speed = 0.72 * scale;
      } else {
        robot.speed = 0; robot.wait += dt;
        if (robot.wait > 0.6) {
          robot.tasks++;
          completed++;
          if (Math.hypot(robot.x + 12, robot.y + 8) < 1.2 || Math.hypot(robot.x + 12, robot.y - 8) < 1.2 || Math.hypot(robot.x - 12, robot.y) < 1.2) robot.battery = Math.min(100, robot.battery + 2);
          assignGoal(robot, seedFor(`${robot.id}:${robot.tasks}:${Math.floor(robot.battery)}`));
        }
      }
    });
    return completed;
  }

  function snapshot(fleet) {
    const robots = {}, intents = {};
    Object.values(fleet).forEach(r => {
      robots[r.id] = { robot_id: r.id, pose: { x: +r.x.toFixed(2), y: +r.y.toFixed(2), theta: +r.theta.toFixed(2) },
        twist: { vx: +(Math.cos(r.theta) * r.speed).toFixed(2), vy: +(Math.sin(r.theta) * r.speed).toFixed(2), omega: 0 },
        battery_percentage: +r.battery.toFixed(1), current_state: r.route.length ? 'NAVIGATING' : 'TASK_COMPLETE', priority_score: +r.priority.toFixed(2),
        tasks_completed: r.tasks };
      intents[r.id] = { robot_id: r.id, current_goal: r.goal, planned_path: [{ x: r.x, y: r.y }, ...r.route].slice(0, 28), priority_score: r.priority,
        has_token: false, reserved_corridor_id: '' };
    });
    return { robots, intents };
  }

  window.FleetPreview = { createFleet, createRobotAt, step, snapshot };
})();

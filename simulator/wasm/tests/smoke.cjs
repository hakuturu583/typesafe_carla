// Runs mini-carla-wasm, bound for Node, on GridTown:
//   node wasm/tests/smoke.cjs <out-dir>/mini_carla_wasm.js
const assert = require('assert');
const { MiniCarla } = require(require('path').resolve(process.argv[2]));

const sim = new MiniCarla(1n);
assert.match(sim.map_name(), /GridTown$/);
const points = JSON.parse(sim.spawn_points());
assert.ok(points.length > 0, 'spawn points');
const id = sim.spawn('vehicle.mini.cooper', JSON.stringify(points[0]), '{"role_name": "hero"}');
sim.apply_vehicle_control(id, JSON.stringify({ throttle: 0.6 }));
for (let i = 0; i < 60; i++) sim.tick();
const car = JSON.parse(sim.actors()).find((a) => a.id === id);
assert.ok(car.speed > 1, `the car drives: ${JSON.stringify(car)}`);
assert.ok(JSON.parse(sim.lane_outlines(2.0)).length > 0, 'lanes');
assert.throws(() => sim.spawn('vehicle.no.such', JSON.stringify(points[1]), ''), /unknown blueprint/);
sim.load_opendrive(sim.opendrive());
assert.match(sim.map_name(), /OpenDriveMap$/);
console.log('mini-carla-wasm OK:', car.speed.toFixed(2), 'm/s after 3 s');

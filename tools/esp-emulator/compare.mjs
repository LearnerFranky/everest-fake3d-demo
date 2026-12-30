import {readFileSync} from "node:fs";
import {strict as assert} from "node:assert";

const assets = readFileSync(new URL("../../assets/everest_assets.bin", import.meta.url));
const input = Buffer.alloc(80);
async function setup(path) {
  const {instance: {exports: api}} = await WebAssembly.instantiate(readFileSync(path));
  api._initialize();
  const buf = api.allocate(assets.length);
  new Uint8Array(api.memory.buffer, buf, assets.length).set(assets);
  const descriptor = api.init(buf, assets.length);
  assert.ok(descriptor);
  return dt => {
    new Uint8Array(api.memory.buffer, descriptor, input.length).set(input);
    const start = performance.now();
    const addr = api.draw(dt, 1 / dt);
    return {pixels: Buffer.from(api.memory.buffer, addr, 360 * 360 * 2), ms: performance.now() - start};
  };
}

const previous = await setup(process.argv[2]);
const current = await setup(process.argv[3] || "build/emu/render.wasm");
let before = 0, after = 0;
for (let i = 0; i < 900; i++) {
  // frame.h, imu_pose_t and everest_weather_t. Exercise panorama, zoom, day/night and full tilt.
  input.writeFloatLE(15 * Math.cos(i * .17), 0);
  input.writeFloatLE(15 * Math.sin(i * .12), 4);
  input[20] = +(i % 300 >= 55);
  [-24.5, -38.2, 42, 64, i < 300 ? 275 : i % 360, .25].forEach((v, j) => input.writeFloatLE(v, 24 + 4*j));
  input.set([58, i < 300 ? 35 : i % 101, 71, +(i < 600 || i > 790)], 48);
  input.write("DEMO", 53);
  input.writeUInt32LE(+(i % 300 >= 120 && i % 300 < 215), 76);
  const dt = 1 / [60, 30, 75][Math.floor(i / 300)];
  const a = previous(dt), b = current(dt);
  assert.ok(a.pixels.equals(b.pixels), "Pixel mismatch in frame " + i);
  before += a.ms;
  after += b.ms;
}
console.log("900 identical RGB565 frames. Renderer ms before/after",before.toFixed(1),after.toFixed(1));

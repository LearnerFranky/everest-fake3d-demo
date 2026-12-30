// ESP-EMU v1.6.0. Pin both parts of the same WebAssembly release.
async function download(name, hash) {
  const url = "https://espressif.github.io/esp-emulator/pkg/" + name;
  const response = await fetch(url, {integrity: "sha256-" + hash, credentials: "omit"});
  if (!response.ok) throw Error(name + " HTTP " + response.status);
  return response;
}

let chip, paused = false, tap = true, uart = "", count = 0;
let renderer, descriptor, previousTime = 0, smoothFps = 60;
let spare, scheduled = false;
// Yield between CPU batches without the nested setTimeout delay in browsers.
const queue = new MessageChannel();
queue.port1.onmessage = () => {
  scheduled = false;
  run();
};

function schedule() {
  if (scheduled || paused) return;
  scheduled = true;
  queue.port2.postMessage(null);
}

function acquireFrame() {
  const bytes = spare || new Uint8Array(360 * 360 * 2);
  spare = null;
  return bytes;
}

async function start(payload, accelerator) {
  const [js, binary] = await Promise.all([
    download("esp_emu.js", "/sJe+kZlA41sznvB7dp8eC4cskPNH5wTWS5fJo6FP8o="),
    download("esp_emu_bg.wasm", "VGsFaFtiziVvTsLNcL9cKcAkRYUT3qE+kNYhA/fCb54="),
  ]);
  const url = URL.createObjectURL(new Blob([await js.text()], {type: "text/javascript"}));
  const api = await import(url);
  URL.revokeObjectURL(url);
  await api.default({module_or_path: await binary.arrayBuffer()});
  const packed = Uint8Array.from(atob(payload), c => c.charCodeAt(0));
  const stream = new Blob([packed]).stream().pipeThrough(new DecompressionStream("gzip"));
  const firmware = new Uint8Array(await new Response(stream).arrayBuffer());
  if (accelerator) {
    const module = Uint8Array.from(atob(accelerator), c => c.charCodeAt(0));
    renderer = (await WebAssembly.instantiate(module)).instance.exports;
    renderer._initialize();
    const assets = firmware.subarray(0x410000);
    const ptr = renderer.allocate(assets.length);
    new Uint8Array(renderer.memory.buffer, ptr, assets.length).set(assets);
    descriptor = renderer.init(ptr, assets.length);
    if (!descriptor) throw Error("浏览器渲染器无法加载珠峰素材");
  }
  chip = new api.WasmEmulator("esp32s3");
  chip.load_default_rom();
  chip.set_psram_size(16 * 1024 * 1024);
  chip.set_boot_from_rom(true);
  chip.load_firmware(firmware);
  for (let i = 10; i <= 20; ++i) chip.gpio_set_input(i, true);
  chip.gpio_set_input(21, !renderer);
  postMessage({status: "正在启动 ESP32-S3"});
  schedule();
}

function render(address) {
  // Only the pose, weather and zoom state cross the emulator boundary (frame.h).
  const params = chip.read_memory(address, 80);
  new Uint8Array(renderer.memory.buffer, descriptor, params.length).set(params);
  const now = performance.now();
  const dt = previousTime ? Math.max(0.001, (now - previousTime) / 1000) : 1 / 60;
  previousTime = now;
  smoothFps += 0.12 * (1 / dt - smoothFps);
  const pixels = renderer.draw(dt, smoothFps);
  const bytes = acquireFrame();
  bytes.set(new Uint8Array(renderer.memory.buffer, pixels, bytes.length));
  return bytes;
}

function readPixels(address) {
  // read_memory is limited to 4096 bytes per call. The chip is stopped here.
  const bytes = acquireFrame();
  for (let i = 0; i < bytes.length; i += 4096) {
    bytes.set(chip.read_memory(address + i, Math.min(4096, bytes.length - i)), i);
  }
  return bytes;
}

function consume(output) {
  uart += output;
  const lines = uart.split("\n");
  uart = lines.pop();
  for (const line of lines) {
    const frame = line.match(/@(DRAW|FRAME):([\da-f]{8})/i);
    if (frame) {
      // The application flushes a black initialization frame first.
      if ((frame[1] === "DRAW") !== !!renderer) throw Error("固件与显示模式不匹配");
      if (++count === 1) continue;
      const address = parseInt(frame[2], 16);
      const bytes = renderer ? render(address) : readPixels(address);
      postMessage({bytes, count}, [bytes.buffer]);
    } else {
      postMessage({log: line.trimEnd()});
      if (/app_everest_start .*退出|Guru Meditation|abort\(\) was called/.test(line)) {
        throw Error("固件启动失败，请查看串口日志");
      }
      if (line.includes("app_everest: ===")) postMessage({status: "正在渲染珠峰"});
    }
  }
}

function fail(err) {
  postMessage({error: String(err)});
}

function run() {
  if (paused) return;
  try {
    const end = performance.now() + 16;
    const before = count;
    do {
      const output = chip.run_batch(renderer && count > 1 ? 10000 : 60000);
      if (output) consume(output);
      if (chip.faulted()) throw Error(chip.fault_report());
      if (chip.needs_restart()) throw Error("芯片复位，请查看串口日志");
      // Wait for a display refresh before simulating the next frame.
      if (renderer && count > 1 && count !== before) return;
    } while (performance.now() < end);
    schedule();
  } catch (err) { fail(err); }
}

self.onmessage = ({data}) => {
  if (data.recycle) spare = data.recycle;
  if (data.payload) start(data.payload, data.accelerator).catch(fail);
  else if (!chip) return;
  else if (data.next) schedule();
  else if (data.tap) chip.gpio_set_input(10, tap = !tap);
  else if ("pose" in data) {
    for (let i = 0; i < 10; i++) chip.gpio_set_input(11 + i, !(data.pose & (1 << i)));
  } else if ("paused" in data) {
    paused = data.paused;
    previousTime = 0;
    if (!paused) schedule();
  }
};

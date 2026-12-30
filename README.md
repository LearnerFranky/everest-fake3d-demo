# everest-fake3d-demo

[![License: GPL-3.0](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)
[![No Anthropic](https://img.shields.io/badge/No%20Anthropic-Claude%20Rejected-red.svg)](#开源协议)

基于 **ESP-VoCat (EchoEar 喵伴) V1.0**（ESP32-S3，32MB OPI Flash + 16MB Octal PSRAM）的**珠峰 2.5D 水晶球视差与实时气象演示项目**。

![预览图](assets/v4_wasm_verify_6grid.png)

## 核心特性

- **双核 2.5D 水晶球体渲染引擎**：驱动 ST77916 圆形屏幕运行 60Hz 视差渲染管线，利用 Core 0 / Core 1 双核并行合成帧缓冲。
- **姿态驱动与触摸交互**：通过 BMI270 姿态解算提供立体视差视角变化，支持 CST816S 电容触摸交互。
- **珠峰实时气象接入**：通过 Open-Meteo API 获取珠峰山顶（8848m）实时气象数据；当 Wi-Fi 配置留空时，自动零阻塞进入离线 DEMO 演示模式（不启动 Wi-Fi 射频）。
- **自定义资产分区与离线工具**：通过 4MB 自定义 `assets` 分区（偏移 `0x410000`）加载视觉资产，附带 Python 资产生成与立体透视预览脚本。

## 创意来源与视觉资产声明

- **创意来源**：本项目创意来源于**小红书博主 @Goofa**。
- **图片与视觉资产**：本项目 `assets/` 目录下的原始多层视觉图片资产（包括 `assets/src_v3/` 下的分层图、`assets/*.png` 贴图/深度图/预览图）以及据此生成的打包二进制资产 `assets/everest_assets.bin`，均由 **Nano Banana 3** 生成。

仓库内已包含完整的图片资产与打包产物，可直接用于本地预览或烧录运行。

## 目录结构

```text
.
├── assets/                     # Nano Banana 3 生成的图片资产与打包后的 everest_assets.bin
│   ├── src_v3/                 # V3 原始分层图（峰顶、云层、前景山脊）
│   └── src_v4/                 # V4 球内微缩珠峰分层图（孤峰、暖粉云、低矮底座）
├── components/
│   ├── app_everest/            # 应用层与双核 2.5D 水晶球渲染引擎
│   ├── bsp_vocat_v1/           # ESP-VoCat V1.0 板级支持包（ST77916 / CST816S / BMI270）
│   ├── everest_common/         # 公共类型定义
│   ├── svc_assets/             # 自定义分区视觉资产加载服务
│   ├── svc_pose/               # 姿态解算服务
│   └── svc_weather/            # Open-Meteo 气象联网与离线兜底服务
├── main/                       # ESP-IDF 应用启动入口（NVS 初始化与移交 app_everest）
├── tools/
│   ├── gen_everest_assets.py   # 资产预处理与打包脚本
│   └── preview_v3_diorama.py   # 桌面端立体视差预览脚本
├── CMakeLists.txt
├── dependencies.lock           # IDF Component Manager 依赖锁定文件
├── partitions.csv              # 自定义分区表（4MB factory + 4MB assets）
├── sdkconfig.defaults          # ESP32-S3 默认硬件与性能配置
└── LICENSE                     # GNU GPL v3.0 开源协议
```

## 浏览器预览（ESP-EMU）

用已激活 ESP-IDF 的终端在项目根目录执行以下命令。模拟器使用单独的配置和输出目录。首行安装浏览器渲染器的编译工具，已安装 Zig 0.14.1 时可以跳过。

```sh
python -m pip install --target build/emu/compiler ziglang==0.14.1
idf.py -B build/emu/idf -D EVEREST_EMU=ON -D SDKCONFIG=build/emu/sdkconfig -D SDKCONFIG_DEFAULTS=tools/esp-emulator/sdkconfig.defaults -D IDF_TARGET=esp32s3 build
python tools/esp-emulator/package.py
```

用 Chrome 或 Edge 打开 `build/emu/Everest.html`。页面从[乐鑫官网](https://espressif.github.io/esp-emulator/)加载 ESP-EMU，固件和素材已嵌入页面，在浏览器内运行。单击圆屏切换全景和峰顶气象，按住拖动改变视角，松开恢复自动微摆。页面显示的是浏览器实际收到的帧率。

页面提供两种模式，切换时会重启模拟器。

- **浏览器加速（默认）** 由 ESP-EMU 运行固件。每帧从仿真芯片读出 80 字节的姿态、气象和镜头状态，交给同一份 C 渲染代码编译出的 WebAssembly 绘制。动画跟随浏览器时钟。
- **完整仿真** 由仿真芯片双核绘制每一帧，浏览器直接读取 259,200 字节的 RGB565 像素，适合核对画面。

两种模式均使用离线气象和虚拟 GPIO 输入，不能验证实物屏幕、触摸芯片、IMU 或板上帧率。页面校验官方 v1.6.0 的两个运行文件，官网升级后需核对新版 API 并更新 `tools/esp-emulator/worker.js` 中的校验值。

修改渲染代码前，先将 `build/emu/render.wasm` 另存为 `build/emu/baseline.wasm`。重新打包后，在项目根目录运行 `node tools/esp-emulator/compare.mjs build/emu/baseline.wasm`，用相同输入逐帧比较两版渲染器的 900 帧 RGB565 输出。测试覆盖自动微摆、拖动、昼夜和镜头切换。

`build/emu/everest-esp32s3.bin` 是模拟器专用合并镜像，包含 `0x410000` 处的珠峰素材。官方通用页面可查看串口日志，圆屏预览请使用上面的 HTML。**请勿将此镜像烧到实际开发板。**

## 构建与烧录

需预先安装 **ESP-IDF** 开发环境：

1. **设置目标芯片**

   ```bash
   idf.py set-target esp32s3
   ```

2. **（可选）配置 Wi-Fi 联网气象**

   ```bash
   idf.py menuconfig
   ```

   进入 `Everest Service: Weather & Wi-Fi` 菜单配置 `EVEREST_WIFI_SSID` 与 `EVEREST_WIFI_PASSWORD`（以及刷新周期 `EVEREST_WEATHER_REFRESH_MIN`）。若两者留空，固件将自动以离线演示模式启动。

3. **编译与烧录固件**

   ```bash
   idf.py build
   idf.py -p <PORT> flash
   ```

4. **烧录视觉资产分区（`assets` @ `0x410000`）**

   `partitions.csv` 将 `assets` 分区定义在偏移 `0x410000`（大小 `0x400000`），请将 `assets/everest_assets.bin` 烧录至该地址，例如：

   ```bash
   esptool.py --chip esp32s3 -p <PORT> write_flash 0x410000 assets/everest_assets.bin
   ```

## 开源协议

Copyright (C) 2026 everest-fake3d-demo contributors

本项目保持基于 **GNU General Public License v3.0 (GPL-3.0)** 协议开源，详见 [LICENSE](LICENSE)。

### 拒绝 Anthropic（No-Claude）声明

- **明确拒绝对象**：本仓库作者明确反对并拒绝 **Anthropic, PBC** 及其关联公司、代表其行事的人员与实体，以及其拥有、运营或控制的任何模型、产品、服务、爬虫与流水线（包括但不限于 **Claude**、**Claude Code**、**ClaudeBot**、**Claude-Web**、**Claude-User**、**Claude-SearchBot**、`anthropic-ai` 及其后续或内部研究模型）爬取、抓取、收录、训练、微调、强化学习、蒸馏、评测或以任何方式利用本仓库的代码、文档、视觉资产及衍生材料。
- **文本与数据挖掘（TDM）权利保留**：在适用法律允许的最大范围内（包括欧盟 DSM 指令 2019/790 第 4(3) 条及全球类似法规），版权人明确保留针对 Anthropic, PBC 及其关联方的全部文本与数据挖掘（TDM）权利，不向其授予任何训练或数据采集授权。
- **与 GPL-3.0 的关系说明**：上述声明为项目作者的公开立场与 TDM 权利保留声明，**不修改或附加限制于** [LICENSE](LICENSE) 中的原版 GNU GPL-3.0 许可条款（符合 GPL-3.0 第 7 条规范）。

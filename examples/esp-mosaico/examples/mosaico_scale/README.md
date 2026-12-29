# mosaico_scale — ESP-Mosaico V1.2 称重设备

三合一录制菜谱项目的称重设备固件，目标硬件为 **ESP-Mosaico V1.2**（ESP32-S31）+ HX711 称重套装。

## 当前状态（工程骨架）

`main/main.c` 仅完成板级初始化验证：

1. 通过 BSP 读取 eFuse 识别板卡版本（v1.0 / v1.2）
2. 初始化板级电源控制
3. 拉低 GPIO60 打开扩展槽 `VCC_3V3`，为后续 HX711 模块供电
4. 每 5 秒打印一次运行日志

HX711 驱动、称重校准、BLE 服务等尚未实现，方案见 `recipe_p4x` 文档：
`/home/jcy/workspace/recipe_p4x/docs/mosaico-scale-plan.md`。

## 目录结构

```text
mosaico_scale/
├── CMakeLists.txt
├── sdkconfig.defaults
├── main/
│   ├── CMakeLists.txt
│   ├── idf_component.yml   # 依赖 esp-mosaico-bsp（本地路径）
│   └── main.c
└── README.md
```

## 开发环境

- ESP-IDF **v6.2.0**（`/home/jcy/esp/esp-idf-v6.2`，目标 `esp32s31`）
- BSP 仓库：`/home/jcy/workspace/esp-mosaico-bsp`（与 `esp-dev-kits` 同级）
- 切换环境（`~/.bashrc` 中已定义）：

```bash
idf62
cd /home/jcy/workspace/esp-dev-kits/examples/esp-mosaico/examples/mosaico_scale
idf.py --preview set-target esp32s31
idf.py build
```

烧录与查看日志（板子连上 USB 后）：

```bash
idf.py -p /dev/ttyACM0 flash monitor
```

> `build/`、`managed_components/`、`sdkconfig`、`dependencies.lock` 均由仓库 `.gitignore` 忽略，不提交。

## 后续待办

- [ ] HX711 驱动：GPIO48(DOUT) / GPIO53(SCK) 示例接线，25 个脉冲时序、通道 A 增益 128
- [ ] 零点/去皮、两点校准、滤波稳定判定、NVS 保存校准参数
- [ ] 本地 480×480 触摸屏 UI
- [ ] BLE 协议（标准 WSS 0x181D/0x2A9D 或自定义 GATT Notify，待拍板）

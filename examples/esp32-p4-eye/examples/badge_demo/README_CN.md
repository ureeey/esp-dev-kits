# 电子吧唧 Demo（ESP32-P4X-EYE）

全新独立 demo：只使用 **屏幕、三个按键 + 滚轮编码器、BLE（C6 esp-hosted）、NVS**。
不初始化摄像头、SD 卡、WiFi、音频、温度传感器。

## 编译与烧录

```bash
source /home/jcy/esp/esp-idf-v5.5/export.sh
cd /home/jcy/workspace/esp-dev-kits/examples/esp32-p4-eye/examples/badge_demo
idf.py build
idf.py flash monitor -p /dev/ttyACM0
```

## 按键与界面

硬件映射（与 factory_demo 一致）：

| 操作 | GPIO |
|---|---|
| 菜单键 MENU | GPIO3 (`BSP_BUTTON_1`) |
| 上键 UP | GPIO4 (`BSP_BUTTON_2`) |
| 下键 DOWN | GPIO5 (`BSP_BUTTON_3`) |
| 滚轮按压 | GPIO2 (`BSP_BUTTON_ED`) |
| 滚轮旋转 | GPIO48 / GPIO47 |

### 1. 主界面（电子吧唧）

- 全屏展示 5 张内嵌静态图片，滚动切换；底部叠加半透明状态条（不显示页码）
- 底部状态条从左到右：
  1. **BLE 图标**：已连接显示正常蓝牙图标；未连接显示带红色斜杠的图标
  2. **系统运行时长 `MM:SS`**：分钟最多 99，固定字符格子防止宽度抖动
  3. **电池电压 `x.yV`**：低于 3.6V 时变红色（ADC2_CH0 / GPIO49，1 秒更新）
- 滚轮左右循环切换 5 张图片
- MENU → 已连接设备控制页
- UP → 蓝牙扫描与配对页
- DOWN → 蓝牙设备删除页
- 按压滚轮：无动作

### 2. 已连接设备控制页

- 第二行大字号显示当前设备名称（20 px，超长按宽度省略），未连接时显示“未连接设备”
- 右上角显示 `当前编号/已保存总数`（例如 `1/2`）；没有当前设备时显示 `0/总数`
- MENU：返回主界面
- UP：发送控制指令 1（单字节 `0x01`）
- DOWN：发送控制指令 2（单字节 `0x02`）
- 按压滚轮：发送控制指令 3（单字节 `0x03`）
- 滚轮旋转（拨动滚轮）：在已保存设备之间循环切换并自动断开旧设备、连接新设备（≤1 台时无动作）
- 底部固定状态栏统一显示连接状态和发送反馈（无弹窗）；连接中显示“连接中”并循环显示 1~3 个点（位置固定不抖动）

> 按摩椅 BLE GATT 协议：
> - 服务 UUID：`0000fe70-0000-1000-8000-00805f9b34fb`（16-bit `0xFE70`）
> - 写特征 UUID：`00000001-0000-1000-8000-00805f9b34fb`，属性 `WRITE NO RESPONSE`
> - 通知特征 UUID：`00000002-0000-1000-8000-00805f9b34fb`，属性 `NOTIFY`，描述符 CCCD `00002902-...`
> - 指令：向写特征写单字节 `0x01` / `0x02` / `0x03`
> - 反馈：向 CCCD 写 `01 00` 开启通知后，通知特征返回 `0x01` 成功、`0x00` 失败
>
> 连接成功后按上述 UUID 精确发现服务/特征/CCCD，写入 CCCD 开启通知成功后才认为 GATT 就绪；
> 缺少服务、特征或 CCCD，或者开启通知失败时打印 GATT 表并显示“设备服务不可用”。
> 指令使用 Write Without Response 写入；发送后在独立 **5 秒超时** 内等待通知反馈：
> 收到 `0x01` 显示“指令N 成功”，收到 `0x00`、超时或等待期间断线显示“指令N 失败”，
> 本地写入调用失败显示“指令N 发送失败”。超时不会断开连接。
> 通知可能一次或多次返回：每次通知都会记录 `notify rx` 原始数据；一条命令以第一个合法的
> `0x00/0x01` 通知定结果，后续重复/多余通知只记日志丢弃，不会重复触发 UI 反馈；
> 无命令等待时收到的通知（例如刚开启通知时的初始通知）也会忽略，并带短暂静默窗口避免串扰下一条命令。
> 等待通知期间状态栏持续显示“指令N 发送中...”。
> 可用 `ble gatt` 查看最近一次发现的 Service/Characteristic/Descriptor 表及所选句柄。

### 3. 蓝牙扫描与配对页

- 进入后持续扫描（离开页面或连接时停止），结果实时刷新
- 滚轮或 UP/DOWN 键切换选中设备，按压滚轮连接/配对
- 列表为空时按压滚轮可重新开始扫描
- MENU：取消并返回主界面
- 配对成功：保存到 NVS、设为当前设备，底部显示“已配对：XXX”，1.5 秒后回主界面
- 连接中底部同样显示“连接中”+ 循环点动画
- 失败：底部显示“连接失败，请重试”
- 连接过程中按 MENU 退回主界面会取消本次配对尝试；重新进入扫描页会取消残留连接并立即重新扫描
- 设备名称支持中文（GB2312 常用字库）
- 扫描列表过滤：无名称为空（否则显示 MAC）或名称为 `N/A` 的设备，以及以 `N`/`M` 开头且长度 ≥20 的杂乱长名称设备

### 4. 删除已配对设备页

- 显示 NVS 中已保存的配对设备（最多 5 台，当前设备带“当前 ”标记）
- 滚轮或 UP/DOWN 键选择，按压滚轮删除（当前设备会先断开连接）
- MENU：返回主界面
- 底部状态栏显示“已删除：XXX”

## 串口 Console

USB 串口（`/dev/ttyACM0`）启动后出现 `badge>` 提示符，输入 `help` 查看命令：

| 命令 | 说明 |
|---|---|
| `help` | 列出所有命令 |
| `version` / `restart` / `free` / `tasks` | 版本、重启、内存、任务列表 |
| `batt` | 立即采样并打印电池电压（3 位小数 + ADC 原始值） |
| `log_level <tag\|*> <N\|E\|W\|I\|D\|V>` | 动态调整日志级别 |
| `ble` / `ble status` | BLE 状态、GATT/通知状态、待反馈命令、最近指令反馈、已连接设备、已配对列表、扫描结果 |
| `ble scan [secs]` | 扫描指定秒数并打印结果（默认 5 秒） |
| `ble list` | 打印当前扫描结果 |
| `ble paired` | 打印已配对设备 |
| `ble connect <n>` | 连接扫描结果第 n 台（1 起始），等待结果 |
| `ble delete <n>` | 删除已配对列表第 n 台（1 起始） |
| `ble gatt` | 打印最近一次发现的 GATT Service/Characteristic/Descriptor 表到日志 |
| `ble cmd <1\|2\|3>` | 发送控制命令（单字节 0x01/0x02/0x03，等待通知反馈） |
| `key <menu\|up\|down\|press>` | 模拟按键 |
| `wheel <up\|down>` | 模拟滚轮旋转（up=上一项/上，down=下一项/下） |

Console 任务使用 PSRAM 栈（8KB）；同时 LVGL 任务栈提升到 8KB、esp_timer 任务栈提升到 8KB。

BLE worker 任务（PSRAM 8KB）统一执行扫描/连接/自动重连等 NimBLE 调用；连接流程带看门狗：若 NimBLE 长时间未上报连接结果或取消结果，worker 会重试取消并恢复，避免界面卡在“扫描中”。

### 自动重连

开机后在后台自动连接保存的“当前设备”，失败每 5 秒重试；扫描页打开期间暂停自动重连。

## 已知待办

- 仅电池供电时，开机 BLE 仍在启动阶段就进入设备控制页有概率重启；开机等几秒再进入正常。目前怀疑是启动阶段瞬时功耗/供电余量不足，待进一步抓 `Reset reason` / 电源波形确认。

## 中文字号与字库

全部为 LVGL 位图字体（4bpp、不压缩、不预滤波），由 `lv_font_conv` 生成在 `main/fonts/`，通过 `main/CMakeLists.txt` 通配编译：

| 字体文件 | 字号 / line_height | 字符范围 | 使用位置 |
|---|---|---|---|
| `lv_font_zh_16.c` | 16 px / 18 px | Montserrat ASCII (`0x20-0x7E`) + DroidSansFallback GB2312 全集及常用符号（约 7191 字形） | 除设备名和页面标题外的所有正文：控制页提示与状态栏、扫描/删除页列表与状态栏、主界面底部状态条（时长/电压） |
| `lv_font_zh_20.c` | 20 px / 23 px | 同上：ASCII + GB2312 全集及常用符号（约 7191 字形） | 控制页第二行设备名称（超长按 20 px 实际宽度省略） |
| `lv_font_zh_24.c` | 24 px / 26 px | Montserrat ASCII + 标题专用中文子集（约 150 字，不含完整汉字集） | 页面标题（设备控制、蓝牙扫描配对、删除配对设备），不能用于动态设备名 |
| `lv_font_ble_icon.c` | 20 px / 21 px | FontAwesome5 `U+F294` 单个蓝牙图标 | 主界面底部状态条 BLE 图标 |

说明：

- 16 px 与 20 px 字库覆盖常用中文和 ASCII；GB2312 之外的生僻字、Emoji、韩文等不在字库内，会显示空白/缺字。
- 20 px 字库 bitmap 索引约 124 万，超过 LVGL 默认 20-bit 索引上限（1 MB），因此 `sdkconfig.defaults` 已开启 `CONFIG_LV_FONT_FMT_TXT_LARGE=y`。
- 20 px 字库使固件约 3.84 MB，10 MB app 分区剩余约 62%。
- 文本超长省略使用 `ui_ellipsize_font()` 按对应字体的真实像素宽度截断，不会切断 UTF-8 多字节字符。

## 目录结构

- `main/main.c`：初始化 NVS、显示、UI、BLE、按键，点亮背光
- `main/app/app_ui.c/.h`：四页 LVGL 界面、底部状态栏、100 ms 状态轮询
- `main/app/app_ble_ctrl.c/.h`：BLE 扫描/连接/配对/自动重连/NVS/按摩椅 GATT 指令与通知反馈
- `main/app/app_control.c/.h`：按键与编码器
- `main/app/app_console.c/.h`：USB-Serial/JTAG 串口 Console（PSRAM 栈）
- `main/images/`：5 张 240×240 RGB565 吧唧图片（C 数组）
- `main/fonts/`：16 px 中文（GB2312 常用字）+ ASCII；20 px 设备名称全字库；24 px 标题子集字体
  （20 px 字库 bitmap 超过 20-bit 索引上限，`sdkconfig.defaults` 已开启 `CONFIG_LV_FONT_FMT_TXT_LARGE=y`）

## 图片素材说明

`assets/` 中保留了 5 张源图片，分别对应：吉伊卡哇、小八、乌萨奇、露比、卡皮巴拉。
图片来自网络搜索（仅用于本地 demo 展示）；如需公开发布/商用，请替换为有授权的素材。

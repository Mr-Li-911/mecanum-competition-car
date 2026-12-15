# 第三方组件

仓库根目录的 GPL-3.0-only 用于本项目原创部分。下列组件保留各自的许可文件及源码头声明。

| 本地目录 | 上游 | 许可文件 |
|---|---|---|
| `firmware/f407_4motor/cmsis/core` | [Arm CMSIS Core](https://github.com/ARM-software/CMSIS_5) | [Apache-2.0](firmware/f407_4motor/cmsis/core/LICENSE) |
| `firmware/f407_4motor/cmsis/device` | [STMicroelectronics CMSIS Device F4](https://github.com/STMicroelectronics/cmsis-device-f4) | [Apache-2.0](firmware/f407_4motor/cmsis/device/LICENSE.md) |
| `esp32/qr_bridge/vendor/esp32-camera` | [Espressif esp32-camera](https://github.com/espressif/esp32-camera) | [Apache-2.0](esp32/qr_bridge/vendor/esp32-camera/LICENSE) 及各文件内的原始声明 |
| `esp32/qr_bridge/vendor/esp_jpeg` | [Espressif esp_jpeg 1.3.2](https://github.com/espressif/idf-extra-components/tree/1a02bef72a701d4d4d35865c7f006d41e6571da8/esp_jpeg) | [Apache-2.0](esp32/qr_bridge/vendor/esp_jpeg/LICENSE) 及 tjpgd 文件内的声明 |
| `esp32/qr_bridge/components/quirc` | [Daniel Beer, quirc 1.2](https://github.com/dlbeer/quirc/tree/542848dd6b9b0eaa9587bbf25b9bc67bd8a71fca) | [ISC](esp32/qr_bridge/components/quirc/LICENSE) |

仓库仅收录上述组件中构建所需的源文件、配置和授权说明。ESP-IDF、Arm GNU Toolchain、Python 软件包由使用者在本机安装。

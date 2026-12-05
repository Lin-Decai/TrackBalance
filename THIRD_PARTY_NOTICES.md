# Third-party components

- [STM32F1 HAL](firmware/Drivers/STM32F1xx_HAL_Driver/LICENSE.txt), STMicroelectronics.
- [CMSIS](firmware/Drivers/CMSIS/LICENSE.txt) and [STM32F1 device support](firmware/Drivers/CMSIS/Device/ST/STM32F1xx/LICENSE.txt), with their upstream license notices.
- [Bluetooth console components](tools/BluetoothConsole/LICENSE), with the included copyright and MIT notice.

The root [MIT license](LICENSE) applies to project-owned source and software documentation. Third-party components retain their existing licenses and notices. Photographs, competition records, and telemetry are outside the software license.


## 设计参考与致谢

`Drivers/` 保留 ST 和 ARM 组件及其许可。平衡控制参考江协科技平衡车教程。光电控制参考 TAOtao-66-hub/stm32-pd-line-follower 及《让小车沿线转得顺：循迹位置环 PID》，按本车的硬件和符号约定实现。网页控制台及早期 `STATUS`、`PID` 接口由同学提供。控制台组件版权与许可见 [LICENSE](tools/BluetoothConsole/LICENSE)。

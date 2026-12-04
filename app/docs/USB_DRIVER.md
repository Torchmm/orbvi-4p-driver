# ORBVI Windows USB driver

## 连接失败：Code 28 / 找不到路径 / Win32 error 8

2026-12-04 实机只读检查确认，当前板卡的 Windows 接口如下。接口号仅对应此时的固件，其他固件应重新按兼容 ID 确认。

| 名称 | 接口 | 当前/所需驱动 | 操作 |
| --- | --- | --- | --- |
| X5 Custom Bulk | `VID_3652&PID_1056&MI_02`，`ff/58/35` | 本次检测为无驱动、Code 28；需要 WinUSB | 仅为此接口安装 WinUSB |
| ADB Interface | `MI_03`，`ff/42/01` | WINUSB | 保留 |
| ORBVI UVC Raw | `MI_00`，`0e/03/00` | usbvideo | 保留 |
| USB Composite Device | 无 MI 后缀 | usbccgp | 保留 |

为当前数据接口安装驱动：

1. 关闭上位机。从 [Zadig 官方网站](https://zadig.akeo.ie/) 获取程序，以管理员权限运行。
2. 在 `Options → List All Devices` 列出接口，选择 **X5 Custom Bulk (Interface 2)**。核对 USB ID 为 **3652 / 1056 / 02**，对应设备管理器硬件 ID `USB\VID_3652&PID_1056&MI_02`。
3. 目标驱动选择 **WinUSB**，点击 **Install Driver**。保留默认的签名/目录生成选项，不需要关闭系统驱动签名强制。
4. 结束后重新插拔板卡，在上位机点击“刷新”。真实数据项就绪后“连接”才可点击；连接成功仍为空闲，需要手动开始采集。
5. 安装后仍未就绪时运行下方只读报告，检查 MI_02 的 Service 是否为 WINUSB、ProblemCode 是否为 0，以及 DeviceInterfaceGUIDs 是否已注册。只安装 ADB 的 WinUSB 不会给数据接口安装驱动。

Zadig 的操作、接口 ID 显示和驱动选择见 [官方使用说明](https://github.com/pbatard/libwdi/wiki/Zadig)。上位机与下方报告脚本不会安装驱动或修改注册表。

```powershell
# 在仓库根目录运行；发布包中也含 tools/diagnose_usb.ps1。
powershell -ExecutionPolicy Bypass -File .\app\tools\diagnose_usb.ps1
```

旧版本曾把“未就绪”的 PnP 实例 ID 当成文件路径连接，导致 Win32 error 3。新版已在界面和传输入口拒绝此操作。旧枚举还会对复合父设备调用 WinUsb_Initialize，可能显示 Win32 error 8；新版仅对已绑定 WINUSB 的 ff/58/35 子接口执行初始化。若真实数据子接口仍返回 error 8，应保留完整错误、驱动信息和 USB 描述符继续排查，不能仅凭该码判定为驱动缺失。

The native application uses the Windows SDK WinUSB and SetupAPI APIs. It does
not need Qt, libusb, a libusb DLL, or .NET. WinUSB is supplied with Windows.
The application only reads driver configuration; it never installs a driver,
edits the registry, or rebinds an interface.

Supported hardware IDs are `USB\VID_3652&PID_1056` and
`USB\VID_3652&PID_1055`. The capture function is identified by its USB interface
descriptor: class **ff**, subclass **58**, protocol **35**, with exactly one bulk
IN and one bulk OUT endpoint. Endpoint addresses are discovered, not hardcoded.

## Install on the vendor function only

1. Find the ORBVI USB device in Device Manager. On a composite device, inspect
   its individual functions and their **Details → Compatible Ids** property.
2. Select the function whose compatible ID is
   `USB\Class_ff&SubClass_58&Prot_35`. Its hardware ID normally includes an
   `&MI_nn` suffix. The interface number may differ between gadget builds.
3. Install a trusted, appropriately signed WinUSB driver package for that exact
   function. The INF must match its full hardware ID, including `&MI_nn`, and
   register a device interface GUID. A firmware-provided Microsoft OS descriptor
   may instead arrange automatic WinUSB installation and GUID registration.
4. Unplug and reconnect, then refresh the application's device list.

Keep the USB composite parent (`usbccgp`) and the ADB interface driver intact.
ADB usually has class/subclass/protocol `ff/42/01`; it is not a capture
interface. Do not apply a WinUSB driver to the entire composite device to make
the application connect. An attempt to initialize a generic composite-parent
path as WinUSB is expected to fail.

## Device interface GUID discovery

The app enumerates present ORBVI USB devnodes through SetupAPI, opens each
hardware key using `SetupDiOpenDevRegKey`, and reads `DeviceInterfaceGUIDs`
(`REG_MULTI_SZ`) or `DeviceInterfaceGUID` (`REG_SZ`) from both the hardware key
and its `Device Parameters` subkey. It then enumerates the registered GUIDs and
also enumerates the standard `GUID_DEVINTERFACE_USB_DEVICE` interface class.
Before any WinUSB initialization, the owning PnP function must identify ff/58/35
and have WINUSB as its driver service; parent/ADB/UVC paths are skipped. Custom
driver GUIDs therefore work without recompiling the app.

If the vendor function is visible in Device Manager but the app reports
**WinUSB unavailable**, check both its driver and the driver's GUID
registration. Installing WinUSB without registering the device interface GUID
can leave the function inaccessible to user applications. Have the driver
package or firmware corrected; this app does not invent a GUID or write one
to the registry. Close other capture programs if Windows reports access denied
or a sharing violation. A diagnostic-only row contains the actual PnP instance
ID and is not a connectable USB interface path.

## I/O and acceptance checks

The transport opens with `FILE_FLAG_OVERLAPPED`, validates the actual device and
interface descriptors, and queues four ordered IN transfers, each up to
512 KiB and aligned to the endpoint packet size and the driver transfer limit.
Where supported it enables WinUSB RAW_IO. Read requests have no transfer
timeout; an idle board before START remains connected. OUT requests are
serialized, have a 2.5-second completion timeout, and report partial delivery
as an error. Waiting for another sender is also limited to 2.5 seconds.
Cancellation is drained before freeing buffers or handles, and close joins
the receiver. Received bytes are valid for the duration of the callback only.
Callbacks must post work to the owning thread and must never call `close()`.

The native tests cover VID/PID boundaries, disconnected sends, failed opens,
real enumeration, and repeated close without changing driver bindings. They do
not prove live throughput or unplug handling. Hardware acceptance must verify:

- Only the ff/58/35 function becomes ready, while ADB continues to work.
- START, parameter commands, KEEPALIVE and STOP work on the actual board.
- A pause without payload does not generate a disconnect notification.
- Long captures retain packet order and protocol integrity at the target rate.
- Unplug during receive or OUT produces a useful error and clean teardown.
- Repeated connect/stop/close/reconnect leaves no pending requests or threads.

Microsoft references:

- [WinUSB installation and interface GUID registration](https://learn.microsoft.com/en-us/windows-hardware/drivers/usbcon/winusb-installation)
- [WinUsb_Initialize](https://learn.microsoft.com/en-us/windows/win32/api/winusb/nf-winusb-winusb_initialize)
- [WinUSB pipe policies](https://learn.microsoft.com/en-us/windows-hardware/drivers/usbcon/winusb-functions-for-pipe-policy-modification)
- [WinUsb_GetOverlappedResult](https://learn.microsoft.com/en-us/windows/win32/api/winusb/nf-winusb-winusb_getoverlappedresult)
- [CancelIoEx and cancellation lifetime](https://learn.microsoft.com/en-us/windows/win32/api/ioapiset/nf-ioapiset-cancelioex)

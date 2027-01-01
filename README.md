# nulz-gsusb

Pure-Python `pyusb` driver for `gs_usb` / `candleLight` USB-CAN adapters (CANable, candleLight, and compatible `1D50:606F` / clone boards) plus hardware ISO 15765-2 (ISO-TP) transport support.

Designed to replace `gs-usb` + `python-can`'s `gs_usb` backend without runtime monkey-patches and without `libusb_reset_device()` calls that wedge macOS USB / VirtualHere (`AppleUSBUserHCI`) ports.

## Features

- **Native `pyusb` CAN bus (`NativeGsUsbBus`):**
  - Clean channel initialization via `GS_USB_BREQ_HOST_FORMAT` + `GS_USB_BREQ_MODE(RESET)` and exact CiA/bxCAN bit timing computed from `GS_USB_BREQ_BT_CONST`.
  - Read-only `GS_USB_BREQ_BT_CONST` liveness probing so opening `channel > 0` never resets non-target active adapters.
  - Opt-in adaptive Bulk IN frame batching (`GS_CAN_FEATURE_BATCH_RX`, bit 24) with transparent single-frame fallback on stock `candleLight_fw`.
  - macOS `EP0` hard-timeout watchdog (`UsbControlTransferHungError`) with safe handle abandonment (no `libusb_close` UAF on hung threads).
  - macOS `SET_INTERFACE(0, 0)` recovery on startup and after idle `EP1 IN` timeouts, serialized with `EP2 OUT` writes.
  - Public `usb_dev` and `clear_rx_queue()` hooks for hardware ISO-TP handoff.
- **Hardware ISO 15765-2 transport (`CandleLightIsoTpTransport`):**
  - Auto-detects `GS_USB_BREQ_ISOTP_INFO` (`0x50`) on patched `candleLight_fw` (`0x50..0x52`) and offloads `FF`/`CF`/`FC` turnarounds onto the adapter MCU.
  - Supports standalone ownership (`manage_bus=True`) or borrowing an open `NativeGsUsbBus` (`manage_bus=False`, `extract_gs_usb_device_from_python_can`).

## Companion firmware

- [`irudoy/candleLight_fw`](https://github.com/irudoy/candleLight_fw) (`master` branch) adds `canable_f072`, hardware ISO-TP (`0x50..0x52`), `GS_CAN_FEATURE_BATCH_RX`, and USB/bxCAN deadlock fixes while remaining 100% compatible with stock `gs_usb` hosts.

## Usage

```python
from nulz_gsusb import NativeGsUsbBus

with NativeGsUsbBus(channel="0", bitrate=500_000) as bus:
    bus.send_frame(0x7DF, b"\x02\x01\x00\x00\x00\x00\x00\x00")
    frame = bus.recv(timeout=0.5)
```

Hardware ISO-TP (when supported by adapter firmware):

```python
from nulz_gsusb import try_open_candlelight_isotp_transport

transport = try_open_candlelight_isotp_transport(
    channel="0", bitrate=500_000, tx_id=0x7E0, rx_id=0x7E8
)
if transport is not None:
    with transport:
        resp = transport.request(b"\x10\xc0", timeout_s=1.0)
```

## Support

`nulz-gsusb` is developed and maintained independently. If it helps your project, you can support ongoing development at [nulz.org/support](https://nulz.org/support/?from=gs-usb).

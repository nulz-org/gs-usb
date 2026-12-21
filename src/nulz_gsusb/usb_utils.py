"""Shared USB helpers, constants, and bit-timing math for ``gs_usb`` / ``candleLight``."""

from __future__ import annotations

import logging
import struct
import sys
import threading
from typing import Any, Callable, Protocol, runtime_checkable

from nulz_gsusb.errors import GsUsbError, UsbControlTransferHungError

logger = logging.getLogger("nulz_gsusb")

_LIBUSB_PATCH_LOCK = threading.Lock()

# Standard gs_usb / candleLight USB VID:PID pairs.
GS_USB_VID_PIDS: tuple[tuple[int, int], ...] = (
    (0x1D50, 0x606F),  # candleLight / CANable / Geschwister Schneider
    (0x1209, 0x2323),  # InterBiometrics / CES CANext
    (0x1CD2, 0x606F),  # CANalyst-II / candleLight clones
    (0x16D0, 0x10B8),  # BudgetCAN / candleLight clones
)

GS_USB_ENDPOINT_IN = 0x81
GS_USB_ENDPOINT_OUT = 0x02

USB_REQ_VENDOR_IFACE_OUT = 0x41  # DIR_OUT | TYPE_VENDOR | RECIP_INTERFACE
USB_REQ_VENDOR_IFACE_IN = 0xC1   # DIR_IN  | TYPE_VENDOR | RECIP_INTERFACE

GS_USB_BREQ_HOST_FORMAT = 0x00
GS_USB_BREQ_BITTIMING = 0x01
GS_USB_BREQ_MODE = 0x02
GS_USB_BREQ_BT_CONST = 0x04

GS_CAN_MODE_RESET = 0
GS_CAN_MODE_START = 1

GS_CAN_MODE_NORMAL = 0
GS_CAN_MODE_LOOP_BACK = 1 << 1
GS_CAN_MODE_HW_TIMESTAMP = 1 << 4
GS_CAN_FEATURE_PAD_PKTS_TO_MAX_PKT_SIZE = 1 << 7
GS_CAN_FEATURE_BATCH_RX = 1 << 24

GS_USB_NONE_ECHO_ID = 0xFFFFFFFF
GS_USB_BATCH_RX_READ_SIZE = 512

CAN_EFF_FLAG = 0x80000000
CAN_RTR_FLAG = 0x40000000
CAN_ERR_FLAG = 0x20000000
CAN_EFF_MASK = 0x1FFFFFFF
CAN_SFF_MASK = 0x000007FF

HOST_FORMAT_STRUCT = struct.Struct("<I")
BITTIMING_STRUCT = struct.Struct("<5I")
MODE_STRUCT = struct.Struct("<II")
BT_CONST_STRUCT = struct.Struct("<10I")
FRAME_NO_TS_STRUCT = struct.Struct("<IIBBBB8s")
FRAME_TS_STRUCT = struct.Struct("<IIBBBB8sI")


@runtime_checkable
class UsbDeviceLike(Protocol):
    """Minimal subset of ``usb.core.Device`` required by ``nulz_gsusb``."""

    def ctrl_transfer(
        self,
        bmRequestType: int,
        bRequest: int,
        wValue: int = 0,
        wIndex: int = 0,
        data_or_wLength: Any = None,
        timeout: int | None = None,
    ) -> Any: ...

    def write(self, endpoint: int, data: bytes, timeout: int | None = None) -> int: ...

    def read(self, endpoint: int, size_or_buffer: int, timeout: int | None = None) -> Any: ...


def ensure_pyusb_libusb_backend() -> bool:
    """Wire bundled ``libusb_package`` into ``pyusb``'s ``libusb1`` backend when installed."""
    with _LIBUSB_PATCH_LOCK:
        try:
            import libusb_package
            import usb.backend.libusb1 as libusb1
        except Exception:
            return False

        if getattr(libusb1.get_backend, "_nulz_libusb_package_patched", False):
            return True

        orig_get_backend = libusb1.get_backend

        def _wrapped_get_backend(find_library: Any = None) -> Any:
            if find_library is None:
                try:
                    backend = orig_get_backend(find_library=libusb_package.find_library)
                except Exception:
                    backend = None
                if backend is not None:
                    return backend
            return orig_get_backend(find_library=find_library)

        _wrapped_get_backend._nulz_libusb_package_patched = True  # type: ignore[attr-defined]
        libusb1.get_backend = _wrapped_get_backend  # type: ignore[assignment]
        return True


def format_usb_dev_addr(dev: Any) -> str:
    """Return ``"<bus>:<address>"`` when available, otherwise ``"unknown"``."""
    bus = getattr(dev, "bus", None)
    addr = getattr(dev, "address", None)
    if bus is not None and addr is not None:
        return f"{int(bus)}:{int(addr)}"
    return "unknown"


def is_usb_timeout_exc(exc: Exception) -> bool:
    if isinstance(exc, (TypeError, ValueError, AttributeError, KeyError)):
        return False
    if isinstance(exc, TimeoutError):
        return True
    errno = getattr(exc, "errno", None)
    if errno in (60, 110):  # ETIMEDOUT on macOS (60) and Linux (110)
        return True
    if getattr(exc, "backend_error_code", None) == -7:  # LIBUSB_ERROR_TIMEOUT
        return True
    return "timed out" in str(exc).lower()


def is_usb_disconnect_exc(exc: Exception) -> bool:
    errno = getattr(exc, "errno", None)
    if errno in (6, 19):  # ENXIO / ENODEV
        return True
    if getattr(exc, "backend_error_code", None) == -4:  # LIBUSB_ERROR_NO_DEVICE
        return True
    text = str(exc).lower()
    return "no such device" in text or "disconnected" in text


def is_usb_busy_exc(exc: Exception) -> bool:
    errno = getattr(exc, "errno", None)
    if errno == 16:  # EBUSY
        return True
    if getattr(exc, "backend_error_code", None) == -6:  # LIBUSB_ERROR_BUSY
        return True
    text = str(exc).lower()
    return "resource busy" in text or "busy" in text


def run_with_hard_timeout(
    fn: Callable[[], Any],
    *,
    hard_timeout_s: float,
    desc: str,
) -> Any:
    """Run ``fn`` on a daemon thread and raise ``UsbControlTransferHungError`` if it stalls."""
    done = threading.Event()
    result_box: list[Any] = []
    exc_box: list[BaseException] = []

    def _worker() -> None:
        try:
            result_box.append(fn())
        except BaseException as exc:  # noqa: BLE001
            exc_box.append(exc)
        finally:
            done.set()

    worker = threading.Thread(target=_worker, name="nulz-gsusb-ep0-watchdog", daemon=True)
    worker.start()
    if not done.wait(max(0.05, float(hard_timeout_s))):
        raise UsbControlTransferHungError(
            f"{desc} did not complete within {hard_timeout_s:.1f}s "
            "(unresponsive macOS USB handle or stale virtual port; reconnect the adapter or restart the USB bridge)"
        )
    if exc_box:
        raise exc_box[0]
    return result_box[0]


def ctrl_transfer_bounded(
    usb_dev: Any,
    bm_request_type: int,
    b_request: int,
    w_value: int,
    w_index: int,
    data_or_wlength: Any,
    *,
    timeout_ms: int = 500,
    hard_timeout_s: float | None = None,
) -> Any:
    """Invoke ``ctrl_transfer`` with an OS-independent watchdog on macOS."""
    eff_timeout_ms = int(timeout_ms)
    if hard_timeout_s is None and sys.platform != "darwin":
        return usb_dev.ctrl_transfer(
            bm_request_type,
            b_request,
            w_value,
            w_index,
            data_or_wlength,
            timeout=eff_timeout_ms,
        )
    eff_hard_s = (
        float(hard_timeout_s)
        if hard_timeout_s is not None
        else max(1.5, (eff_timeout_ms / 1000.0) + 1.0)
    )
    return run_with_hard_timeout(
        lambda: usb_dev.ctrl_transfer(
            bm_request_type,
            b_request,
            w_value,
            w_index,
            data_or_wlength,
            timeout=eff_timeout_ms,
        ),
        hard_timeout_s=eff_hard_s,
        desc=(
            f"USB EP0 ctrl_transfer(0x{bm_request_type:02X}/0x{b_request:02X}) "
            f"on {format_usb_dev_addr(usb_dev)}"
        ),
    )


def read_usb_product_safe(
    dev: Any,
    *,
    timeout_ms: int = 200,
    hard_timeout_s: float | None = None,
) -> tuple[str, bool]:
    """Read ``dev.product`` safely with bounded timeout; returns ``(product, hung)``."""
    prev_timeout = getattr(dev, "default_timeout", None)

    def _read() -> str:
        try:
            if prev_timeout is not None:
                dev.default_timeout = min(int(prev_timeout), int(timeout_ms))
            return str(getattr(dev, "product", "") or "").strip()
        finally:
            if prev_timeout is not None:
                try:
                    dev.default_timeout = prev_timeout
                except Exception:
                    pass

    if hard_timeout_s is None and sys.platform != "darwin":
        try:
            return _read(), False
        except Exception:
            return "", False

    eff_hard = float(hard_timeout_s) if hard_timeout_s is not None else max(0.6, (timeout_ms / 1000.0) + 0.4)
    try:
        return (
            str(
                run_with_hard_timeout(
                    _read,
                    hard_timeout_s=eff_hard,
                    desc=f"USB product read on {format_usb_dev_addr(dev)}",
                )
            ),
            False,
        )
    except UsbControlTransferHungError as exc:
        logger.warning("%s", exc)
        return "", True
    except Exception:
        return "", False


def find_gs_usb_devices(
    *,
    bus: int | None = None,
    address: int | None = None,
) -> list[Any]:
    """Discover connected ``gs_usb`` / ``candleLight`` USB devices ordered by ``(bus, address)``."""
    ensure_pyusb_libusb_backend()
    import usb.core

    found: list[Any] = []
    seen_bus_addr: set[tuple[int, int]] = set()
    for vid, pid in GS_USB_VID_PIDS:
        kwargs: dict[str, Any] = {"find_all": True, "idVendor": vid, "idProduct": pid}
        if bus is not None:
            kwargs["bus"] = int(bus)
        if address is not None:
            kwargs["address"] = int(address)
        devs = usb.core.find(**kwargs)
        if devs is not None:
            for dev in devs:
                d_bus = getattr(dev, "bus", None)
                d_addr = getattr(dev, "address", None)
                if d_bus is not None and d_addr is not None:
                    key = (int(d_bus), int(d_addr))
                    if key in seen_bus_addr:
                        continue
                    seen_bus_addr.add(key)
                found.append(dev)
    found.sort(key=lambda d: (int(getattr(d, "bus", 0) or 0), int(getattr(d, "address", 0) or 0)))
    return found


def candidate_gs_usb_devices(
    channel: str | int = "0",
    *,
    bus: int | None = None,
    address: int | None = None,
    find_fn: Callable[..., list[Any]] | None = None,
) -> tuple[list[Any], int]:
    """Resolve ``channel`` (index, ``bus:address``, or serial) into ``(devices, target_live_index)``."""
    eff_bus = bus
    eff_addr = address
    idx: int | None = None
    serial_query: str | None = None
    if eff_bus is None and eff_addr is None:
        if isinstance(channel, int):
            if channel < 0:
                raise GsUsbError(f"invalid negative gs_usb channel {channel!r}")
            idx = channel
        else:
            cleaned = str(channel).strip()
            if not cleaned:
                idx = 0
            elif ":" in cleaned:
                left, right = cleaned.split(":", 1)
                try:
                    eff_bus = int(left.strip(), 0)
                    eff_addr = int(right.strip(), 0)
                except ValueError as exc:
                    raise GsUsbError(f"invalid gs_usb bus:address channel {channel!r}") from exc
            else:
                try:
                    idx = int(cleaned, 0)
                    if idx < 0:
                        raise GsUsbError(f"invalid negative gs_usb channel {channel!r}")
                except ValueError:
                    serial_query = cleaned

    finder = find_fn or find_gs_usb_devices
    devs = finder(bus=eff_bus, address=eff_addr)
    if serial_query is not None:
        matched: list[Any] = []
        for dev in devs:
            try:
                sn = getattr(dev, "serial_number", None)
            except Exception:
                sn = None
            if sn is not None and str(sn).strip() == serial_query:
                matched.append(dev)
        if not matched:
            raise GsUsbError(f"invalid gs_usb channel or unknown USB serial {channel!r}")
        return matched, 0
    if eff_bus is not None or eff_addr is not None:
        return devs, 0
    return devs, max(0, int(idx or 0))


def claim_usb_interface(dev: Any) -> Callable[[], None]:
    """Claim USB interface 0 on ``dev`` and return an idempotent release callback."""
    import usb.util

    detached = False
    try:
        if dev.is_kernel_driver_active(0):
            dev.detach_kernel_driver(0)
            detached = True
    except (NotImplementedError, Exception):
        pass
    try:
        try:
            active_cfg = dev.get_active_configuration()
        except Exception:
            active_cfg = None
        if active_cfg is None:
            try:
                dev.set_configuration()
            except Exception:
                pass
        usb.util.claim_interface(dev, 0)
    except Exception:
        if detached:
            try:
                dev.attach_kernel_driver(0)
            except Exception:
                pass
        try:
            usb.util.dispose_resources(dev)
        except Exception:
            pass
        raise

    released = False

    def _release() -> None:
        nonlocal released
        if released:
            return
        released = True
        try:
            usb.util.release_interface(dev, 0)
        except Exception:
            pass
        if detached:
            try:
                dev.attach_kernel_driver(0)
            except Exception:
                pass
        try:
            usb.util.dispose_resources(dev)
        except Exception:
            pass

    return _release


def compute_gs_usb_bittiming(
    fclk_can: int,
    bitrate: int,
    *,
    tseg1_min: int = 1,
    tseg1_max: int = 16,
    tseg2_min: int = 1,
    tseg2_max: int = 8,
    sjw_max: int = 4,
    brp_min: int = 1,
    brp_max: int = 1024,
    brp_inc: int = 1,
    target_sample_point: float = 0.875,
) -> tuple[int, int, int, int, int]:
    """Compute ``(prop_seg, phase_seg1, phase_seg2, sjw, brp)`` matching CiA / bxCAN constraints."""
    if fclk_can <= 0 or bitrate <= 0:
        raise ValueError(f"invalid fclk_can={fclk_can} or bitrate={bitrate}")
    eff_brp_min = max(1, int(brp_min))
    eff_sjw_max = max(1, int(sjw_max))
    best: tuple[float, float, int, int, int, int, int] | None = None
    step = max(1, int(brp_inc))
    for tq in range(1 + tseg1_max + tseg2_max, 1 + tseg1_min + tseg2_min - 1, -1):
        denom = bitrate * tq
        brp_raw = round(fclk_can / denom)
        if step > 1:
            brp = eff_brp_min + round((brp_raw - eff_brp_min) / step) * step
        else:
            brp = brp_raw
        if brp < eff_brp_min or brp > brp_max or ((brp - eff_brp_min) % step) != 0:
            continue
        actual_bitrate = fclk_can / (brp * tq)
        rate_err = abs(actual_bitrate - bitrate) / bitrate
        if rate_err > 0.005:
            continue
        tseg1 = round(tq * target_sample_point) - 1
        tseg1 = max(tseg1_min, min(tseg1_max, tseg1))
        tseg2 = tq - 1 - tseg1
        if tseg2 < tseg2_min or tseg2 > tseg2_max:
            tseg2 = max(tseg2_min, min(tseg2_max, tseg2))
            tseg1 = tq - 1 - tseg2
            if tseg1 < tseg1_min or tseg1 > tseg1_max:
                continue
        sp = (1 + tseg1) / tq
        sp_err = abs(sp - target_sample_point)
        prop_seg = 1 if tseg1 >= 2 else 0
        phase_seg1 = tseg1 - prop_seg
        sjw = max(1, min(eff_sjw_max, phase_seg1, tseg2))
        cand = (rate_err, sp_err, prop_seg, phase_seg1, tseg2, sjw, brp)
        if best is None or (cand[0], cand[1]) < (best[0], best[1]):
            best = cand
    if best is None:
        raise GsUsbError(
            f"cannot compute gs_usb bit timing for fclk_can={fclk_can} Hz, bitrate={bitrate} bps"
        )
    return best[2], best[3], best[4], best[5], best[6]

"""Shared USB helpers, constants, and bit-timing math for ``gs_usb`` / ``candleLight``."""

from __future__ import annotations

import contextlib
import importlib
import logging
import struct
import sys
import threading
from typing import TYPE_CHECKING, Any, Protocol, TypeVar, cast, runtime_checkable

from nulz_gsusb.errors import GsUsbError, UsbControlTransferHungError

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence

logger = logging.getLogger("nulz_gsusb")

_LIBUSB_PATCH_LOCK = threading.Lock()
_T = TypeVar("_T")

_ERRNO_ETIMEDOUT_MACOS = 60
_ERRNO_ETIMEDOUT_LINUX = 110
_ERRNO_ENXIO = 6
_ERRNO_ENODEV = 19
_ERRNO_EBUSY = 16
_LIBUSB_ERROR_NO_DEVICE = -4
_LIBUSB_ERROR_BUSY = -6
_LIBUSB_ERROR_TIMEOUT = -7
_MAX_BITRATE_REL_ERROR = 0.005
_MIN_PROP_SEG_TSEG1 = 2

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
USB_REQ_VENDOR_IFACE_IN = 0xC1  # DIR_IN  | TYPE_VENDOR | RECIP_INTERFACE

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
class UsbCtrlTransferLike(Protocol):
    """Minimal EP0 control-transfer surface required by :func:`ctrl_transfer_bounded`."""

    def ctrl_transfer(  # noqa: PLR0913, PLR0917
        self,
        bmRequestType: int,  # noqa: N803
        bRequest: int,  # noqa: N803
        wValue: int = 0,  # noqa: N803
        wIndex: int = 0,  # noqa: N803
        data_or_wLength: Any = None,  # noqa: ANN401, N803
        timeout: int | None = None,
    ) -> Any: ...  # noqa: ANN401


@runtime_checkable
class UsbDeviceLike(UsbCtrlTransferLike, Protocol):
    """Minimal subset of ``usb.core.Device`` required by ``nulz_gsusb``."""

    def write(self, endpoint: int, data: bytes, timeout: int | None = None) -> int | None: ...

    def read(self, endpoint: int, size_or_buffer: int, timeout: int | None = None) -> Any: ...  # noqa: ANN401


class _PatchedGetBackend:
    """Callable wrapper marking ``pyusb``'s ``libusb1.get_backend`` as patched."""

    _nulz_libusb_package_patched: bool = True

    def __init__(
        self,
        orig_get_backend: Callable[..., Any],
        find_library: Callable[..., Any],
    ) -> None:
        self._orig_get_backend = orig_get_backend
        self._find_library = find_library

    def __call__(self, find_library: Any = None) -> Any:  # noqa: ANN401
        if find_library is None:
            try:
                backend = self._orig_get_backend(find_library=self._find_library)
            except Exception:  # noqa: BLE001
                backend = None
            if backend is not None:
                return backend
        return self._orig_get_backend(find_library=find_library)


def ensure_pyusb_libusb_backend() -> bool:
    """Wire bundled ``libusb_package`` into ``pyusb``'s ``libusb1`` backend when installed."""
    with _LIBUSB_PATCH_LOCK:
        try:
            libusb_package = importlib.import_module("libusb_package")
            from usb.backend import libusb1  # noqa: PLC0415
        except Exception:  # noqa: BLE001
            return False

        if getattr(libusb1.get_backend, "_nulz_libusb_package_patched", False):
            return True

        wrapped = _PatchedGetBackend(libusb1.get_backend, libusb_package.find_library)
        cast("Any", libusb1).get_backend = wrapped
        return True


def format_usb_dev_addr(dev: object) -> str:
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
    if errno in (_ERRNO_ETIMEDOUT_MACOS, _ERRNO_ETIMEDOUT_LINUX):
        return True
    if getattr(exc, "backend_error_code", None) == _LIBUSB_ERROR_TIMEOUT:
        return True
    return "timed out" in str(exc).lower()


def is_usb_disconnect_exc(exc: Exception) -> bool:
    errno = getattr(exc, "errno", None)
    if errno in (_ERRNO_ENXIO, _ERRNO_ENODEV):
        return True
    if getattr(exc, "backend_error_code", None) == _LIBUSB_ERROR_NO_DEVICE:
        return True
    text = str(exc).lower()
    return "no such device" in text or "disconnected" in text


def is_usb_busy_exc(exc: Exception) -> bool:
    errno = getattr(exc, "errno", None)
    if errno == _ERRNO_EBUSY:
        return True
    if getattr(exc, "backend_error_code", None) == _LIBUSB_ERROR_BUSY:
        return True
    text = str(exc).lower()
    return "resource busy" in text or "busy" in text


def run_with_hard_timeout(
    fn: Callable[[], _T],
    *,
    hard_timeout_s: float,
    desc: str,
) -> _T:
    """Run ``fn`` on a daemon thread and raise ``UsbControlTransferHungError`` if it stalls."""
    done = threading.Event()
    result_box: list[_T] = []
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
            "(unresponsive macOS USB handle or stale virtual port; "
            "reconnect the adapter or restart the USB bridge)"
        )
    if exc_box:
        raise exc_box[0]
    return result_box[0]


def ctrl_transfer_bounded(  # noqa: PLR0913, PLR0917
    usb_dev: UsbCtrlTransferLike,
    bm_request_type: int,
    b_request: int,
    w_value: int,
    w_index: int,
    data_or_wlength: Any,  # noqa: ANN401
    *,
    timeout_ms: int = 500,
    hard_timeout_s: float | None = None,
) -> Any:  # noqa: ANN401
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
    dev: Any,  # noqa: ANN401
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
                with contextlib.suppress(Exception):
                    dev.default_timeout = prev_timeout

    if hard_timeout_s is None and sys.platform != "darwin":
        try:
            return _read(), False
        except Exception:  # noqa: BLE001
            return "", False

    eff_hard = (
        float(hard_timeout_s)
        if hard_timeout_s is not None
        else max(0.6, (timeout_ms / 1000.0) + 0.4)
    )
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
    except Exception:  # noqa: BLE001
        return "", False


def find_gs_usb_devices(
    *,
    bus: int | None = None,
    address: int | None = None,
) -> list[Any]:
    """Discover connected ``gs_usb`` / ``candleLight`` USB devices ordered by ``(bus, address)``."""
    ensure_pyusb_libusb_backend()
    import usb.core  # noqa: PLC0415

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


def _parse_channel_spec(
    channel: str | int,
    *,
    bus: int | None,
    address: int | None,
) -> tuple[int | None, int | None, int | None, str | None]:
    if bus is not None or address is not None:
        return bus, address, None, None
    if isinstance(channel, int):
        if channel < 0:
            raise GsUsbError(f"invalid negative gs_usb channel {channel!r}")
        return None, None, channel, None
    cleaned = str(channel).strip()
    if not cleaned:
        return None, None, 0, None
    if ":" in cleaned:
        left, right = cleaned.split(":", 1)
        try:
            return int(left.strip(), 0), int(right.strip(), 0), None, None
        except ValueError as exc:
            raise GsUsbError(f"invalid gs_usb bus:address channel {channel!r}") from exc
    try:
        idx = int(cleaned, 0)
    except ValueError:
        return None, None, None, cleaned
    if idx < 0:
        raise GsUsbError(f"invalid negative gs_usb channel {channel!r}")
    return None, None, idx, None


def _filter_by_serial(devs: Sequence[Any], serial_query: str, channel: str | int) -> list[Any]:
    matched: list[Any] = []
    for dev in devs:
        try:
            sn = getattr(dev, "serial_number", None)
        except Exception:  # noqa: BLE001
            sn = None
        if sn is not None and str(sn).strip() == serial_query:
            matched.append(dev)
    if not matched:
        raise GsUsbError(f"invalid gs_usb channel or unknown USB serial {channel!r}")
    return matched


def candidate_gs_usb_devices(
    channel: str | int = "0",
    *,
    bus: int | None = None,
    address: int | None = None,
    find_fn: Callable[..., Sequence[Any]] | None = None,
) -> tuple[list[Any], int]:
    """Resolve ``channel`` (index, ``bus:address``, or serial) into ``(devices, target_idx)``."""
    eff_bus, eff_addr, idx, serial_query = _parse_channel_spec(channel, bus=bus, address=address)
    finder = find_fn or find_gs_usb_devices
    devs = list(finder(bus=eff_bus, address=eff_addr))
    if serial_query is not None:
        return _filter_by_serial(devs, serial_query, channel), 0
    if eff_bus is not None or eff_addr is not None:
        return devs, 0
    return devs, max(0, int(idx or 0))


def _detach_kernel_driver_best_effort(dev: Any) -> bool:  # noqa: ANN401
    try:
        if dev.is_kernel_driver_active(0):
            dev.detach_kernel_driver(0)
            return True
    except Exception:  # noqa: BLE001
        return False
    return False


def _ensure_active_configuration(dev: Any) -> None:  # noqa: ANN401
    try:
        active_cfg = dev.get_active_configuration()
    except Exception:  # noqa: BLE001
        active_cfg = None
    if active_cfg is None:
        with contextlib.suppress(Exception):
            dev.set_configuration()


def claim_usb_interface(dev: Any) -> Callable[[], None]:  # noqa: ANN401
    """Claim USB interface 0 on ``dev`` and return an idempotent release callback."""
    import usb.util  # noqa: PLC0415

    detached = _detach_kernel_driver_best_effort(dev)
    try:
        _ensure_active_configuration(dev)
        usb.util.claim_interface(dev, 0)
    except Exception:
        if detached:
            with contextlib.suppress(Exception):
                dev.attach_kernel_driver(0)
        with contextlib.suppress(Exception):
            usb.util.dispose_resources(dev)
        raise

    released = False

    def _release() -> None:
        nonlocal released
        if released:
            return
        released = True
        with contextlib.suppress(Exception):
            usb.util.release_interface(dev, 0)
        if detached:
            with contextlib.suppress(Exception):
                dev.attach_kernel_driver(0)
        with contextlib.suppress(Exception):
            usb.util.dispose_resources(dev)

    return _release


def compute_gs_usb_bittiming(  # noqa: PLR0913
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
        brp = eff_brp_min + round((brp_raw - eff_brp_min) / step) * step if step > 1 else brp_raw
        if brp < eff_brp_min or brp > brp_max or ((brp - eff_brp_min) % step) != 0:
            continue
        actual_bitrate = fclk_can / (brp * tq)
        rate_err = abs(actual_bitrate - bitrate) / bitrate
        if rate_err > _MAX_BITRATE_REL_ERROR:
            continue
        tseg1 = max(tseg1_min, min(tseg1_max, round(tq * target_sample_point) - 1))
        tseg2 = tq - 1 - tseg1
        if tseg2 < tseg2_min or tseg2 > tseg2_max:
            tseg2 = max(tseg2_min, min(tseg2_max, tseg2))
            tseg1 = tq - 1 - tseg2
            if tseg1 < tseg1_min or tseg1 > tseg1_max:
                continue
        sp = (1 + tseg1) / tq
        sp_err = abs(sp - target_sample_point)
        prop_seg = 1 if tseg1 >= _MIN_PROP_SEG_TSEG1 else 0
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

"""Native ``pyusb`` CAN bus driver for ``gs_usb`` / ``candleLight`` USB-CAN adapters."""

from __future__ import annotations

import contextlib
import logging
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Protocol, Self

from nulz_gsusb.errors import (
    GsUsbDisconnectedError,
    GsUsbError,
    GsUsbTimeoutError,
    UsbControlTransferHungError,
)
from nulz_gsusb.usb_utils import (
    BITTIMING_STRUCT,
    BT_CONST_STRUCT,
    CAN_EFF_FLAG,
    CAN_EFF_MASK,
    CAN_ERR_FLAG,
    CAN_RTR_FLAG,
    CAN_SFF_MASK,
    FRAME_NO_TS_STRUCT,
    FRAME_TS_STRUCT,
    GS_CAN_FEATURE_BATCH_RX,
    GS_CAN_FEATURE_PAD_PKTS_TO_MAX_PKT_SIZE,
    GS_CAN_MODE_HW_TIMESTAMP,
    GS_CAN_MODE_NORMAL,
    GS_CAN_MODE_RESET,
    GS_CAN_MODE_START,
    GS_USB_BATCH_RX_READ_SIZE,
    GS_USB_BREQ_BITTIMING,
    GS_USB_BREQ_BT_CONST,
    GS_USB_BREQ_HOST_FORMAT,
    GS_USB_BREQ_MODE,
    GS_USB_ENDPOINT_IN,
    GS_USB_ENDPOINT_OUT,
    GS_USB_NONE_ECHO_ID,
    HOST_FORMAT_STRUCT,
    MODE_STRUCT,
    USB_REQ_VENDOR_IFACE_IN,
    USB_REQ_VENDOR_IFACE_OUT,
    UsbDeviceLike,
    candidate_gs_usb_devices,
    claim_usb_interface,
    compute_gs_usb_bittiming,
    ctrl_transfer_bounded,
    format_usb_dev_addr,
    is_usb_busy_exc,
    is_usb_disconnect_exc,
    is_usb_timeout_exc,
    run_with_hard_timeout,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence
    from types import TracebackType

logger = logging.getLogger("nulz_gsusb.bus")


class CanMessageLike(Protocol):
    """Minimal classic CAN message shape accepted by :meth:`NativeGsUsbBus.send`."""

    @property
    def arbitration_id(self) -> int: ...

    @property
    def data(self) -> bytes | bytearray | memoryview | Sequence[int]: ...


@dataclass(frozen=True)
class GsUsbCapability:
    """Bit-timing constraints and feature flags from ``GS_USB_BREQ_BT_CONST``."""

    feature: int
    fclk_can: int
    tseg1_min: int
    tseg1_max: int
    tseg2_min: int
    tseg2_max: int
    sjw_max: int
    brp_min: int
    brp_max: int
    brp_inc: int


@dataclass(frozen=True)
class GsUsbFrame:
    """Decoded classic CAN frame matching ``python-can`` ``Message`` attributes."""

    arbitration_id: int
    data: bytes
    timestamp: float = 0.0
    is_extended_id: bool = False
    is_remote_frame: bool = False
    is_error_frame: bool = False
    dlc: int = 0
    is_rx: bool = True


def _unpack_gs_frame(data: bytes | bytearray, offset: int, *, hw_timestamps: bool) -> GsUsbFrame:
    if hw_timestamps:
        echo_id, raw_id, dlc, _ch, _flags, _res, raw_data, ts_us = FRAME_TS_STRUCT.unpack_from(
            data, offset
        )
        ts_s = ts_us / 1_000_000.0
    else:
        echo_id, raw_id, dlc, _ch, _flags, _res, raw_data = FRAME_NO_TS_STRUCT.unpack_from(
            data, offset
        )
        ts_s = time.time()
    is_ext = bool(raw_id & CAN_EFF_FLAG)
    is_rtr = bool(raw_id & CAN_RTR_FLAG)
    is_err = bool(raw_id & CAN_ERR_FLAG)
    arb_id = raw_id & (CAN_EFF_MASK if is_ext else CAN_SFF_MASK)
    eff_dlc = min(int(dlc), 8)
    return GsUsbFrame(
        arbitration_id=arb_id,
        data=raw_data[:eff_dlc],
        timestamp=ts_s,
        is_extended_id=is_ext,
        is_remote_frame=is_rtr,
        is_error_frame=is_err,
        dlc=eff_dlc,
        is_rx=(echo_id == GS_USB_NONE_ECHO_ID),
    )


class NativeGsUsbBus:
    """Direct ``pyusb`` CAN bus driver for ``gs_usb`` / ``candleLight`` adapters."""

    supports_nonblocking_flush = False

    def __init__(  # noqa: PLR0913
        self,
        *,
        channel: str | int = "0",
        bitrate: int = 500_000,
        bus: int | None = None,
        address: int | None = None,
        flags: int | None = None,
        receive_own_messages: bool = False,
        enable_batch_rx: bool = True,
        macos_ep1_recover: bool | None = None,
        device: UsbDeviceLike | None = None,
        release_fn: Callable[[], None] | None = None,
        find_fn: Callable[..., Sequence[Any]] | None = None,
        claim_fn: Callable[[Any], Callable[[], None]] | None = None,
        ep0_hard_timeout_s: float | None = None,
        bt_const: GsUsbCapability | tuple[int, ...] | None = None,
    ) -> None:
        self._bitrate = int(bitrate)
        self._receive_own_messages = bool(receive_own_messages)
        self._enable_batch_rx = bool(enable_batch_rx)
        self._macos_ep1_recover = (
            (sys.platform == "darwin") if macos_ep1_recover is None else bool(macos_ep1_recover)
        )
        self._ep0_hard_timeout_s = ep0_hard_timeout_s
        self._ctrl_lock = threading.Lock()
        self._tx_lock = threading.Lock()
        self._tx_seq = 0
        self._rx_queue: deque[GsUsbFrame] = deque()
        self._closed = False
        self._ep0_hung = False
        self.channel: int = 0

        if device is not None:
            dev, rel, cap = self._init_explicit_device(device, release_fn, bt_const)
        else:
            dev, rel, cap = self._select_and_claim(
                channel=channel,
                bus=bus,
                address=address,
                find_fn=find_fn,
                claim_fn=claim_fn,
            )

        self._dev: UsbDeviceLike = dev
        self._release_fn = rel
        self.capability: GsUsbCapability = cap
        self.device_flags: int = 0
        self._hw_timestamps: bool = False
        self._batch_rx_enabled: bool = False
        self._frame_size: int = FRAME_NO_TS_STRUCT.size

        self._start_or_cleanup(flags=flags)

    def _is_closed(self) -> bool:
        return self._closed

    def _is_ep0_hung(self) -> bool:
        return self._ep0_hung

    def _init_explicit_device(
        self,
        device: UsbDeviceLike,
        release_fn: Callable[[], None] | None,
        bt_const: GsUsbCapability | tuple[int, ...] | None,
    ) -> tuple[UsbDeviceLike, Callable[[], None] | None, GsUsbCapability]:
        try:
            if bt_const is not None:
                cap = (
                    bt_const
                    if isinstance(bt_const, GsUsbCapability)
                    else GsUsbCapability(*bt_const)
                )
            else:
                cap = self._read_bt_const(device)
        except UsbControlTransferHungError as exc:
            self._closed = True
            self._ep0_hung = True
            raise GsUsbDisconnectedError(str(exc)) from exc
        except Exception:
            self._closed = True
            if release_fn is not None:
                with contextlib.suppress(Exception):
                    release_fn()
            raise
        return device, release_fn, cap

    def _start_or_cleanup(self, *, flags: int | None) -> None:
        try:
            self._configure_and_start(flags=flags)
        except UsbControlTransferHungError as exc:
            # Never call release_fn()/dispose_resources() while a daemon thread is
            # still blocked inside libusb_control_transfer on this handle.
            self._closed = True
            self._ep0_hung = True
            self._release_fn = None
            raise GsUsbDisconnectedError(str(exc)) from exc
        except Exception:
            self._closed = True
            if self._release_fn is not None and not self._is_ep0_hung():
                with contextlib.suppress(Exception):
                    self._release_fn()
                self._release_fn = None
            raise

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc: BaseException | None,
        _tb: TracebackType | None,
    ) -> None:
        self.shutdown()

    @property
    def usb_dev(self) -> UsbDeviceLike:
        """Underlying ``usb.core.Device`` handle for hardware ISO-TP handoff."""
        return self._dev

    @property
    def batch_rx_enabled(self) -> bool:
        return self._batch_rx_enabled

    @property
    def hw_timestamps(self) -> bool:
        return self._hw_timestamps

    def clear_rx_queue(self) -> None:
        """Discard any buffered frames unpacked from a previous batch Bulk IN read."""
        self._rx_queue.clear()

    def _ctrl_out(
        self,
        dev: UsbDeviceLike,
        breq: int,
        payload: bytes,
        *,
        w_value: int | None = None,
        timeout_ms: int = 500,
    ) -> None:
        val = self.channel if w_value is None else int(w_value)
        try:
            with self._ctrl_lock:
                ctrl_transfer_bounded(
                    dev,
                    USB_REQ_VENDOR_IFACE_OUT,
                    int(breq),
                    val & 0xFFFF,
                    0,
                    payload,
                    timeout_ms=timeout_ms,
                    hard_timeout_s=self._ep0_hard_timeout_s,
                )
        except (UsbControlTransferHungError, GsUsbError):
            raise
        except Exception as exc:
            if is_usb_disconnect_exc(exc):
                raise GsUsbDisconnectedError(
                    f"gs_usb USB disconnected during ctrl 0x{breq:02X}: {exc}"
                ) from exc
            if is_usb_timeout_exc(exc):
                raise GsUsbTimeoutError(f"gs_usb USB ctrl 0x{breq:02X} timed out: {exc}") from exc
            raise GsUsbError(f"gs_usb USB ctrl 0x{breq:02X} failed: {exc}") from exc

    def _ctrl_in(
        self,
        dev: UsbDeviceLike,
        breq: int,
        length: int,
        *,
        w_value: int | None = None,
        timeout_ms: int = 500,
    ) -> bytes:
        val = self.channel if w_value is None else int(w_value)
        try:
            with self._ctrl_lock:
                return bytes(
                    ctrl_transfer_bounded(
                        dev,
                        USB_REQ_VENDOR_IFACE_IN,
                        int(breq),
                        val & 0xFFFF,
                        0,
                        int(length),
                        timeout_ms=timeout_ms,
                        hard_timeout_s=self._ep0_hard_timeout_s,
                    )
                )
        except (UsbControlTransferHungError, GsUsbError):
            raise
        except Exception as exc:
            if is_usb_disconnect_exc(exc):
                raise GsUsbDisconnectedError(
                    f"gs_usb USB disconnected during ctrl 0x{breq:02X}: {exc}"
                ) from exc
            if is_usb_timeout_exc(exc):
                raise GsUsbTimeoutError(f"gs_usb USB ctrl 0x{breq:02X} timed out: {exc}") from exc
            raise GsUsbError(f"gs_usb USB ctrl 0x{breq:02X} failed: {exc}") from exc

    def _read_bt_const(self, dev: UsbDeviceLike) -> GsUsbCapability:
        """Read-only liveness and capability probe (never disturbs non-target adapters)."""
        bt_raw = self._ctrl_in(dev, GS_USB_BREQ_BT_CONST, BT_CONST_STRUCT.size)
        if len(bt_raw) != BT_CONST_STRUCT.size:
            raise GsUsbError(f"unexpected GS_USB_BREQ_BT_CONST length {len(bt_raw)}")
        return GsUsbCapability(*BT_CONST_STRUCT.unpack(bt_raw))

    def _probe_candidate(
        self,
        dev: UsbDeviceLike,
        rel: Callable[[], None],
        *,
        live_seen: int,
        target_idx: int,
        hung_addrs: list[str],
    ) -> tuple[GsUsbCapability | None, int, Exception | None]:
        try:
            cap = self._read_bt_const(dev)
        except UsbControlTransferHungError as exc:
            # Do not call release()/dispose_resources() while the daemon probe thread
            # is still blocked inside libusb_control_transfer on this handle.
            logger.warning("%s", exc)
            hung_addrs.append(format_usb_dev_addr(dev))
            return None, live_seen, None
        except Exception as exc:  # noqa: BLE001
            with contextlib.suppress(Exception):
                rel()
            return None, live_seen, exc

        if live_seen != target_idx:
            with contextlib.suppress(Exception):
                rel()
            return None, live_seen + 1, None

        return cap, live_seen, None

    def _select_and_claim(
        self,
        *,
        channel: str | int,
        bus: int | None,
        address: int | None,
        find_fn: Callable[..., Sequence[Any]] | None,
        claim_fn: Callable[[Any], Callable[[], None]] | None,
    ) -> tuple[UsbDeviceLike, Callable[[], None], GsUsbCapability]:
        devs, target_idx = candidate_gs_usb_devices(
            channel,
            bus=bus,
            address=address,
            find_fn=find_fn,
        )
        if not devs:
            raise GsUsbError(f"no gs_usb/candleLight USB device found for channel {channel!r}")

        claimer = claim_fn or claim_usb_interface
        live_seen = 0
        last_claim_err: Exception | None = None
        hung_addrs: list[str] = []

        for dev in devs:
            try:
                rel = claimer(dev)
            except Exception as exc:
                last_claim_err = exc
                if is_usb_busy_exc(exc):
                    if live_seen == target_idx:
                        raise GsUsbError(
                            f"gs_usb USB device for channel {channel!r} is busy: {exc}"
                        ) from exc
                    live_seen += 1
                continue

            cap, live_seen, probe_err = self._probe_candidate(
                dev,
                rel,
                live_seen=live_seen,
                target_idx=target_idx,
                hung_addrs=hung_addrs,
            )
            if probe_err is not None:
                last_claim_err = probe_err
                continue
            if cap is not None:
                return dev, rel, cap

        if hung_addrs:
            joined = ", ".join(hung_addrs)
            raise GsUsbDisconnectedError(
                f"gs_usb USB device(s) at {joined} did not complete EP0 control transfer "
                "(unresponsive macOS USB handle or stale virtual port; reconnect the adapter or "
                "restart the USB bridge)"
            )
        if last_claim_err is not None:
            raise GsUsbError(
                f"failed to open gs_usb device for channel {channel!r}: {last_claim_err}"
            ) from last_claim_err
        raise GsUsbError(f"no active gs_usb/candleLight USB device found for channel {channel!r}")

    def _configure_and_start(self, *, flags: int | None) -> None:
        # Host byte-order marker (0x0000BEEF, wValue=1 per Linux gs_usb) and clean
        # CAN reset (never libusb_reset_device()) on the selected target device only.
        self._ctrl_out(
            self._dev,
            GS_USB_BREQ_HOST_FORMAT,
            HOST_FORMAT_STRUCT.pack(0x0000BEEF),
            w_value=1,
        )
        self._ctrl_out(self._dev, GS_USB_BREQ_MODE, MODE_STRUCT.pack(GS_CAN_MODE_RESET, 0))
        cap = self.capability
        prop_seg, phase_seg1, phase_seg2, sjw, brp = compute_gs_usb_bittiming(
            cap.fclk_can,
            self._bitrate,
            tseg1_min=cap.tseg1_min,
            tseg1_max=cap.tseg1_max,
            tseg2_min=cap.tseg2_min,
            tseg2_max=cap.tseg2_max,
            sjw_max=cap.sjw_max,
            brp_min=cap.brp_min,
            brp_max=cap.brp_max,
            brp_inc=cap.brp_inc,
        )
        self._ctrl_out(
            self._dev,
            GS_USB_BREQ_BITTIMING,
            BITTIMING_STRUCT.pack(prop_seg, phase_seg1, phase_seg2, sjw, brp),
        )

        req_flags = (GS_CAN_MODE_NORMAL | GS_CAN_MODE_HW_TIMESTAMP) if flags is None else int(flags)
        if self._enable_batch_rx and not (req_flags & GS_CAN_FEATURE_PAD_PKTS_TO_MAX_PKT_SIZE):
            req_flags |= GS_CAN_FEATURE_BATCH_RX
        eff_flags = req_flags & int(cap.feature)

        self._rx_queue.clear()
        if self._macos_ep1_recover:
            self._recover_ep1_after_timeout()
        self._ctrl_out(self._dev, GS_USB_BREQ_MODE, MODE_STRUCT.pack(GS_CAN_MODE_START, eff_flags))
        self.device_flags = eff_flags
        self._hw_timestamps = bool(eff_flags & GS_CAN_MODE_HW_TIMESTAMP)
        self._batch_rx_enabled = bool(eff_flags & GS_CAN_FEATURE_BATCH_RX)
        self._frame_size = FRAME_TS_STRUCT.size if self._hw_timestamps else FRAME_NO_TS_STRUCT.size

    def _recover_ep1_after_timeout(self) -> None:
        """Reset interface 0 alternate setting on macOS startup or after idle ``EP1 IN`` timeout."""
        set_alt = getattr(self._dev, "set_interface_altsetting", None)
        if not callable(set_alt):
            return
        with self._tx_lock, self._ctrl_lock:
            if self._is_closed():
                return
            try:
                hard_s = self._ep0_hard_timeout_s if self._ep0_hard_timeout_s is not None else 2.0
                if sys.platform == "darwin" or self._ep0_hard_timeout_s is not None:
                    run_with_hard_timeout(
                        lambda: set_alt(0, 0),
                        hard_timeout_s=hard_s,
                        desc=(
                            f"USB SET_INTERFACE(0,0) recovery on {format_usb_dev_addr(self._dev)}"
                        ),
                    )
                else:
                    set_alt(0, 0)
            except UsbControlTransferHungError as exc:
                self._ep0_hung = True
                raise GsUsbDisconnectedError(str(exc)) from exc
            except Exception as exc:  # noqa: BLE001
                logger.debug("gs_usb EP1 IN SET_INTERFACE(0,0) recovery failed: %s", exc)

    def send_frame(  # noqa: PLR0913
        self,
        can_id: int,
        data: bytes,
        *,
        is_extended_id: bool = False,
        is_remote_frame: bool = False,
        is_error_frame: bool = False,
        timeout_s: float | None = 1.0,
    ) -> None:
        """Transmit one classic CAN frame over ``EP2 OUT``."""
        if self._is_closed():
            raise GsUsbDisconnectedError("gs_usb bus is closed")
        raw_id = int(can_id) & (CAN_EFF_MASK if is_extended_id else CAN_SFF_MASK)
        if is_extended_id:
            raw_id |= CAN_EFF_FLAG
        if is_remote_frame:
            raw_id |= CAN_RTR_FLAG
        if is_error_frame:
            raw_id |= CAN_ERR_FLAG

        payload = bytes(data)
        dlc = min(len(payload), 8)
        padded = payload[:8].ljust(8, b"\x00")
        timeout_ms = 1000 if timeout_s is None else max(1, round(float(timeout_s) * 1000.0))

        with self._tx_lock:
            if self._is_closed():
                raise GsUsbDisconnectedError("gs_usb bus is closed")
            echo_id = self._tx_seq & 0x7FFFFFFF
            self._tx_seq = (self._tx_seq + 1) & 0x7FFFFFFF
            if self._hw_timestamps:
                wire = FRAME_TS_STRUCT.pack(echo_id, raw_id, dlc, self.channel, 0, 0, padded, 0)
            else:
                wire = FRAME_NO_TS_STRUCT.pack(echo_id, raw_id, dlc, self.channel, 0, 0, padded)
            try:
                self._dev.write(GS_USB_ENDPOINT_OUT, wire, timeout=timeout_ms)
            except Exception as exc:
                if is_usb_disconnect_exc(exc):
                    raise GsUsbDisconnectedError(f"gs_usb send disconnected: {exc}") from exc
                raise GsUsbError(f"gs_usb send failed: {exc}") from exc

    def send(self, msg: CanMessageLike, timeout: float | None = None) -> None:
        """``python-can``-compatible ``send(msg, timeout=...)`` entrypoint."""
        self.send_frame(
            int(msg.arbitration_id),
            bytes(msg.data),
            is_extended_id=bool(getattr(msg, "is_extended_id", False)),
            is_remote_frame=bool(getattr(msg, "is_remote_frame", False)),
            is_error_frame=bool(getattr(msg, "is_error_frame", False)),
            timeout_s=timeout,
        )

    def _pop_next_queued(self) -> GsUsbFrame | None:
        while self._rx_queue:
            frame = self._rx_queue.popleft()
            if self._receive_own_messages or frame.is_rx:
                return frame
        return None

    def _read_rx_buffer(self, read_size: int, timeout_ms: int) -> bytes | bytearray | None:
        try:
            raw = self._dev.read(GS_USB_ENDPOINT_IN, read_size, timeout=timeout_ms)
        except Exception as exc:
            if self._is_closed():
                return None
            if is_usb_disconnect_exc(exc):
                raise GsUsbDisconnectedError(f"gs_usb device disconnected: {exc}") from exc
            if is_usb_timeout_exc(exc):
                if self._macos_ep1_recover:
                    self._recover_ep1_after_timeout()
                return None
            raise GsUsbError(f"gs_usb read failed: {exc}") from exc
        return raw if isinstance(raw, (bytes, bytearray)) else bytes(raw)

    def _enqueue_and_pop(self, buf: bytes | bytearray, fsize: int) -> GsUsbFrame | None:
        if len(buf) < fsize:
            return None
        for off in range(0, len(buf) - fsize + 1, fsize):
            self._rx_queue.append(_unpack_gs_frame(buf, off, hw_timestamps=self._hw_timestamps))
        return self._pop_next_queued()

    def recv(self, timeout: float | None = None) -> GsUsbFrame | None:
        """Receive one classic CAN frame (unpacking batched Bulk IN transfers transparently)."""
        if self._is_closed():
            return None

        queued = self._pop_next_queued()
        if queued is not None:
            return queued

        if timeout is not None and float(timeout) <= 0.0:
            # Never issue a 0 ms libusb Bulk IN transfer (blocks forever in libusb)
            # or a 1 ms transfer that cancels mid-flight over USB/VirtualHere.
            return None

        deadline = None if timeout is None else (time.monotonic() + float(timeout))
        read_size = GS_USB_BATCH_RX_READ_SIZE if self._batch_rx_enabled else self._frame_size
        fsize = self._frame_size
        result: GsUsbFrame | None = None

        while not self._is_closed():
            timeout_ms = 0
            if deadline is not None:
                rem = deadline - time.monotonic()
                if rem <= 0.0:
                    break
                timeout_ms = max(1, round(rem * 1000.0))

            buf = self._read_rx_buffer(read_size, timeout_ms)
            if buf is None:
                break

            result = self._enqueue_and_pop(buf, fsize)
            if result is not None or (deadline is not None and time.monotonic() >= deadline):
                break

        return result

    def shutdown(self) -> None:
        """Stop the CAN channel and release the USB interface cleanly (idempotent)."""
        if self._is_closed():
            return
        self._closed = True
        self._rx_queue.clear()
        if self._is_ep0_hung():
            # Skip EP0 RESET and release_fn()/dispose_resources() while a hung
            # EP0 watchdog thread is still blocked in libusb on this handle.
            self._release_fn = None
            return
        try:
            with self._tx_lock, self._ctrl_lock:
                ctrl_transfer_bounded(
                    self._dev,
                    USB_REQ_VENDOR_IFACE_OUT,
                    GS_USB_BREQ_MODE,
                    self.channel & 0xFFFF,
                    0,
                    MODE_STRUCT.pack(GS_CAN_MODE_RESET, 0),
                    timeout_ms=300,
                    hard_timeout_s=(
                        self._ep0_hard_timeout_s if self._ep0_hard_timeout_s is not None else 1.0
                    ),
                )
        except UsbControlTransferHungError as exc:
            # Skip release()/dispose_resources() if EP0 is hung to avoid libusb_close UAF.
            logger.warning("%s", exc)
            self._ep0_hung = True
            self._release_fn = None
            return
        except Exception:
            logger.debug("gs_usb shutdown MODE(RESET) ignored", exc_info=True)
        if self._release_fn is not None:
            rel = self._release_fn
            self._release_fn = None
            with contextlib.suppress(Exception):
                rel()

    def close(self) -> None:
        self.shutdown()

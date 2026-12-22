"""Hardware ISO 15765-2 (ISO-TP) USB transport facade and adapter discovery."""

from __future__ import annotations

import contextlib
import logging
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

from nulz_gsusb.errors import GsUsbDisconnectedError, GsUsbError, UsbControlTransferHungError
from nulz_gsusb.isotp_protocol import (
    DEFAULT_RX_ID,
    DEFAULT_TX_ID,
    GS_ISOTP_CFG_ENABLE,
    GS_ISOTP_CFG_EXTENDED_ID,
    GS_ISOTP_CFG_HANDLE_NRC78,
    GS_ISOTP_CFG_HW_FILTER,
    GS_ISOTP_CFG_PAD_ENABLE,
    GS_ISOTP_CMD_FLUSH,
    GS_ISOTP_CMD_RECV_ONLY,
    GS_ISOTP_CMD_REQUEST,
    GS_ISOTP_CMD_SEND_ONLY,
    GS_ISOTP_ERR_BAD_ARG,
    GS_ISOTP_ERR_BAD_FRAME,
    GS_ISOTP_ERR_CAN_TX,
    GS_ISOTP_ERR_CANCELLED,
    GS_ISOTP_ERR_N_BS_TIMEOUT,
    GS_ISOTP_ERR_N_CR_TIMEOUT,
    GS_ISOTP_ERR_OVERFLOW,
    GS_ISOTP_ERR_PENDING_MAX,
    GS_ISOTP_ERR_SEQ,
    GS_ISOTP_ERR_TIMEOUT,
    GS_ISOTP_ERR_WFT,
    GS_ISOTP_FEAT_EXTENDED,
    GS_ISOTP_FEAT_HW_FILTER,
    GS_ISOTP_FEAT_NRC78,
    GS_ISOTP_FEAT_STMIN_US,
    GS_ISOTP_MAGIC,
    GS_ISOTP_OK,
    GS_ISOTP_PKT_MAGIC,
    GS_ISOTP_PROTOCOL_VER,
    GS_USB_BREQ_ISOTP_CONFIG,
    GS_USB_BREQ_ISOTP_INFO,
    GS_USB_BREQ_ISOTP_RESET,
    CandleLightIsoTpInfo,
    probe_candlelight_isotp,
    probe_candlelight_isotp_checked,
)
from nulz_gsusb.isotp_transport import CandleLightIsoTpTransport
from nulz_gsusb.usb_utils import (
    BT_CONST_STRUCT,
    GS_USB_BREQ_BT_CONST,
    USB_REQ_VENDOR_IFACE_IN,
    UsbCtrlTransferLike,
    UsbDeviceLike,
    candidate_gs_usb_devices,
    claim_usb_interface,
    ctrl_transfer_bounded,
    format_usb_dev_addr,
    is_usb_busy_exc,
)

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence

logger = logging.getLogger("nulz_gsusb.isotp")


def _probe_stock_alive(
    dev: UsbCtrlTransferLike,
    *,
    ep0_hard_timeout_s: float | None,
) -> bool:
    """Return True if a non-ISO-TP device answers ``GS_USB_BREQ_BT_CONST``."""
    try:
        ctrl_transfer_bounded(
            dev,
            USB_REQ_VENDOR_IFACE_IN,
            GS_USB_BREQ_BT_CONST,
            0,
            0,
            BT_CONST_STRUCT.size,
            timeout_ms=300,
            hard_timeout_s=ep0_hard_timeout_s,
        )
    except UsbControlTransferHungError:
        raise
    except Exception:  # noqa: BLE001
        return False
    return True


def _ensure_pyusb_available(*, fail_closed: bool) -> bool:
    try:
        import usb.core  # noqa: F401, PLC0415
    except ImportError as exc:
        if fail_closed:
            raise GsUsbError(
                "pyusb is not installed (run with `uv run --with pyusb ...` or install pyusb)"
            ) from exc
        return False
    return True


def _discover_isotp_candidates(
    channel: str | int,
    *,
    bus: int | None,
    address: int | None,
    find_fn: Callable[..., Sequence[Any]] | None,
    fail_closed: bool,
) -> tuple[list[Any], int] | None:
    if find_fn is None and not _ensure_pyusb_available(fail_closed=fail_closed):
        return None
    try:
        devs, target_idx = candidate_gs_usb_devices(
            channel, bus=bus, address=address, find_fn=find_fn
        )
    except Exception:
        if fail_closed:
            raise
        return None
    if not devs:
        if fail_closed:
            raise GsUsbError(f"no candleLight/gs_usb USB device found for channel {channel!r}")
        return None
    return devs, target_idx


@dataclass
class _ProbeState:
    target_idx: int
    fail_closed: bool
    ep0_hard_timeout_s: float | None
    live_seen: int = 0
    last_claim_err: Exception | None = None
    hung_addrs: list[str] = field(default_factory=list)
    abort_none: bool = False


def _handle_stock_probe(
    dev: UsbDeviceLike,
    release: Callable[[], None],
    state: _ProbeState,
) -> None:
    try:
        is_alive = _probe_stock_alive(dev, ep0_hard_timeout_s=state.ep0_hard_timeout_s)
    except UsbControlTransferHungError as exc:
        logger.warning("%s", exc)
        state.hung_addrs.append(format_usb_dev_addr(dev))
        return
    release()
    if not is_alive:
        return
    if state.live_seen == state.target_idx:
        if state.fail_closed:
            raise GsUsbError(
                "candleLight device found, but it does not run hardware ISO-TP firmware "
                "(GS_USB_BREQ_ISOTP_INFO not supported)"
            )
        state.abort_none = True
        return
    state.live_seen += 1


def _probe_claimed_device(
    dev: UsbDeviceLike,
    release: Callable[[], None],
    state: _ProbeState,
) -> CandleLightIsoTpInfo | None:
    """Probe one claimed device and return its info when it matches ``state.target_idx``."""
    try:
        info = probe_candlelight_isotp_checked(
            dev, channel=0, hard_timeout_s=state.ep0_hard_timeout_s
        )
    except UsbControlTransferHungError as exc:
        logger.warning("%s", exc)
        state.hung_addrs.append(format_usb_dev_addr(dev))
        return None

    if info is None:
        _handle_stock_probe(dev, release, state)
        return None

    if state.live_seen != state.target_idx:
        release()
        state.live_seen += 1
        return None

    return info


def _raise_open_failure(channel: str | int, state: _ProbeState) -> None:
    if state.hung_addrs:
        joined = ", ".join(state.hung_addrs)
        raise GsUsbDisconnectedError(
            f"candleLight/gs_usb USB device(s) at {joined} did not complete EP0 control transfer "
            "(unresponsive macOS USB handle or stale virtual port; reconnect the adapter or "
            "restart the USB bridge)"
        )
    if state.fail_closed:
        if state.last_claim_err is not None:
            raise GsUsbError(
                f"failed to claim candleLight USB interface 0: {state.last_claim_err}"
            ) from state.last_claim_err
        raise GsUsbError(f"no active candleLight/gs_usb USB device found for channel {channel!r}")


def _open_isotp_transport(  # noqa: PLR0913
    *,
    fail_closed: bool,
    channel: str | int = "0",
    bitrate: int = 500_000,
    tx_id: int = DEFAULT_TX_ID,
    rx_id: int = DEFAULT_RX_ID,
    is_extended_id: bool = False,
    bus: int | None = None,
    address: int | None = None,
    find_fn: Callable[..., Sequence[Any]] | None = None,
    claim_fn: Callable[[Any], Callable[[], None]] | None = None,
    ep0_hard_timeout_s: float | None = None,
) -> CandleLightIsoTpTransport | None:
    discovered = _discover_isotp_candidates(
        channel, bus=bus, address=address, find_fn=find_fn, fail_closed=fail_closed
    )
    if discovered is None:
        return None
    devs, target_idx = discovered

    claimer = claim_fn or claim_usb_interface
    state = _ProbeState(
        target_idx=target_idx,
        fail_closed=fail_closed,
        ep0_hard_timeout_s=ep0_hard_timeout_s,
    )

    for dev in devs:
        try:
            release = claimer(dev)
        except Exception as exc:
            state.last_claim_err = exc
            if is_usb_busy_exc(exc):
                if state.live_seen == state.target_idx:
                    if fail_closed:
                        raise GsUsbError(
                            f"candleLight USB device for channel {channel!r} is busy: {exc}"
                        ) from exc
                    return None
                state.live_seen += 1
            continue

        info = _probe_claimed_device(dev, release, state)
        if state.abort_none:
            return None
        if info is None:
            continue

        # Ownership of `release` transfers to CandleLightIsoTpTransport.__init__,
        # which releases safely on failure unless EP0 hung (avoiding libusb_close UAF).
        return CandleLightIsoTpTransport(
            dev,
            info=info,
            channel=0,
            bitrate=bitrate,
            tx_id=tx_id,
            rx_id=rx_id,
            is_extended_id=is_extended_id,
            manage_bus=True,
            release_fn=release,
            ep0_hard_timeout_s=ep0_hard_timeout_s,
        )

    _raise_open_failure(channel, state)
    return None


def try_open_candlelight_isotp_transport(  # noqa: PLR0913
    *,
    channel: str | int = "0",
    bitrate: int = 500_000,
    tx_id: int = DEFAULT_TX_ID,
    rx_id: int = DEFAULT_RX_ID,
    is_extended_id: bool = False,
    bus: int | None = None,
    address: int | None = None,
    find_fn: Callable[..., Sequence[Any]] | None = None,
    claim_fn: Callable[[Any], Callable[[], None]] | None = None,
    ep0_hard_timeout_s: float | None = None,
) -> CandleLightIsoTpTransport | None:
    """Try opening a ``gs_usb`` adapter in hardware ISO-TP mode; return ``None`` if stock/absent."""
    return _open_isotp_transport(
        fail_closed=False,
        channel=channel,
        bitrate=bitrate,
        tx_id=tx_id,
        rx_id=rx_id,
        is_extended_id=is_extended_id,
        bus=bus,
        address=address,
        find_fn=find_fn,
        claim_fn=claim_fn,
        ep0_hard_timeout_s=ep0_hard_timeout_s,
    )


def open_candlelight_isotp_transport(  # noqa: PLR0913
    *,
    channel: str | int = "0",
    bitrate: int = 500_000,
    tx_id: int = DEFAULT_TX_ID,
    rx_id: int = DEFAULT_RX_ID,
    is_extended_id: bool = False,
    bus: int | None = None,
    address: int | None = None,
    find_fn: Callable[..., Sequence[Any]] | None = None,
    claim_fn: Callable[[Any], Callable[[], None]] | None = None,
    ep0_hard_timeout_s: float | None = None,
) -> CandleLightIsoTpTransport:
    """Open a patched ``candleLight`` hardware ISO-TP adapter (fail-closed if unavailable)."""
    transport = _open_isotp_transport(
        fail_closed=True,
        channel=channel,
        bitrate=bitrate,
        tx_id=tx_id,
        rx_id=rx_id,
        is_extended_id=is_extended_id,
        bus=bus,
        address=address,
        find_fn=find_fn,
        claim_fn=claim_fn,
        ep0_hard_timeout_s=ep0_hard_timeout_s,
    )
    if transport is None:
        raise GsUsbError(
            f"failed to open candleLight hardware ISO-TP transport for channel {channel!r}"
        )
    return transport


def extract_gs_usb_device_from_python_can(bus: object) -> UsbDeviceLike | None:
    """Extract the underlying ``usb.core.Device`` from a native or ``python-can`` ``gs_usb`` bus."""
    clear_q = getattr(bus, "clear_rx_queue", None)
    if callable(clear_q):
        with contextlib.suppress(Exception):
            clear_q()
    direct_dev = getattr(bus, "usb_dev", None)
    if direct_dev is not None and isinstance(direct_dev, UsbDeviceLike):
        return direct_dev

    gs_wrapper = getattr(bus, "gs_usb", None)
    if gs_wrapper is None:
        return None
    q = getattr(gs_wrapper, "_gs_rx_batch_queue", None)
    if q is not None:
        q.clear()
    dev = getattr(gs_wrapper, "gs_usb", None)
    if dev is not None and isinstance(dev, UsbDeviceLike):
        return dev
    return None


__all__ = [
    "DEFAULT_RX_ID",
    "DEFAULT_TX_ID",
    "GS_ISOTP_CFG_ENABLE",
    "GS_ISOTP_CFG_EXTENDED_ID",
    "GS_ISOTP_CFG_HANDLE_NRC78",
    "GS_ISOTP_CFG_HW_FILTER",
    "GS_ISOTP_CFG_PAD_ENABLE",
    "GS_ISOTP_CMD_FLUSH",
    "GS_ISOTP_CMD_RECV_ONLY",
    "GS_ISOTP_CMD_REQUEST",
    "GS_ISOTP_CMD_SEND_ONLY",
    "GS_ISOTP_ERR_BAD_ARG",
    "GS_ISOTP_ERR_BAD_FRAME",
    "GS_ISOTP_ERR_CANCELLED",
    "GS_ISOTP_ERR_CAN_TX",
    "GS_ISOTP_ERR_N_BS_TIMEOUT",
    "GS_ISOTP_ERR_N_CR_TIMEOUT",
    "GS_ISOTP_ERR_OVERFLOW",
    "GS_ISOTP_ERR_PENDING_MAX",
    "GS_ISOTP_ERR_SEQ",
    "GS_ISOTP_ERR_TIMEOUT",
    "GS_ISOTP_ERR_WFT",
    "GS_ISOTP_FEAT_EXTENDED",
    "GS_ISOTP_FEAT_HW_FILTER",
    "GS_ISOTP_FEAT_NRC78",
    "GS_ISOTP_FEAT_STMIN_US",
    "GS_ISOTP_MAGIC",
    "GS_ISOTP_OK",
    "GS_ISOTP_PKT_MAGIC",
    "GS_ISOTP_PROTOCOL_VER",
    "GS_USB_BREQ_ISOTP_CONFIG",
    "GS_USB_BREQ_ISOTP_INFO",
    "GS_USB_BREQ_ISOTP_RESET",
    "CandleLightIsoTpInfo",
    "CandleLightIsoTpTransport",
    "extract_gs_usb_device_from_python_can",
    "open_candlelight_isotp_transport",
    "probe_candlelight_isotp",
    "probe_candlelight_isotp_checked",
    "try_open_candlelight_isotp_transport",
]

"""Hardware ISO 15765-2 (ISO-TP) USB transport for patched ``candleLight`` adapters."""

from __future__ import annotations

from dataclasses import dataclass
import logging
import struct
import sys
import time
from typing import Any, Callable

from nulz_gsusb.errors import (
    GsUsbDisconnectedError,
    GsUsbError,
    GsUsbTimeoutError,
    UsbControlTransferHungError,
)
from nulz_gsusb.usb_utils import (
    BITTIMING_STRUCT,
    BT_CONST_STRUCT,
    GS_CAN_MODE_RESET,
    GS_CAN_MODE_START,
    GS_USB_BREQ_BITTIMING,
    GS_USB_BREQ_BT_CONST,
    GS_USB_BREQ_HOST_FORMAT,
    GS_USB_BREQ_MODE,
    GS_USB_ENDPOINT_IN,
    GS_USB_ENDPOINT_OUT,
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

logger = logging.getLogger("nulz_gsusb.isotp")

DEFAULT_TX_ID = 0x7E0
DEFAULT_RX_ID = 0x7E8

# Hardware ISO-TP extension control requests (Interface 0, EP0)
GS_USB_BREQ_ISOTP_INFO = 0x50
GS_USB_BREQ_ISOTP_CONFIG = 0x51
GS_USB_BREQ_ISOTP_RESET = 0x52

GS_ISOTP_MAGIC = b"ISOT"
GS_ISOTP_PROTOCOL_VER = 1
GS_ISOTP_PKT_MAGIC = b"IT"

GS_ISOTP_FEAT_HW_FILTER = 1 << 0
GS_ISOTP_FEAT_NRC78 = 1 << 1
GS_ISOTP_FEAT_EXTENDED = 1 << 2
GS_ISOTP_FEAT_STMIN_US = 1 << 3

GS_ISOTP_CFG_ENABLE = 1 << 0
GS_ISOTP_CFG_EXTENDED_ID = 1 << 1
GS_ISOTP_CFG_PAD_ENABLE = 1 << 2
GS_ISOTP_CFG_HW_FILTER = 1 << 3
GS_ISOTP_CFG_HANDLE_NRC78 = 1 << 4

GS_ISOTP_CMD_REQUEST = 1
GS_ISOTP_CMD_SEND_ONLY = 2
GS_ISOTP_CMD_RECV_ONLY = 3
GS_ISOTP_CMD_FLUSH = 4

GS_ISOTP_OK = 0
GS_ISOTP_ERR_TIMEOUT = 1
GS_ISOTP_ERR_N_BS_TIMEOUT = 2
GS_ISOTP_ERR_N_CR_TIMEOUT = 3
GS_ISOTP_ERR_OVERFLOW = 4
GS_ISOTP_ERR_SEQ = 5
GS_ISOTP_ERR_WFT = 6
GS_ISOTP_ERR_BAD_FRAME = 7
GS_ISOTP_ERR_CAN_TX = 8
GS_ISOTP_ERR_BAD_ARG = 9
GS_ISOTP_ERR_PENDING_MAX = 10
GS_ISOTP_ERR_CANCELLED = 11

_STATUS_NAMES: dict[int, str] = {
    GS_ISOTP_OK: "OK",
    GS_ISOTP_ERR_TIMEOUT: "response timeout",
    GS_ISOTP_ERR_N_BS_TIMEOUT: "N_Bs timeout waiting for Flow Control",
    GS_ISOTP_ERR_N_CR_TIMEOUT: "N_Cr timeout waiting for Consecutive Frame",
    GS_ISOTP_ERR_OVERFLOW: "ISO-TP buffer overflow",
    GS_ISOTP_ERR_SEQ: "ISO-TP Consecutive Frame sequence mismatch",
    GS_ISOTP_ERR_WFT: "ISO-TP Flow Control WAIT limit exceeded",
    GS_ISOTP_ERR_BAD_FRAME: "malformed ISO-TP CAN frame",
    GS_ISOTP_ERR_CAN_TX: "CAN TX mailbox timeout / bus error",
    GS_ISOTP_ERR_BAD_ARG: "invalid ISO-TP command or length",
    GS_ISOTP_ERR_PENDING_MAX: "ECU stayed in NRC 0x78 ResponsePending beyond max_pending",
    GS_ISOTP_ERR_CANCELLED: "ISO-TP transaction cancelled",
}

_TIMEOUT_STATUSES = frozenset(
    {
        GS_ISOTP_ERR_TIMEOUT,
        GS_ISOTP_ERR_N_BS_TIMEOUT,
        GS_ISOTP_ERR_N_CR_TIMEOUT,
        GS_ISOTP_ERR_WFT,
        GS_ISOTP_ERR_PENDING_MAX,
    }
)

_INFO_STRUCT = struct.Struct("<4sHHIBBH")
_CONFIG_STRUCT = struct.Struct("<IIIBBBBHHHH")
_RESET_STRUCT = struct.Struct("<I")
_REQ_HDR_STRUCT = struct.Struct("<2sBBHH")
_RESP_HDR_STRUCT = struct.Struct("<2sBBHH")


@dataclass(frozen=True)
class CandleLightIsoTpInfo:
    """Capabilities reported by ``GS_USB_BREQ_ISOTP_INFO`` (``0x50``)."""

    version: int
    max_pdu_size: int
    features: int
    active: bool
    usb_mps: int


def probe_candlelight_isotp_checked(
    usb_dev: UsbDeviceLike,
    *,
    channel: int = 0,
    timeout_ms: int = 500,
    hard_timeout_s: float | None = None,
) -> CandleLightIsoTpInfo | None:
    """Probe ``GS_USB_BREQ_ISOTP_INFO`` and propagate ``UsbControlTransferHungError``."""
    try:
        raw = bytes(
            ctrl_transfer_bounded(
                usb_dev,
                USB_REQ_VENDOR_IFACE_IN,
                GS_USB_BREQ_ISOTP_INFO,
                int(channel) & 0xFFFF,
                0,
                _INFO_STRUCT.size,
                timeout_ms=timeout_ms,
                hard_timeout_s=hard_timeout_s,
            )
        )
    except UsbControlTransferHungError:
        raise
    except Exception:
        return None
    if len(raw) != _INFO_STRUCT.size:
        return None
    magic, version, max_pdu_size, features, active, usb_mps, _reserved = _INFO_STRUCT.unpack(raw)
    if magic != GS_ISOTP_MAGIC or version != GS_ISOTP_PROTOCOL_VER or max_pdu_size < 64:
        return None
    return CandleLightIsoTpInfo(
        version=version,
        max_pdu_size=max_pdu_size,
        features=features,
        active=bool(active),
        usb_mps=usb_mps or 32,
    )


def probe_candlelight_isotp(
    usb_dev: UsbDeviceLike,
    *,
    channel: int = 0,
    timeout_ms: int = 500,
    hard_timeout_s: float | None = None,
) -> CandleLightIsoTpInfo | None:
    """Probe whether an open ``gs_usb`` USB device supports the hardware ISO-TP extension."""
    try:
        return probe_candlelight_isotp_checked(
            usb_dev,
            channel=channel,
            timeout_ms=timeout_ms,
            hard_timeout_s=hard_timeout_s,
        )
    except UsbControlTransferHungError as exc:
        logger.warning("%s", exc)
        return None


class CandleLightIsoTpTransport:
    """PDU transport driving hardware ISO-TP inside patched ``candleLight`` firmware."""

    def __init__(
        self,
        usb_dev: UsbDeviceLike,
        *,
        info: CandleLightIsoTpInfo | None = None,
        channel: int = 0,
        bitrate: int = 500_000,
        tx_id: int = DEFAULT_TX_ID,
        rx_id: int = DEFAULT_RX_ID,
        is_extended_id: bool = False,
        pad_byte: int | None = 0x00,
        rx_block_size: int = 0,
        rx_st_min: int = 0,
        max_wft: int = 10,
        n_bs_ms: int = 1000,
        n_cr_ms: int = 1000,
        pending_ms: int = 5000,
        max_pending_ms: int = 30000,
        hw_filter: bool = True,
        handle_nrc78: bool = True,
        manage_bus: bool = True,
        macos_ep_reset: bool | None = None,
        release_fn: Callable[[], None] | None = None,
        clock: Callable[[], float] = time.monotonic,
        ep0_hard_timeout_s: float | None = None,
    ) -> None:
        self._dev = usb_dev
        self._channel = int(channel)
        self._bitrate = int(bitrate)
        self.tx_id = int(tx_id)
        self.rx_id = int(rx_id)
        self.is_extended_id = bool(is_extended_id)
        self._pad_byte = pad_byte
        self._rx_block_size = int(rx_block_size) & 0xFF
        self._rx_st_min = int(rx_st_min) & 0xFF
        self._max_wft = int(max_wft) & 0xFF
        self._n_bs_ms = max(1, min(65535, int(n_bs_ms)))
        self._n_cr_ms = max(1, min(65535, int(n_cr_ms)))
        self._pending_ms = max(1, min(65535, int(pending_ms)))
        self._max_pending_ms = max(1, min(65535, int(max_pending_ms)))
        self._hw_filter = bool(hw_filter)
        self._handle_nrc78 = bool(handle_nrc78)
        self._manage_bus = bool(manage_bus)
        self._macos_ep_reset = (sys.platform == "darwin") if macos_ep_reset is None else bool(macos_ep_reset)
        self._release_fn = release_fn
        self._clock = clock
        self._ep0_hard_timeout_s = ep0_hard_timeout_s
        self._seq = 0
        self._armed = False
        self._closed = False
        self._ep0_hung = False
        self._skip_stale_gs_usb = False
        self.last_elapsed_ms: float | None = None

        try:
            if info is not None:
                probed = info
            else:
                try:
                    probed = probe_candlelight_isotp_checked(
                        usb_dev,
                        channel=self._channel,
                        hard_timeout_s=self._ep0_hard_timeout_s,
                    )
                except UsbControlTransferHungError as exc:
                    self._ep0_hung = True
                    raise GsUsbDisconnectedError(str(exc)) from exc
            if probed is None:
                raise GsUsbError(
                    "candleLight device does not advertise hardware ISO-TP support (GS_USB_BREQ_ISOTP_INFO)"
                )
            self.info = probed

            if self._manage_bus:
                self._configure_and_start_bus()
            self._arm_isotp(enable=True)
        except Exception:
            self._closed = True
            if self._manage_bus and not self._ep0_hung:
                try:
                    self._ctrl_out(GS_USB_BREQ_MODE, MODE_STRUCT.pack(GS_CAN_MODE_RESET, 0), timeout_ms=500)
                except Exception:
                    pass
            # Never call release_fn()/dispose_resources() while an EP0 watchdog
            # thread is still blocked in libusb_control_transfer on this handle.
            if self._ep0_hung:
                self._release_fn = None
            elif self._release_fn is not None:
                rel = self._release_fn
                self._release_fn = None
                try:
                    rel()
                except Exception:
                    pass
            raise

    def __enter__(self) -> CandleLightIsoTpTransport:
        return self

    def __exit__(self, _exc_type: Any, _exc: Any, _tb: Any) -> None:
        self.close()

    def _ctrl_out(self, breq: int, payload: bytes, *, w_value: int | None = None, timeout_ms: int = 1000) -> None:
        val = self._channel if w_value is None else int(w_value)
        try:
            ctrl_transfer_bounded(
                self._dev,
                USB_REQ_VENDOR_IFACE_OUT,
                int(breq),
                val & 0xFFFF,
                0,
                payload,
                timeout_ms=int(timeout_ms),
                hard_timeout_s=self._ep0_hard_timeout_s,
            )
        except UsbControlTransferHungError as exc:
            self._ep0_hung = True
            raise GsUsbDisconnectedError(str(exc)) from exc
        except Exception as exc:
            if is_usb_disconnect_exc(exc):
                raise GsUsbDisconnectedError(f"candleLight USB disconnected during ctrl 0x{breq:02X}: {exc}") from exc
            if is_usb_timeout_exc(exc):
                raise GsUsbTimeoutError(f"candleLight USB ctrl 0x{breq:02X} timed out: {exc}") from exc
            raise GsUsbError(f"candleLight USB ctrl 0x{breq:02X} failed: {exc}") from exc

    def _ctrl_in(self, breq: int, length: int, *, w_value: int | None = None, timeout_ms: int = 1000) -> bytes:
        val = self._channel if w_value is None else int(w_value)
        try:
            return bytes(
                ctrl_transfer_bounded(
                    self._dev,
                    USB_REQ_VENDOR_IFACE_IN,
                    int(breq),
                    val & 0xFFFF,
                    0,
                    int(length),
                    timeout_ms=int(timeout_ms),
                    hard_timeout_s=self._ep0_hard_timeout_s,
                )
            )
        except UsbControlTransferHungError as exc:
            self._ep0_hung = True
            raise GsUsbDisconnectedError(str(exc)) from exc
        except Exception as exc:
            if is_usb_disconnect_exc(exc):
                raise GsUsbDisconnectedError(f"candleLight USB disconnected during ctrl 0x{breq:02X}: {exc}") from exc
            if is_usb_timeout_exc(exc):
                raise GsUsbTimeoutError(f"candleLight USB ctrl 0x{breq:02X} timed out: {exc}") from exc
            raise GsUsbError(f"candleLight USB ctrl 0x{breq:02X} failed: {exc}") from exc

    def _reset_macos_endpoints(self) -> None:
        set_alt = getattr(self._dev, "set_interface_altsetting", None)
        if not callable(set_alt):
            return
        try:
            hard_s = self._ep0_hard_timeout_s if self._ep0_hard_timeout_s is not None else 2.0
            if sys.platform == "darwin" or self._ep0_hard_timeout_s is not None:
                run_with_hard_timeout(
                    lambda: set_alt(0, 0),
                    hard_timeout_s=hard_s,
                    desc=f"USB SET_INTERFACE(0,0) reset on {format_usb_dev_addr(self._dev)}",
                )
            else:
                set_alt(0, 0)
        except UsbControlTransferHungError as exc:
            self._ep0_hung = True
            raise GsUsbDisconnectedError(str(exc)) from exc
        except Exception as exc:
            logger.debug("candleLight ISO-TP SET_INTERFACE(0,0) reset ignored: %s", exc)

    def _configure_and_start_bus(self) -> None:
        self._ctrl_out(GS_USB_BREQ_HOST_FORMAT, HOST_FORMAT_STRUCT.pack(0x0000BEEF), w_value=1)
        self._ctrl_out(GS_USB_BREQ_MODE, MODE_STRUCT.pack(GS_CAN_MODE_RESET, 0))
        bt_raw = self._ctrl_in(GS_USB_BREQ_BT_CONST, BT_CONST_STRUCT.size)
        if len(bt_raw) != BT_CONST_STRUCT.size:
            raise GsUsbError(f"unexpected GS_USB_BREQ_BT_CONST length {len(bt_raw)}")
        (
            _features,
            fclk_can,
            tseg1_min,
            tseg1_max,
            tseg2_min,
            tseg2_max,
            sjw_max,
            brp_min,
            brp_max,
            brp_inc,
        ) = BT_CONST_STRUCT.unpack(bt_raw)
        prop_seg, phase_seg1, phase_seg2, sjw, brp = compute_gs_usb_bittiming(
            fclk_can,
            self._bitrate,
            tseg1_min=tseg1_min,
            tseg1_max=tseg1_max,
            tseg2_min=tseg2_min,
            tseg2_max=tseg2_max,
            sjw_max=sjw_max,
            brp_min=brp_min,
            brp_max=brp_max,
            brp_inc=brp_inc,
        )
        self._ctrl_out(
            GS_USB_BREQ_BITTIMING,
            BITTIMING_STRUCT.pack(prop_seg, phase_seg1, phase_seg2, sjw, brp),
        )
        if self._macos_ep_reset:
            self._reset_macos_endpoints()
        self._ctrl_out(GS_USB_BREQ_MODE, MODE_STRUCT.pack(GS_CAN_MODE_START, 0))

    def _arm_isotp(self, *, enable: bool) -> None:
        flags = 0
        if enable:
            if self.is_extended_id and not (self.info.features & GS_ISOTP_FEAT_EXTENDED):
                raise GsUsbError(
                    "candleLight firmware does not advertise extended CAN ID support in hardware ISO-TP mode"
                )
            flags |= GS_ISOTP_CFG_ENABLE
            if self.is_extended_id:
                flags |= GS_ISOTP_CFG_EXTENDED_ID
            if self._pad_byte is not None:
                flags |= GS_ISOTP_CFG_PAD_ENABLE
            if self._hw_filter and (self.info.features & GS_ISOTP_FEAT_HW_FILTER):
                flags |= GS_ISOTP_CFG_HW_FILTER
            if self._handle_nrc78 and (self.info.features & GS_ISOTP_FEAT_NRC78):
                flags |= GS_ISOTP_CFG_HANDLE_NRC78
        payload = _CONFIG_STRUCT.pack(
            self.tx_id & (0x1FFFFFFF if self.is_extended_id else 0x7FF),
            self.rx_id & (0x1FFFFFFF if self.is_extended_id else 0x7FF),
            flags,
            (int(self._pad_byte) & 0xFF) if self._pad_byte is not None else 0x00,
            self._rx_block_size,
            self._rx_st_min,
            self._max_wft,
            self._n_bs_ms,
            self._n_cr_ms,
            self._pending_ms,
            self._max_pending_ms,
        )
        self._ctrl_out(GS_USB_BREQ_ISOTP_CONFIG, payload)
        if enable:
            try:
                verify = probe_candlelight_isotp_checked(
                    self._dev,
                    channel=self._channel,
                    timeout_ms=500,
                    hard_timeout_s=self._ep0_hard_timeout_s,
                )
            except UsbControlTransferHungError as exc:
                self._ep0_hung = True
                raise GsUsbDisconnectedError(str(exc)) from exc
            if verify is None or not verify.active:
                raise GsUsbError(
                    "candleLight hardware ISO-TP did not activate after GS_USB_BREQ_ISOTP_CONFIG "
                    "(verify CAN channel is started)"
                )
        self._armed = enable
        self._skip_stale_gs_usb = bool(enable and not self._manage_bus)

    def _reset_firmware_fsm(self) -> None:
        if self._ep0_hung:
            return
        try:
            self._ctrl_out(GS_USB_BREQ_ISOTP_RESET, _RESET_STRUCT.pack(0), timeout_ms=500)
        except Exception:
            pass

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _exchange(self, cmd: int, pdu: bytes, *, timeout_s: float) -> bytes:
        if self._closed or not self._armed:
            raise GsUsbError("candleLight hardware ISO-TP transport is not open")
        if len(pdu) > self.info.max_pdu_size:
            raise GsUsbError(
                f"ISO-TP PDU length {len(pdu)} exceeds adapter max_pdu_size {self.info.max_pdu_size}"
            )
        seq = self._next_seq()
        timeout_ms = max(1, min(65535, int(round(max(0.05, float(timeout_s)) * 1000.0))))
        pkt = _REQ_HDR_STRUCT.pack(GS_ISOTP_PKT_MAGIC, seq, cmd, len(pdu), timeout_ms) + pdu

        try:
            written = self._dev.write(GS_USB_ENDPOINT_OUT, pkt, timeout=max(1000, timeout_ms + 1000))
        except Exception as exc:
            if is_usb_disconnect_exc(exc):
                raise GsUsbDisconnectedError(f"candleLight USB write disconnected: {exc}") from exc
            if is_usb_timeout_exc(exc):
                self._reset_firmware_fsm()
                raise GsUsbTimeoutError(f"candleLight USB Bulk OUT timed out: {exc}") from exc
            raise GsUsbError(f"candleLight USB Bulk OUT failed: {exc}") from exc
        if written is not None and int(written) != len(pkt):
            self._reset_firmware_fsm()
            raise GsUsbError(
                f"short candleLight USB Bulk OUT write ({written}/{len(pkt)} bytes)"
            )

        wait_budget_ms = max(
            timeout_ms,
            self._max_pending_ms if (cmd == GS_ISOTP_CMD_REQUEST and self._handle_nrc78) else timeout_ms,
        )
        usb_read_timeout_ms = wait_budget_ms + 2000
        read_cap = _RESP_HDR_STRUCT.size + self.info.max_pdu_size + self.info.usb_mps

        deadline = self._clock() + (usb_read_timeout_ms / 1000.0)
        stale_discarded = 0
        zlp_discarded = 0
        seq_mismatch_discarded = 0
        mps = max(1, int(self.info.usb_mps))
        while True:
            rem_ms = max(100, int((deadline - self._clock()) * 1000.0))
            try:
                raw = bytes(self._dev.read(GS_USB_ENDPOINT_IN, read_cap, timeout=rem_ms))
            except Exception as exc:
                if is_usb_disconnect_exc(exc):
                    raise GsUsbDisconnectedError(f"candleLight USB read disconnected: {exc}") from exc
                if is_usb_timeout_exc(exc):
                    self._reset_firmware_fsm()
                    raise GsUsbTimeoutError(
                        f"candleLight hardware ISO-TP USB read timed out after {usb_read_timeout_ms / 1000.0:.2f}s"
                    ) from exc
                raise GsUsbError(f"candleLight USB Bulk IN failed: {exc}") from exc

            if len(raw) == 0:
                if zlp_discarded < 8 and self._clock() < deadline:
                    zlp_discarded += 1
                    continue
                raise GsUsbError("truncated candleLight ISO-TP response (0 bytes)")

            if len(raw) < _RESP_HDR_STRUCT.size:
                if self._skip_stale_gs_usb and stale_discarded < 256 and self._clock() < deadline:
                    stale_discarded += 1
                    continue
                raise GsUsbError(f"truncated candleLight ISO-TP response ({len(raw)} bytes)")

            magic, r_seq, status, rx_len, elapsed_100us = _RESP_HDR_STRUCT.unpack_from(raw, 0)
            if magic != GS_ISOTP_PKT_MAGIC and self._skip_stale_gs_usb:
                aligned_found = False
                for off in range(mps, len(raw) - _RESP_HDR_STRUCT.size + 1, mps):
                    c_magic, c_seq, c_status, c_rx_len, c_elapsed = _RESP_HDR_STRUCT.unpack_from(raw, off)
                    if (
                        c_magic == GS_ISOTP_PKT_MAGIC
                        and c_seq == seq
                        and c_rx_len <= self.info.max_pdu_size
                        and len(raw) - off - _RESP_HDR_STRUCT.size >= c_rx_len
                    ):
                        raw = raw[off:]
                        magic, r_seq, status, rx_len, elapsed_100us = (
                            c_magic,
                            c_seq,
                            c_status,
                            c_rx_len,
                            c_elapsed,
                        )
                        aligned_found = True
                        break
                if not aligned_found:
                    if stale_discarded < 256 and self._clock() < deadline:
                        stale_discarded += 1
                        continue
                    raise GsUsbError(f"invalid candleLight ISO-TP response magic: {magic!r}")
            elif magic != GS_ISOTP_PKT_MAGIC:
                raise GsUsbError(f"invalid candleLight ISO-TP response magic: {magic!r}")

            self._skip_stale_gs_usb = False
            if r_seq != seq:
                seq_mismatch_discarded += 1
                if seq_mismatch_discarded >= 32 or self._clock() >= deadline:
                    self._reset_firmware_fsm()
                    raise GsUsbTimeoutError(
                        f"candleLight ISO-TP sequence mismatch (got {r_seq}, expected {seq})"
                    )
                continue
            self.last_elapsed_ms = elapsed_100us / 10.0
            if status != GS_ISOTP_OK:
                desc = _STATUS_NAMES.get(status, f"status=0x{status:02X}")
                if status in _TIMEOUT_STATUSES:
                    raise GsUsbTimeoutError(f"candleLight HW ISO-TP {desc} (0x{self.rx_id:03X})")
                raise GsUsbError(f"candleLight HW ISO-TP error: {desc}")
            payload = raw[_RESP_HDR_STRUCT.size :]
            if len(payload) < rx_len:
                raise GsUsbError(
                    f"candleLight ISO-TP payload truncated: got {len(payload)}, header rx_len={rx_len}"
                )
            return payload[:rx_len]

    def request(self, pdu: bytes, *, timeout_s: float = 2.0) -> bytes:
        raw = bytes(pdu)
        if not raw:
            raise GsUsbError("cannot send empty diagnostic PDU")
        return self._exchange(GS_ISOTP_CMD_REQUEST, raw, timeout_s=timeout_s)

    def send_only(self, pdu: bytes, *, timeout_s: float = 2.0) -> None:
        raw = bytes(pdu)
        if not raw:
            raise GsUsbError("cannot send empty diagnostic PDU")
        self._exchange(GS_ISOTP_CMD_SEND_ONLY, raw, timeout_s=timeout_s)

    def recv_only(self, *, timeout_s: float = 2.0) -> bytes:
        return self._exchange(GS_ISOTP_CMD_RECV_ONLY, b"", timeout_s=timeout_s)

    def flush(self) -> None:
        if self._closed or not self._armed:
            return
        try:
            self._exchange(GS_ISOTP_CMD_FLUSH, b"", timeout_s=0.5)
        except Exception:
            self._reset_firmware_fsm()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._ep0_hung:
            self._release_fn = None
            return
        if self._manage_bus:
            reset_ok = False
            try:
                self._ctrl_out(GS_USB_BREQ_MODE, MODE_STRUCT.pack(GS_CAN_MODE_RESET, 0), timeout_ms=500)
                reset_ok = True
                self._armed = False
            except Exception:
                pass
            if not reset_ok and self._armed and not self._ep0_hung:
                try:
                    self._arm_isotp(enable=False)
                except Exception:
                    pass
        elif self._armed:
            last_disarm_exc: Exception | None = None
            for _attempt in range(2):
                if self._ep0_hung:
                    break
                try:
                    self._arm_isotp(enable=False)
                    last_disarm_exc = None
                    break
                except Exception as exc:
                    last_disarm_exc = exc
            if last_disarm_exc is not None:
                logger.warning(
                    "failed to disable candleLight hardware ISO-TP before returning borrowed gs_usb bus: %s",
                    last_disarm_exc,
                )
        if self._ep0_hung:
            self._release_fn = None
            return
        if self._release_fn is not None:
            rel = self._release_fn
            self._release_fn = None
            try:
                rel()
            except Exception:
                pass


def _open_isotp_transport(
    *,
    fail_closed: bool,
    channel: str | int = "0",
    bitrate: int = 500_000,
    tx_id: int = DEFAULT_TX_ID,
    rx_id: int = DEFAULT_RX_ID,
    is_extended_id: bool = False,
    bus: int | None = None,
    address: int | None = None,
    find_fn: Callable[..., list[Any]] | None = None,
    claim_fn: Callable[[Any], Callable[[], None]] | None = None,
    ep0_hard_timeout_s: float | None = None,
) -> CandleLightIsoTpTransport | None:
    if find_fn is None:
        try:
            import usb.core  # noqa: F401
        except ImportError as exc:
            if fail_closed:
                raise GsUsbError(
                    "pyusb is not installed (run with `uv run --with pyusb ...` or install pyusb)"
                ) from exc
            return None

    try:
        devs, target_idx = candidate_gs_usb_devices(channel, bus=bus, address=address, find_fn=find_fn)
    except Exception:
        if fail_closed:
            raise
        return None
    if not devs:
        if fail_closed:
            raise GsUsbError(f"no candleLight/gs_usb USB device found for channel {channel!r}")
        return None

    claimer = claim_fn or claim_usb_interface
    live_seen = 0
    last_claim_err: Exception | None = None
    hung_addrs: list[str] = []

    for dev in devs:
        try:
            release = claimer(dev)
        except Exception as exc:
            last_claim_err = exc
            if is_usb_busy_exc(exc):
                if live_seen == target_idx:
                    if fail_closed:
                        raise GsUsbError(
                            f"candleLight USB device for channel {channel!r} is busy: {exc}"
                        ) from exc
                    return None
                live_seen += 1
            continue
        try:
            info = probe_candlelight_isotp_checked(dev, channel=0, hard_timeout_s=ep0_hard_timeout_s)
        except UsbControlTransferHungError as exc:
            logger.warning("%s", exc)
            hung_addrs.append(format_usb_dev_addr(dev))
            continue
        if info is None:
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
                is_alive = True
            except UsbControlTransferHungError as exc:
                logger.warning("%s", exc)
                hung_addrs.append(format_usb_dev_addr(dev))
                continue
            except Exception:
                is_alive = False
            release()
            if is_alive:
                if live_seen == target_idx:
                    if fail_closed:
                        raise GsUsbError(
                            "candleLight device found, but it does not run hardware ISO-TP firmware "
                            "(GS_USB_BREQ_ISOTP_INFO not supported)"
                        )
                    return None
                live_seen += 1
            continue

        if live_seen != target_idx:
            release()
            live_seen += 1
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

    if hung_addrs:
        joined = ", ".join(hung_addrs)
        raise GsUsbDisconnectedError(
            f"candleLight/gs_usb USB device(s) at {joined} did not complete EP0 control transfer "
            "(unresponsive macOS USB handle or stale virtual port; reconnect the adapter or restart the USB bridge)"
        )
    if fail_closed:
        if last_claim_err is not None:
            raise GsUsbError(f"failed to claim candleLight USB interface 0: {last_claim_err}") from last_claim_err
        raise GsUsbError(f"no active candleLight/gs_usb USB device found for channel {channel!r}")
    return None


def try_open_candlelight_isotp_transport(
    *,
    channel: str | int = "0",
    bitrate: int = 500_000,
    tx_id: int = DEFAULT_TX_ID,
    rx_id: int = DEFAULT_RX_ID,
    is_extended_id: bool = False,
    bus: int | None = None,
    address: int | None = None,
    find_fn: Callable[..., list[Any]] | None = None,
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


def open_candlelight_isotp_transport(
    *,
    channel: str | int = "0",
    bitrate: int = 500_000,
    tx_id: int = DEFAULT_TX_ID,
    rx_id: int = DEFAULT_RX_ID,
    is_extended_id: bool = False,
    bus: int | None = None,
    address: int | None = None,
    find_fn: Callable[..., list[Any]] | None = None,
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
    assert transport is not None
    return transport


def extract_gs_usb_device_from_python_can(bus: Any) -> UsbDeviceLike | None:
    """Extract the underlying ``usb.core.Device`` from a native or ``python-can`` ``gs_usb`` bus."""
    clear_q = getattr(bus, "clear_rx_queue", None)
    if callable(clear_q):
        try:
            clear_q()
        except Exception:
            pass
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

"""Hardware ISO 15765-2 (ISO-TP) transport class for patched ``candleLight`` adapters."""

from __future__ import annotations

import contextlib
import logging
import sys
import time
from typing import TYPE_CHECKING, Self

from nulz_gsusb.errors import (
    GsUsbDisconnectedError,
    GsUsbError,
    GsUsbTimeoutError,
    UsbControlTransferHungError,
)
from nulz_gsusb.isotp_protocol import (
    CONFIG_STRUCT,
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
    GS_ISOTP_FEAT_EXTENDED,
    GS_ISOTP_FEAT_HW_FILTER,
    GS_ISOTP_FEAT_NRC78,
    GS_ISOTP_OK,
    GS_ISOTP_PKT_MAGIC,
    GS_USB_BREQ_ISOTP_CONFIG,
    GS_USB_BREQ_ISOTP_RESET,
    REQ_HDR_STRUCT,
    RESET_STRUCT,
    RESP_HDR_STRUCT,
    STATUS_NAMES,
    TIMEOUT_STATUSES,
    CandleLightIsoTpInfo,
    probe_candlelight_isotp_checked,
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
    compute_gs_usb_bittiming,
    ctrl_transfer_bounded,
    format_usb_dev_addr,
    is_usb_disconnect_exc,
    is_usb_timeout_exc,
    run_with_hard_timeout,
)

if TYPE_CHECKING:
    from collections.abc import Callable
    from types import TracebackType

logger = logging.getLogger("nulz_gsusb.isotp")

_MAX_ZLP_DISCARDS = 8
_MAX_STALE_DISCARDS = 256
_MAX_SEQ_MISMATCH_DISCARDS = 32


class CandleLightIsoTpTransport:
    """PDU transport driving hardware ISO-TP inside patched ``candleLight`` firmware."""

    def __init__(  # noqa: PLR0913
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
        self._macos_ep_reset = (
            (sys.platform == "darwin") if macos_ep_reset is None else bool(macos_ep_reset)
        )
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
            self.info = self._resolve_info(usb_dev, info)
            if self._manage_bus:
                self._configure_and_start_bus()
            self._arm_isotp(enable=True)
        except Exception:
            self._cleanup_after_init_error()
            raise

    def _is_ep0_hung(self) -> bool:
        return self._ep0_hung

    def _resolve_info(
        self, usb_dev: UsbDeviceLike, info: CandleLightIsoTpInfo | None
    ) -> CandleLightIsoTpInfo:
        if info is not None:
            return info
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
                "candleLight device does not advertise hardware ISO-TP support "
                "(GS_USB_BREQ_ISOTP_INFO)"
            )
        return probed

    def _cleanup_after_init_error(self) -> None:
        self._closed = True
        if self._manage_bus and not self._is_ep0_hung():
            with contextlib.suppress(Exception):
                self._ctrl_out(
                    GS_USB_BREQ_MODE,
                    MODE_STRUCT.pack(GS_CAN_MODE_RESET, 0),
                    timeout_ms=500,
                )
        # Never call release_fn()/dispose_resources() while an EP0 watchdog
        # thread is still blocked in libusb_control_transfer on this handle.
        if self._is_ep0_hung():
            self._release_fn = None
        elif self._release_fn is not None:
            rel = self._release_fn
            self._release_fn = None
            with contextlib.suppress(Exception):
                rel()

    def __enter__(self) -> Self:
        return self

    def __exit__(
        self,
        _exc_type: type[BaseException] | None,
        _exc: BaseException | None,
        _tb: TracebackType | None,
    ) -> None:
        self.close()

    def _ctrl_out(
        self,
        breq: int,
        payload: bytes,
        *,
        w_value: int | None = None,
        timeout_ms: int = 1000,
    ) -> None:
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
                raise GsUsbDisconnectedError(
                    f"candleLight USB disconnected during ctrl 0x{breq:02X}: {exc}"
                ) from exc
            if is_usb_timeout_exc(exc):
                raise GsUsbTimeoutError(
                    f"candleLight USB ctrl 0x{breq:02X} timed out: {exc}"
                ) from exc
            raise GsUsbError(f"candleLight USB ctrl 0x{breq:02X} failed: {exc}") from exc

    def _ctrl_in(
        self,
        breq: int,
        length: int,
        *,
        w_value: int | None = None,
        timeout_ms: int = 1000,
    ) -> bytes:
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
                raise GsUsbDisconnectedError(
                    f"candleLight USB disconnected during ctrl 0x{breq:02X}: {exc}"
                ) from exc
            if is_usb_timeout_exc(exc):
                raise GsUsbTimeoutError(
                    f"candleLight USB ctrl 0x{breq:02X} timed out: {exc}"
                ) from exc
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
        except Exception as exc:  # noqa: BLE001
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

    def _build_config_flags(self, *, enable: bool) -> int:
        if not enable:
            return 0
        if self.is_extended_id and not (self.info.features & GS_ISOTP_FEAT_EXTENDED):
            raise GsUsbError(
                "candleLight firmware does not advertise extended CAN ID support "
                "in hardware ISO-TP mode"
            )
        flags = GS_ISOTP_CFG_ENABLE
        if self.is_extended_id:
            flags |= GS_ISOTP_CFG_EXTENDED_ID
        if self._pad_byte is not None:
            flags |= GS_ISOTP_CFG_PAD_ENABLE
        if self._hw_filter and (self.info.features & GS_ISOTP_FEAT_HW_FILTER):
            flags |= GS_ISOTP_CFG_HW_FILTER
        if self._handle_nrc78 and (self.info.features & GS_ISOTP_FEAT_NRC78):
            flags |= GS_ISOTP_CFG_HANDLE_NRC78
        return flags

    def _arm_isotp(self, *, enable: bool) -> None:
        flags = self._build_config_flags(enable=enable)
        id_mask = 0x1FFFFFFF if self.is_extended_id else 0x7FF
        payload = CONFIG_STRUCT.pack(
            self.tx_id & id_mask,
            self.rx_id & id_mask,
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
        if self._is_ep0_hung():
            return
        with contextlib.suppress(Exception):
            self._ctrl_out(GS_USB_BREQ_ISOTP_RESET, RESET_STRUCT.pack(0), timeout_ms=500)

    def _next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _write_request(self, pkt: bytes, timeout_ms: int) -> None:
        try:
            written = self._dev.write(
                GS_USB_ENDPOINT_OUT, pkt, timeout=max(1000, timeout_ms + 1000)
            )
        except Exception as exc:
            if is_usb_disconnect_exc(exc):
                raise GsUsbDisconnectedError(f"candleLight USB write disconnected: {exc}") from exc
            if is_usb_timeout_exc(exc):
                self._reset_firmware_fsm()
                raise GsUsbTimeoutError(f"candleLight USB Bulk OUT timed out: {exc}") from exc
            raise GsUsbError(f"candleLight USB Bulk OUT failed: {exc}") from exc
        if written is not None and int(written) != len(pkt):
            self._reset_firmware_fsm()
            raise GsUsbError(f"short candleLight USB Bulk OUT write ({written}/{len(pkt)} bytes)")

    def _read_bulk_in(self, read_cap: int, rem_ms: int, usb_read_timeout_ms: int) -> bytes:
        try:
            return bytes(self._dev.read(GS_USB_ENDPOINT_IN, read_cap, timeout=rem_ms))
        except Exception as exc:
            if is_usb_disconnect_exc(exc):
                raise GsUsbDisconnectedError(f"candleLight USB read disconnected: {exc}") from exc
            if is_usb_timeout_exc(exc):
                self._reset_firmware_fsm()
                raise GsUsbTimeoutError(
                    "candleLight hardware ISO-TP USB read timed out after "
                    f"{usb_read_timeout_ms / 1000.0:.2f}s"
                ) from exc
            raise GsUsbError(f"candleLight USB Bulk IN failed: {exc}") from exc

    def _find_aligned_header(
        self, raw: bytes, seq: int, mps: int
    ) -> tuple[bytes, int, int, int, int] | None:
        for off in range(mps, len(raw) - RESP_HDR_STRUCT.size + 1, mps):
            c_magic, c_seq, c_status, c_rx_len, c_elapsed = RESP_HDR_STRUCT.unpack_from(raw, off)
            if (
                c_magic == GS_ISOTP_PKT_MAGIC
                and c_seq == seq
                and c_rx_len <= self.info.max_pdu_size
                and len(raw) - off - RESP_HDR_STRUCT.size >= c_rx_len
            ):
                return raw[off:], int(c_seq), int(c_status), int(c_rx_len), int(c_elapsed)
        return None

    def _decode_response_payload(
        self, raw: bytes, status: int, rx_len: int, elapsed_100us: int
    ) -> bytes:
        self.last_elapsed_ms = elapsed_100us / 10.0
        if status != GS_ISOTP_OK:
            desc = STATUS_NAMES.get(status, f"status=0x{status:02X}")
            if status in TIMEOUT_STATUSES:
                raise GsUsbTimeoutError(f"candleLight HW ISO-TP {desc} (0x{self.rx_id:03X})")
            raise GsUsbError(f"candleLight HW ISO-TP error: {desc}")
        payload = raw[RESP_HDR_STRUCT.size :]
        if len(payload) < rx_len:
            raise GsUsbError(
                f"candleLight ISO-TP payload truncated: got {len(payload)}, header rx_len={rx_len}"
            )
        return payload[:rx_len]

    def _exchange(self, cmd: int, pdu: bytes, *, timeout_s: float) -> bytes:
        if self._closed or not self._armed:
            raise GsUsbError("candleLight hardware ISO-TP transport is not open")
        if len(pdu) > self.info.max_pdu_size:
            raise GsUsbError(
                f"ISO-TP PDU length {len(pdu)} exceeds adapter max_pdu_size "
                f"{self.info.max_pdu_size}"
            )
        seq = self._next_seq()
        timeout_ms = max(1, min(65535, round(max(0.05, float(timeout_s)) * 1000.0)))
        pkt = REQ_HDR_STRUCT.pack(GS_ISOTP_PKT_MAGIC, seq, cmd, len(pdu), timeout_ms) + pdu
        self._write_request(pkt, timeout_ms)

        wait_budget_ms = max(
            timeout_ms,
            self._max_pending_ms
            if (cmd == GS_ISOTP_CMD_REQUEST and self._handle_nrc78)
            else timeout_ms,
        )
        usb_read_timeout_ms = wait_budget_ms + 2000
        read_cap = RESP_HDR_STRUCT.size + self.info.max_pdu_size + self.info.usb_mps
        deadline = self._clock() + (usb_read_timeout_ms / 1000.0)
        return self._await_response(seq, read_cap, usb_read_timeout_ms, deadline)

    def _parse_response_header(
        self,
        raw: bytes,
        seq: int,
        mps: int,
    ) -> tuple[bytes, int, int, int, int] | None:
        magic, r_seq, status, rx_len, elapsed_100us = RESP_HDR_STRUCT.unpack_from(raw, 0)
        if magic == GS_ISOTP_PKT_MAGIC:
            return raw, int(r_seq), int(status), int(rx_len), int(elapsed_100us)
        if not self._skip_stale_gs_usb:
            raise GsUsbError(f"invalid candleLight ISO-TP response magic: {magic!r}")
        return self._find_aligned_header(raw, seq, mps)

    def _await_response(
        self, seq: int, read_cap: int, usb_read_timeout_ms: int, deadline: float
    ) -> bytes:
        stale_discarded = 0
        zlp_discarded = 0
        seq_mismatch_discarded = 0
        mps = max(1, int(self.info.usb_mps))
        while True:
            rem_ms = max(100, int((deadline - self._clock()) * 1000.0))
            raw = self._read_bulk_in(read_cap, rem_ms, usb_read_timeout_ms)

            if len(raw) == 0:
                if zlp_discarded < _MAX_ZLP_DISCARDS and self._clock() < deadline:
                    zlp_discarded += 1
                    continue
                raise GsUsbError("truncated candleLight ISO-TP response (0 bytes)")

            if len(raw) < RESP_HDR_STRUCT.size:
                if (
                    self._skip_stale_gs_usb
                    and stale_discarded < _MAX_STALE_DISCARDS
                    and self._clock() < deadline
                ):
                    stale_discarded += 1
                    continue
                raise GsUsbError(f"truncated candleLight ISO-TP response ({len(raw)} bytes)")

            parsed = self._parse_response_header(raw, seq, mps)
            if parsed is None:
                if stale_discarded < _MAX_STALE_DISCARDS and self._clock() < deadline:
                    stale_discarded += 1
                    continue
                magic = raw[:2]
                raise GsUsbError(f"invalid candleLight ISO-TP response magic: {magic!r}")
            raw, r_seq, status, rx_len, elapsed_100us = parsed

            self._skip_stale_gs_usb = False
            if r_seq != seq:
                seq_mismatch_discarded += 1
                if seq_mismatch_discarded >= _MAX_SEQ_MISMATCH_DISCARDS or (
                    self._clock() >= deadline
                ):
                    self._reset_firmware_fsm()
                    raise GsUsbTimeoutError(
                        f"candleLight ISO-TP sequence mismatch (got {r_seq}, expected {seq})"
                    )
                continue
            return self._decode_response_payload(raw, status, rx_len, elapsed_100us)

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
        except Exception:  # noqa: BLE001
            self._reset_firmware_fsm()

    def _close_managed_bus(self) -> None:
        reset_ok = False
        with contextlib.suppress(Exception):
            self._ctrl_out(
                GS_USB_BREQ_MODE,
                MODE_STRUCT.pack(GS_CAN_MODE_RESET, 0),
                timeout_ms=500,
            )
            reset_ok = True
            self._armed = False
        if not reset_ok and self._armed and not self._is_ep0_hung():
            with contextlib.suppress(Exception):
                self._arm_isotp(enable=False)

    def _disarm_borrowed_bus(self) -> None:
        last_disarm_exc: Exception | None = None
        for _attempt in range(2):
            if self._is_ep0_hung():
                break
            try:
                self._arm_isotp(enable=False)
                last_disarm_exc = None
                break
            except Exception as exc:  # noqa: BLE001
                last_disarm_exc = exc
        if last_disarm_exc is not None:
            logger.warning(
                "failed to disable candleLight hardware ISO-TP before returning "
                "borrowed gs_usb bus: %s",
                last_disarm_exc,
            )

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._is_ep0_hung():
            self._release_fn = None
            return
        if self._manage_bus:
            self._close_managed_bus()
        elif self._armed:
            self._disarm_borrowed_bus()
        if self._is_ep0_hung():
            self._release_fn = None
            return
        if self._release_fn is not None:
            rel = self._release_fn
            self._release_fn = None
            with contextlib.suppress(Exception):
                rel()


__all__ = ["CandleLightIsoTpTransport"]

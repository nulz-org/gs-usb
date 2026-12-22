"""Unit tests for CandleLightIsoTpTransport and hardware ISO-TP probing."""

from __future__ import annotations

import struct
import threading

import pytest

from nulz_gsusb import (
    GS_ISOTP_CMD_FLUSH,
    GS_ISOTP_CMD_REQUEST,
    GS_ISOTP_ERR_TIMEOUT,
    GS_ISOTP_FEAT_HW_FILTER,
    GS_ISOTP_FEAT_NRC78,
    GS_ISOTP_MAGIC,
    GS_ISOTP_OK,
    GS_ISOTP_PKT_MAGIC,
    GS_ISOTP_PROTOCOL_VER,
    GS_USB_BREQ_BT_CONST,
    GS_USB_BREQ_ISOTP_CONFIG,
    GS_USB_BREQ_ISOTP_INFO,
    GS_USB_BREQ_MODE,
    CandleLightIsoTpTransport,
    GsUsbDisconnectedError,
    GsUsbError,
    GsUsbTimeoutError,
    NativeGsUsbBus,
    UsbControlTransferHungError,
    UsbDeviceLike,
    extract_gs_usb_device_from_python_can,
    open_candlelight_isotp_transport,
    probe_candlelight_isotp,
    probe_candlelight_isotp_checked,
    try_open_candlelight_isotp_transport,
)


class _FakeIsoTpDev:
    def __init__(
        self,
        *,
        supports_isotp: bool = True,
        bus: int = 128,
        address: int = 1,
        hang_info: bool = False,
        responses: list[bytes | Exception] | None = None,
    ) -> None:
        self.supports_isotp = supports_isotp
        self.bus = bus
        self.address = address
        self.hang_info = hang_info
        self.hang_info_after_config = False
        self.fail_config = False
        self.responses = list(responses or [])
        self.active = False
        self.ctrl_calls: list[tuple[int, int]] = []
        self.writes: list[bytes] = []
        self.alt_calls: list[tuple[int, int]] = []
        self._unblock = threading.Event()

    def set_interface_altsetting(self, interface: int, alternate_setting: int) -> None:
        self.alt_calls.append((interface, alternate_setting))

    def ctrl_transfer(
        self,
        bmRequestType: int,  # noqa: N803
        bRequest: int,  # noqa: N803
        wValue: int = 0,  # noqa: N803
        wIndex: int = 0,  # noqa: N803
        data_or_wLength: bytes | bytearray | int | None = None,  # noqa: N803
        timeout: int | None = None,
    ) -> bytes:
        del bmRequestType, wValue, wIndex, timeout
        req_len = (
            len(data_or_wLength)
            if isinstance(data_or_wLength, (bytes, bytearray))
            else int(data_or_wLength or 0)
        )
        self.ctrl_calls.append((bRequest, req_len))
        if bRequest == GS_USB_BREQ_ISOTP_INFO:
            if self.hang_info or (self.hang_info_after_config and self.active):
                self._unblock.wait(5.0)
            if not self.supports_isotp:
                raise RuntimeError("Pipe error / STALL")
            return struct.pack(
                "<4sHHIBBH",
                GS_ISOTP_MAGIC,
                GS_ISOTP_PROTOCOL_VER,
                512,
                GS_ISOTP_FEAT_HW_FILTER | GS_ISOTP_FEAT_NRC78,
                1 if self.active else 0,
                64,
                0,
            )
        if bRequest == GS_USB_BREQ_ISOTP_CONFIG:
            if self.fail_config:
                raise RuntimeError("Pipe error on ISOTP_CONFIG")
            assert isinstance(data_or_wLength, (bytes, bytearray))
            flags = struct.unpack_from("<I", bytes(data_or_wLength), 8)[0]
            self.active = bool(flags & 1)
            return b""
        if bRequest == GS_USB_BREQ_BT_CONST:
            return struct.pack("<10I", 0, 48_000_000, 1, 16, 1, 8, 4, 1, 1024, 1)
        if bRequest == GS_USB_BREQ_MODE:
            assert isinstance(data_or_wLength, (bytes, bytearray))
            mode = struct.unpack_from("<I", bytes(data_or_wLength), 0)[0]
            if mode == 0:
                self.active = False
            return b""
        return b""

    def write(self, endpoint: int, data: bytes, timeout: int | None = None) -> int:
        del endpoint, timeout
        self.writes.append(bytes(data))
        return len(data)

    def read(
        self,
        endpoint: int,
        size_or_buffer: int,
        timeout: int | None = None,
    ) -> bytes:
        del endpoint, size_or_buffer, timeout
        item = self.responses.pop(0)
        if isinstance(item, Exception):
            raise item
        assert isinstance(item, bytes)
        return item


def _pack_isotp_resp(seq: int, status: int, payload: bytes, elapsed_100us: int = 12) -> bytes:
    return (
        struct.pack("<2sBBHH", GS_ISOTP_PKT_MAGIC, seq, status, len(payload), elapsed_100us)
        + payload
    )


def test_probe_isotp_and_hung_handling() -> None:
    dev: UsbDeviceLike = _FakeIsoTpDev(supports_isotp=True)
    assert isinstance(dev, UsbDeviceLike)
    info = probe_candlelight_isotp(dev)
    assert info is not None
    assert info.version == 1
    assert info.max_pdu_size == 512

    stock = _FakeIsoTpDev(supports_isotp=False)
    assert probe_candlelight_isotp(stock) is None

    hung = _FakeIsoTpDev(hang_info=True)
    try:
        assert probe_candlelight_isotp(hung, hard_timeout_s=0.06) is None
        with pytest.raises(UsbControlTransferHungError):
            probe_candlelight_isotp_checked(hung, hard_timeout_s=0.06)
    finally:
        hung._unblock.set()


def test_isotp_request_response_and_timeout_status() -> None:
    dev = _FakeIsoTpDev(
        responses=[
            _pack_isotp_resp(1, GS_ISOTP_OK, b"\x50\xc0", elapsed_100us=45),
            _pack_isotp_resp(2, GS_ISOTP_ERR_TIMEOUT, b""),
            _pack_isotp_resp(3, GS_ISOTP_OK, b""),
        ]
    )
    released = False

    def _release() -> None:
        nonlocal released
        released = True

    with CandleLightIsoTpTransport(dev, manage_bus=True, release_fn=_release) as tr:
        resp = tr.request(b"\x10\xc0", timeout_s=1.0)
        assert resp == b"\x50\xc0"
        assert tr.last_elapsed_ms == pytest.approx(4.5)
        assert dev.writes[0][:4] == struct.pack(
            "<2sBB", GS_ISOTP_PKT_MAGIC, 1, GS_ISOTP_CMD_REQUEST
        )

        with pytest.raises(GsUsbTimeoutError):
            tr.request(b"\x21\x10", timeout_s=0.5)

        tr.flush()
        assert dev.writes[2][:4] == struct.pack("<2sBB", GS_ISOTP_PKT_MAGIC, 3, GS_ISOTP_CMD_FLUSH)

    assert released is True
    assert dev.active is False


def test_try_open_skips_hung_ghost_and_opens_live_adapter() -> None:
    ghost = _FakeIsoTpDev(hang_info=True, bus=128, address=1)
    live = _FakeIsoTpDev(supports_isotp=True, bus=128, address=2)
    released: list[int] = []

    def _claim(d: _FakeIsoTpDev):
        return lambda: released.append(d.address)

    try:
        tr = try_open_candlelight_isotp_transport(
            channel="0",
            find_fn=lambda **_kw: [ghost, live],
            claim_fn=_claim,
            ep0_hard_timeout_s=0.06,
        )
        assert tr is not None
        assert tr._dev is live
        tr.close()
        assert released == [2]
    finally:
        ghost._unblock.set()


def test_open_isotp_fail_closed_on_stock_and_hung() -> None:
    stock = _FakeIsoTpDev(supports_isotp=False, bus=128, address=1)
    with pytest.raises(GsUsbError, match="does not run hardware ISO-TP"):
        open_candlelight_isotp_transport(
            channel="0",
            find_fn=lambda **_kw: [stock],
            claim_fn=lambda _d: lambda: None,
        )

    ghost = _FakeIsoTpDev(hang_info=True, bus=128, address=1)
    try:
        with pytest.raises(GsUsbDisconnectedError):
            open_candlelight_isotp_transport(
                channel="0",
                find_fn=lambda **_kw: [ghost],
                claim_fn=lambda _d: lambda: None,
                ep0_hard_timeout_s=0.06,
            )
    finally:
        ghost._unblock.set()


def test_extract_gs_usb_device_from_native_bus() -> None:
    dev = _FakeIsoTpDev(supports_isotp=True)
    with NativeGsUsbBus(device=dev, bitrate=500_000, macos_ep1_recover=False) as bus:
        assert extract_gs_usb_device_from_python_can(bus) is dev


def test_isotp_hung_verify_never_releases_handle_and_ordinary_error_releases_once() -> None:
    # 1) Hung EP0 during post-config verify inside open_candlelight_isotp_transport
    # must never call release().
    hung_verify = _FakeIsoTpDev(supports_isotp=True, bus=128, address=5)
    hung_verify.hang_info_after_config = True
    rel_hung: list[str] = []
    try:
        with pytest.raises(GsUsbDisconnectedError):
            open_candlelight_isotp_transport(
                channel="0",
                find_fn=lambda **_kw: [hung_verify],
                claim_fn=lambda _d: lambda: rel_hung.append("hung"),
                ep0_hard_timeout_s=0.06,
            )
        assert rel_hung == []
    finally:
        hung_verify._unblock.set()

    # 2) Ordinary failure during ISOTP_CONFIG releases handle exactly once
    # (no leak, no double release).
    fail_cfg = _FakeIsoTpDev(supports_isotp=True, bus=128, address=6)
    fail_cfg.fail_config = True
    rel_fail: list[str] = []
    with pytest.raises(GsUsbError, match="Pipe error on ISOTP_CONFIG"):
        open_candlelight_isotp_transport(
            channel="0",
            find_fn=lambda **_kw: [fail_cfg],
            claim_fn=lambda _d: lambda: rel_fail.append("fail"),
        )
    assert rel_fail == ["fail"]


def test_isotp_manage_bus_resets_macos_endpoints_before_start() -> None:
    dev = _FakeIsoTpDev(supports_isotp=True)
    with CandleLightIsoTpTransport(dev, manage_bus=True, macos_ep_reset=True):
        assert dev.alt_calls == [(0, 0)]

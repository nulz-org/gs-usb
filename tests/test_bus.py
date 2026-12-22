"""Unit tests for NativeGsUsbBus and shared USB utilities."""

from __future__ import annotations

import struct
import threading
from dataclasses import dataclass

import pytest

from nulz_gsusb import (
    CAN_EFF_FLAG,
    GS_CAN_FEATURE_BATCH_RX,
    GS_CAN_MODE_HW_TIMESTAMP,
    GS_USB_BATCH_RX_READ_SIZE,
    GS_USB_BREQ_BITTIMING,
    GS_USB_BREQ_BT_CONST,
    GS_USB_BREQ_HOST_FORMAT,
    GS_USB_BREQ_MODE,
    GS_USB_NONE_ECHO_ID,
    GsUsbDisconnectedError,
    GsUsbError,
    GsUsbFrame,
    GsUsbTimeoutError,
    NativeGsUsbBus,
    UsbDeviceLike,
    candidate_gs_usb_devices,
    compute_gs_usb_bittiming,
    ctrl_transfer_bounded,
    probe_candlelight_isotp,
)
from nulz_gsusb.usb_utils import UsbCtrlTransferLike, is_usb_timeout_exc


class _FakeUsbTimeoutError(Exception):
    errno = 60
    backend_error_code = -7


class _FakeUsbDisconnectError(Exception):
    errno = 19
    backend_error_code = -4


class _FakeUsbDev:
    def __init__(
        self,
        features: int,
        reads: list[bytes | Exception] | None = None,
        *,
        bus: int = 128,
        address: int = 1,
        serial_number: str = "SN001",
        hang_breq: int | None = None,
        hang_set_alt: bool = False,
        alt_raises: Exception | None = None,
    ) -> None:
        self.features = features
        self.reads = list(reads or [])
        self.bus = bus
        self.address = address
        self.serial_number = serial_number
        self.hang_breq = hang_breq
        self.hang_set_alt = hang_set_alt
        self.alt_raises = alt_raises
        self.ctrl_calls: list[tuple[int, int, int, int, object]] = []
        self.read_sizes: list[int] = []
        self.writes: list[bytes] = []
        self.alt_calls: list[tuple[int, int]] = []
        self.reset_called = False
        self._unblock = threading.Event()

    def reset(self) -> None:
        self.reset_called = True
        raise AssertionError("libusb_reset_device() must never be called")

    def set_interface_altsetting(self, interface: int, alternate_setting: int) -> None:
        if self.hang_set_alt:
            self._unblock.wait(5.0)
        if self.alt_raises is not None:
            raise self.alt_raises
        self.alt_calls.append((interface, alternate_setting))

    def ctrl_transfer(
        self,
        bmRequestType: int,  # noqa: N803
        bRequest: int,  # noqa: N803
        wValue: int = 0,  # noqa: N803
        wIndex: int = 0,  # noqa: N803
        data_or_wLength: object = None,  # noqa: N803
        timeout: int | None = None,
    ) -> bytes:
        del timeout
        if self.hang_breq is not None and bRequest == self.hang_breq:
            self._unblock.wait(5.0)
        self.ctrl_calls.append((bmRequestType, bRequest, wValue, wIndex, data_or_wLength))
        if bRequest == GS_USB_BREQ_BT_CONST:
            return struct.pack("<10I", self.features, 48_000_000, 1, 16, 1, 8, 4, 1, 1024, 1)
        return b""

    def read(
        self,
        endpoint: int,
        size_or_buffer: int,
        timeout: int | None = None,
    ) -> bytes:
        del endpoint, timeout
        self.read_sizes.append(size_or_buffer)
        if not self.reads:
            raise _FakeUsbTimeoutError("Operation timed out")
        item = self.reads.pop(0)
        if isinstance(item, Exception):
            raise item
        assert isinstance(item, bytes)
        return item

    def write(self, endpoint: int, data: bytes, timeout: int | None = None) -> int:
        del endpoint, timeout
        self.writes.append(bytes(data))
        return len(data)


@dataclass
class _FakePythonCanMessage:
    arbitration_id: int
    data: bytearray | list[int]
    is_extended_id: bool = False
    is_remote_frame: bool = False
    is_error_frame: bool = False


def _pack_frame_ts(echo_id: int, arb_id: int, payload: bytes, ts_us: int = 1000) -> bytes:
    return struct.pack(
        "<IIBBBB8sI",
        echo_id,
        arb_id,
        len(payload),
        0,
        0,
        0,
        payload.ljust(8, b"\x00"),
        ts_us,
    )


def test_usb_device_like_protocol_conformance() -> None:
    dev: UsbDeviceLike = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP)
    assert isinstance(dev, UsbDeviceLike)

    class _Ep0OnlyDev:
        def ctrl_transfer(
            self,
            bmRequestType: int,  # noqa: N803
            bRequest: int,  # noqa: N803
            wValue: int = 0,  # noqa: N803
            wIndex: int = 0,  # noqa: N803
            data_or_wLength: object = None,  # noqa: N803
            timeout: int | None = None,
        ) -> bytes:
            del bmRequestType, bRequest, wValue, wIndex, data_or_wLength, timeout
            return b"ok"

    ep0_dev: UsbCtrlTransferLike = _Ep0OnlyDev()
    assert isinstance(ep0_dev, UsbCtrlTransferLike)
    assert ctrl_transfer_bounded(ep0_dev, 0xC1, 0x04, 0, 0, 4, hard_timeout_s=0.5) == b"ok"
    assert probe_candlelight_isotp(ep0_dev, hard_timeout_s=0.5) is None

    class _NoneWriteDev(_Ep0OnlyDev):
        def write(self, endpoint: int, data: bytes, timeout: int | None = None) -> None:
            del endpoint, data, timeout

        def read(self, endpoint: int, size_or_buffer: int, timeout: int | None = None) -> bytes:
            del endpoint, size_or_buffer, timeout
            return b""

    none_write_dev: UsbDeviceLike = _NoneWriteDev()
    assert isinstance(none_write_dev, UsbDeviceLike)


def test_compute_gs_usb_bittiming_exact() -> None:
    prop, ps1, ps2, sjw, brp = compute_gs_usb_bittiming(48_000_000, 500_000)
    tq = 1 + prop + ps1 + ps2
    assert 48_000_000 / (brp * tq) == pytest.approx(500_000, rel=0.001)
    assert sjw >= 1
    with pytest.raises(ValueError):
        compute_gs_usb_bittiming(0, 500_000)
    with pytest.raises(GsUsbError):
        compute_gs_usb_bittiming(48_000_000, 123_456_789)


def test_is_usb_timeout_exc_ignores_type_error() -> None:
    assert not is_usb_timeout_exc(TypeError("unexpected keyword argument 'timeout'"))
    assert is_usb_timeout_exc(_FakeUsbTimeoutError("timed out"))
    assert is_usb_timeout_exc(TimeoutError("timed out"))


def test_native_bus_batch_rx_and_stock_fallback() -> None:
    echo = _pack_frame_ts(0, 0x7E0, b"\x02\x10\xc0")
    rx1 = _pack_frame_ts(GS_USB_NONE_ECHO_ID, 0x7E8, b"\x02\x50\xc0", ts_us=2_500_000)
    rx2 = _pack_frame_ts(
        GS_USB_NONE_ECHO_ID,
        0x18DAF110 | CAN_EFF_FLAG,
        b"\xaa\xbb",
        ts_us=2_600_000,
    )

    dev = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP | GS_CAN_FEATURE_BATCH_RX, [echo + rx1 + rx2])
    released = False

    def _release() -> None:
        nonlocal released
        released = True

    with NativeGsUsbBus(
        device=dev,
        bitrate=500_000,
        macos_ep1_recover=True,
        release_fn=_release,
    ) as bus:
        assert bus.batch_rx_enabled is True
        assert bus.hw_timestamps is True
        assert bus.usb_dev is dev
        assert dev.reset_called is False
        assert dev.alt_calls == [(0, 0)]

        f1 = bus.recv(timeout=0.5)
        f2 = bus.recv(timeout=0.5)
        assert f1 is not None
        assert f1.arbitration_id == 0x7E8
        assert f1.data == b"\x02\x50\xc0"
        assert f1.timestamp == pytest.approx(2.5)
        assert f2 is not None
        assert f2.arbitration_id == 0x18DAF110
        assert f2.is_extended_id is True
        assert dev.read_sizes == [GS_USB_BATCH_RX_READ_SIZE]

        # Idle timeout triggers macOS SET_INTERFACE(0, 0) recovery.
        assert bus.recv(timeout=0.1) is None
        assert dev.alt_calls == [(0, 0), (0, 0)]

        bus.send(GsUsbFrame(arbitration_id=0x7E0, data=b"\x02\x10\xc0"))
        bus.send(_FakePythonCanMessage(arbitration_id=0x7DF, data=bytearray(b"\x02\x01\x00")))
        bus.send(_FakePythonCanMessage(arbitration_id=0x7DF, data=[0x02, 0x01, 0x05]))
        assert len(dev.writes) == 3

    assert released is True

    # Stock firmware without GS_CAN_FEATURE_BATCH_RX stays on single-frame 24 B reads.
    dev_stock = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP, [rx1])
    with NativeGsUsbBus(device=dev_stock, bitrate=500_000, macos_ep1_recover=False) as bus_stock:
        assert bus_stock.batch_rx_enabled is False
        frame = bus_stock.recv(timeout=0.5)
        assert frame is not None
        assert frame.arbitration_id == 0x7E8
        assert dev_stock.read_sizes == [24]


def test_candidate_probing_does_not_reset_non_target_adapter() -> None:
    dev0 = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP | GS_CAN_FEATURE_BATCH_RX, bus=128, address=1)
    dev1 = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP | GS_CAN_FEATURE_BATCH_RX, bus=128, address=2)
    released: list[int] = []

    def _claim(d: _FakeUsbDev):
        return lambda: released.append(d.address)

    with NativeGsUsbBus(
        channel="1",
        bitrate=500_000,
        macos_ep1_recover=False,
        find_fn=lambda **_kw: [dev0, dev1],
        claim_fn=_claim,
    ) as bus:
        assert bus.usb_dev is dev1
        assert [c[1] for c in dev0.ctrl_calls] == [GS_USB_BREQ_BT_CONST]
        assert released == [1]
        assert GS_USB_BREQ_HOST_FORMAT in [c[1] for c in dev1.ctrl_calls]
        assert GS_USB_BREQ_BITTIMING in [c[1] for c in dev1.ctrl_calls]
        assert GS_USB_BREQ_MODE in [c[1] for c in dev1.ctrl_calls]

    assert released == [1, 2]


def test_hung_ep0_never_releases_handle() -> None:
    rel_calls: list[str] = []

    # Hung during MODE(START) in __init__
    dev_init = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP, hang_breq=GS_USB_BREQ_MODE)
    try:
        with pytest.raises(GsUsbDisconnectedError):
            NativeGsUsbBus(
                device=dev_init,
                bitrate=500_000,
                macos_ep1_recover=False,
                ep0_hard_timeout_s=0.06,
                release_fn=lambda: rel_calls.append("init"),
            )
        assert rel_calls == []
    finally:
        dev_init._unblock.set()

    # Hung during SET_INTERFACE(0, 0) recovery after idle timeout
    dev_rec = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP, hang_set_alt=True)
    try:
        bus = NativeGsUsbBus(
            device=dev_rec,
            bitrate=500_000,
            macos_ep1_recover=False,
            ep0_hard_timeout_s=0.06,
            release_fn=lambda: rel_calls.append("rec"),
        )
        bus._macos_ep1_recover = True
        with pytest.raises(GsUsbDisconnectedError):
            bus.recv(timeout=0.05)
        bus.shutdown()
        assert rel_calls == []
    finally:
        dev_rec._unblock.set()

    # Hung during MODE(RESET) in shutdown()
    dev_sd = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP)
    try:
        bus2 = NativeGsUsbBus(
            device=dev_sd,
            bitrate=500_000,
            macos_ep1_recover=False,
            ep0_hard_timeout_s=0.06,
            release_fn=lambda: rel_calls.append("sd"),
        )
        dev_sd.hang_breq = GS_USB_BREQ_MODE
        bus2.shutdown()
        assert rel_calls == []
    finally:
        dev_sd._unblock.set()


def test_ctrl_errors_wrapped_into_gsusb_hierarchy() -> None:
    class _FailCtrlDev(_FakeUsbDev):
        def __init__(self, fail_exc: Exception) -> None:
            super().__init__(GS_CAN_MODE_HW_TIMESTAMP)
            self._fail_exc = fail_exc

        def ctrl_transfer(
            self,
            bmRequestType: int,  # noqa: N803
            bRequest: int,  # noqa: N803
            wValue: int = 0,  # noqa: N803
            wIndex: int = 0,  # noqa: N803
            data_or_wLength: object = None,  # noqa: N803
            timeout: int | None = None,
        ) -> bytes:
            if bRequest == GS_USB_BREQ_BITTIMING:
                raise self._fail_exc
            return super().ctrl_transfer(
                bmRequestType,
                bRequest,
                wValue,
                wIndex,
                data_or_wLength,
                timeout,
            )

    released: list[str] = []
    with pytest.raises(GsUsbDisconnectedError):
        NativeGsUsbBus(
            device=_FailCtrlDev(_FakeUsbDisconnectError("No such device")),
            macos_ep1_recover=False,
            release_fn=lambda: released.append("disc"),
        )
    with pytest.raises(GsUsbTimeoutError):
        NativeGsUsbBus(
            device=_FailCtrlDev(_FakeUsbTimeoutError("Operation timed out")),
            macos_ep1_recover=False,
            release_fn=lambda: released.append("to"),
        )
    with pytest.raises(GsUsbError):
        NativeGsUsbBus(
            device=_FailCtrlDev(RuntimeError("pipe error")),
            macos_ep1_recover=False,
            release_fn=lambda: released.append("pipe"),
        )
    assert released == ["disc", "to", "pipe"]


def test_recv_disconnect_raises_disconnected_error() -> None:
    dev = _FakeUsbDev(GS_CAN_MODE_HW_TIMESTAMP, [_FakeUsbDisconnectError("No such device")])
    with (
        NativeGsUsbBus(device=dev, bitrate=500_000, macos_ep1_recover=False) as bus,
        pytest.raises(GsUsbDisconnectedError),
    ):
        bus.recv(timeout=0.1)


def test_candidate_gs_usb_devices_parsing() -> None:
    d1 = _FakeUsbDev(0, bus=128, address=1, serial_number="AAA")
    d2 = _FakeUsbDev(0, bus=128, address=2, serial_number="BBB")

    def _find(*, bus=None, address=None):
        res = [d1, d2]
        if bus is not None:
            res = [d for d in res if d.bus == bus]
        if address is not None:
            res = [d for d in res if d.address == address]
        return res

    devs, idx = candidate_gs_usb_devices("1", find_fn=_find)
    assert devs == [d1, d2]
    assert idx == 1

    devs, idx = candidate_gs_usb_devices("128:2", find_fn=_find)
    assert devs == [d2]
    assert idx == 0

    devs, idx = candidate_gs_usb_devices("BBB", find_fn=_find)
    assert devs == [d2]
    assert idx == 0

    with pytest.raises(GsUsbError):
        candidate_gs_usb_devices("-1", find_fn=_find)
    with pytest.raises(GsUsbError):
        candidate_gs_usb_devices("UNKNOWN_SN", find_fn=_find)

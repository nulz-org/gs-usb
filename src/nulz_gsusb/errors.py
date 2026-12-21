"""Exception hierarchy for ``nulz_gsusb``."""

from __future__ import annotations


class GsUsbError(RuntimeError):
    """Base error raised for ``gs_usb`` / ``candleLight`` USB transport failures."""


class GsUsbDisconnectedError(GsUsbError):
    """Raised when the USB adapter disconnects or becomes unresponsive."""


class GsUsbTimeoutError(GsUsbError, TimeoutError):
    """Raised when a USB or hardware ISO-TP operation times out."""


class UsbControlTransferHungError(GsUsbTimeoutError):
    """Raised when a macOS USB EP0 control transfer ignores its timeout and blocks."""


__all__ = [
    "GsUsbDisconnectedError",
    "GsUsbError",
    "GsUsbTimeoutError",
    "UsbControlTransferHungError",
]

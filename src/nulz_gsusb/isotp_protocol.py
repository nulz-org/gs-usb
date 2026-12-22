"""Protocol constants, wire structs, and probing for hardware ISO-TP on ``candleLight``."""

from __future__ import annotations

import logging
import struct
from dataclasses import dataclass

from nulz_gsusb.errors import UsbControlTransferHungError
from nulz_gsusb.usb_utils import (
    USB_REQ_VENDOR_IFACE_IN,
    UsbCtrlTransferLike,
    ctrl_transfer_bounded,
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

MIN_ISOTP_PDU_SIZE = 64

STATUS_NAMES: dict[int, str] = {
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

TIMEOUT_STATUSES = frozenset(
    {
        GS_ISOTP_ERR_TIMEOUT,
        GS_ISOTP_ERR_N_BS_TIMEOUT,
        GS_ISOTP_ERR_N_CR_TIMEOUT,
        GS_ISOTP_ERR_WFT,
        GS_ISOTP_ERR_PENDING_MAX,
    }
)

INFO_STRUCT = struct.Struct("<4sHHIBBH")
CONFIG_STRUCT = struct.Struct("<IIIBBBBHHHH")
RESET_STRUCT = struct.Struct("<I")
REQ_HDR_STRUCT = struct.Struct("<2sBBHH")
RESP_HDR_STRUCT = struct.Struct("<2sBBHH")


@dataclass(frozen=True)
class CandleLightIsoTpInfo:
    """Capabilities reported by ``GS_USB_BREQ_ISOTP_INFO`` (``0x50``)."""

    version: int
    max_pdu_size: int
    features: int
    active: bool
    usb_mps: int


def probe_candlelight_isotp_checked(
    usb_dev: UsbCtrlTransferLike,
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
                INFO_STRUCT.size,
                timeout_ms=timeout_ms,
                hard_timeout_s=hard_timeout_s,
            )
        )
    except UsbControlTransferHungError:
        raise
    except Exception:  # noqa: BLE001
        return None
    if len(raw) != INFO_STRUCT.size:
        return None
    magic, version, max_pdu_size, features, active, usb_mps, _reserved = INFO_STRUCT.unpack(raw)
    if (
        magic != GS_ISOTP_MAGIC
        or version != GS_ISOTP_PROTOCOL_VER
        or max_pdu_size < MIN_ISOTP_PDU_SIZE
    ):
        return None
    return CandleLightIsoTpInfo(
        version=version,
        max_pdu_size=max_pdu_size,
        features=features,
        active=bool(active),
        usb_mps=usb_mps or 32,
    )


def probe_candlelight_isotp(
    usb_dev: UsbCtrlTransferLike,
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


__all__ = [
    "CONFIG_STRUCT",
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
    "INFO_STRUCT",
    "MIN_ISOTP_PDU_SIZE",
    "REQ_HDR_STRUCT",
    "RESET_STRUCT",
    "RESP_HDR_STRUCT",
    "STATUS_NAMES",
    "TIMEOUT_STATUSES",
    "CandleLightIsoTpInfo",
    "probe_candlelight_isotp",
    "probe_candlelight_isotp_checked",
]

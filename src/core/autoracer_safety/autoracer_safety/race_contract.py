from __future__ import annotations

from dataclasses import dataclass, field as dataclass_field
import math
import threading

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


COMMAND_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


NS = 1_000_000_000
FUTURE_TOLERANCE_NS = 50_000_000


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1.0e-9


def finite_stamp(stamp) -> bool:
    value = stamp_to_sec(stamp)
    return math.isfinite(value) and value >= 0.0


@dataclass
class TimedInput:
    message: object | None = None
    receipt_sec: float = -1.0
    source_stamp_sec: float = -1.0
    sequence: int = 0
    rejected_out_of_order: int = 0
    rejected_future: int = 0
    last_future_offset_sec: float = 0.0
    max_future_offset_sec: float = 0.0
    _lock: threading.RLock = dataclass_field(
        default_factory=threading.RLock, init=False, repr=False, compare=False
    )

    _receipt_ns: int = dataclass_field(default=-NS, init=False, repr=False)
    _source_ns: int = dataclass_field(default=-NS, init=False, repr=False)
    _failure: dict | None = dataclass_field(default=None, init=False, repr=False)

    def update(self, message, receipt_sec: float, source_stamp=None) -> bool:
        return (math.isfinite(receipt_sec) and receipt_sec >= 0
                and self.update_ns(message, round(receipt_sec * NS), source_stamp))

    def update_ns(self, message, receipt_ns: int, source_stamp=None) -> bool:
        if receipt_ns < 0:
            return False
        if source_stamp is None:
            stamp_ns = receipt_ns
        else:
            if source_stamp.sec < 0 or not 0 <= source_stamp.nanosec < NS:
                return False
            stamp_ns = source_stamp.sec * NS + source_stamp.nanosec
        with self._lock:
            if stamp_ns + 1 < self._source_ns:
                self.rejected_out_of_order += 1
                return False
            if stamp_ns - receipt_ns > FUTURE_TOLERANCE_NS:
                self.rejected_future += 1
                self.last_future_offset_sec = (stamp_ns - receipt_ns) / NS
                self.max_future_offset_sec = max(self.max_future_offset_sec, self.last_future_offset_sec)
                return False
            self._receipt_ns, self._source_ns = receipt_ns, stamp_ns
            self.receipt_sec, self.source_stamp_sec = receipt_ns / NS, stamp_ns / NS
            self.sequence += 1
            self.message = message
            return True

    def fresh(self, now_sec: float, receipt_timeout_sec: float,
              source_timeout_sec: float | None = None) -> bool:
        return (math.isfinite(now_sec) and now_sec >= 0
                and self.fresh_ns(round(now_sec * NS), receipt_timeout_sec, source_timeout_sec))

    def fresh_ns(self, now_ns: int, receipt_timeout_sec: float,
                 source_timeout_sec: float | None = None) -> bool:
        """Separate inclusive delivery and measurement deadlines on the ROS clock."""
        source_timeout = receipt_timeout_sec if source_timeout_sec is None else source_timeout_sec
        if now_ns < 0 or not all(math.isfinite(x) and x >= 0 for x in (receipt_timeout_sec, source_timeout)):
            return False
        with self._lock:
            received = now_ns - self._receipt_ns
            measured = now_ns - self._source_ns
            if (self.message is not None
                    and -FUTURE_TOLERANCE_NS <= received <= round(receipt_timeout_sec * NS)
                    and -FUTURE_TOLERANCE_NS <= measured <= round(source_timeout * NS)):
                self._failure = None
                return True
            # Freeze the decision before any concurrently delivered message can replace it.
            self._failure = {
                "now_sec": now_ns / NS, "timeout_sec": receipt_timeout_sec,
                "receipt_timeout_sec": receipt_timeout_sec, "source_timeout_sec": source_timeout,
                "receipt_sec": self.receipt_sec, "source_stamp_sec": self.source_stamp_sec,
                "receipt_age_sec": received / NS, "source_age_sec": measured / NS,
                "sequence": self.sequence, "rejected_out_of_order": self.rejected_out_of_order,
                "rejected_future": self.rejected_future,
                "last_future_offset_sec": self.last_future_offset_sec,
                "max_future_offset_sec": self.max_future_offset_sec,
            }
            return False

    def failure_snapshot(self) -> dict:
        with self._lock:
            return dict(self._failure or {})

    def clear(self) -> None:
        with self._lock:
            self.message = None
            self.receipt_sec = self.source_stamp_sec = -1.0
            self._receipt_ns = self._source_ns = -NS
            self._failure = None
            self.sequence = 0

"""
Pesan antarmuka modul path planning.

Semua pesan adalah dataclass beku dengan to_dict()/from_dict() dan
to_json()/from_json(), sehingga bisa dikirim lewat middleware apa pun
(ROS 2, socket, atau pemanggilan fungsi langsung) tanpa mengubah logika.

Konvensi:
    - Frame peta: ENU kampus (meter), sama dengan campus_map.pgm
      (origin -363.4422, -147.1297; 0.5 m/sel).
    - Sudut dalam radian, positif berlawanan arah jarum jam.
    - Frame relatif mobil: x ke depan, y ke kiri (meter).
"""

import json
import math
import warnings
from dataclasses import asdict, dataclass, field
from typing import Optional


# Status RouteResponse
STATUS_OK = "OK"
STATUS_NO_PATH = "NO_PATH"
STATUS_START_IN_COLLISION = "START_IN_COLLISION"
STATUS_INVALID_REQUEST = "INVALID_REQUEST"

VALID_STATUSES = (
    STATUS_OK,
    STATUS_NO_PATH,
    STATUS_START_IN_COLLISION,
    STATUS_INVALID_REQUEST,
)

# Toleransi selisih antara 'distance' dari vision dan jarak yang
# dihitung dari (x_rel, y_rel) sebelum peringatan dikeluarkan.
DISTANCE_CONSISTENCY_TOLERANCE_M = 1.0


def _finite(name, value):

    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(value)
    ):
        raise ValueError(f"{name} harus angka finite, bukan {value!r}.")

    return float(value)


def normalize_angle(angle):

    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class _JsonMixin:

    def to_dict(self):
        return asdict(self)

    def to_json(self):
        return json.dumps(self.to_dict(), ensure_ascii=False)

    @classmethod
    def from_json(cls, text):
        return cls.from_dict(json.loads(text))


# ============================================================
# INPUT
# ============================================================

@dataclass(frozen=True)
class VehiclePose(_JsonMixin):
    """Pose mobil di frame peta (dari modul integrasi/lokalisasi)."""

    x: float
    y: float
    heading: float

    def __post_init__(self):
        object.__setattr__(self, "x", _finite("x", self.x))
        object.__setattr__(self, "y", _finite("y", self.y))
        object.__setattr__(
            self, "heading", normalize_angle(_finite("heading", self.heading))
        )

    @classmethod
    def from_dict(cls, d):
        return cls(x=d["x"], y=d["y"], heading=d["heading"])


@dataclass(frozen=True)
class ObstacleReport(_JsonMixin):
    """
    Satu obstakel dari modul vision (melalui integrasi).

    x_rel, y_rel : posisi pusat obstakel relatif mobil (m),
                   x ke depan, y ke kiri. Ini sumber posisi utama.
    radius       : jari-jari obstakel (m), ATAU
    width        : lebar obstakel (m) -> radius = width / 2.
    distance     : jarak mobil -> obstakel (m) yang dilaporkan vision.
                   Hanya dipakai untuk cek konsistensi.
    obstacle_id  : identitas opsional dari vision.
    """

    x_rel: float
    y_rel: float
    radius: Optional[float] = None
    width: Optional[float] = None
    distance: Optional[float] = None
    obstacle_id: Optional[str] = None

    def __post_init__(self):

        object.__setattr__(self, "x_rel", _finite("x_rel", self.x_rel))
        object.__setattr__(self, "y_rel", _finite("y_rel", self.y_rel))

        if self.radius is None and self.width is None:
            raise ValueError("ObstacleReport butuh 'radius' atau 'width'.")

        for name in ("radius", "width", "distance"):
            value = getattr(self, name)
            if value is not None:
                value = _finite(name, value)
                if value < 0:
                    raise ValueError(f"{name} tidak boleh negatif.")
                object.__setattr__(self, name, value)

        if self.effective_radius <= 0:
            raise ValueError("Ukuran obstakel harus lebih dari nol.")

        if self.distance is not None:
            computed = math.hypot(self.x_rel, self.y_rel)
            if abs(self.distance - computed) > DISTANCE_CONSISTENCY_TOLERANCE_M:
                warnings.warn(
                    f"Jarak obstakel {self.obstacle_id or ''} dari vision "
                    f"({self.distance:.2f} m) berbeda dari posisi relatif "
                    f"({computed:.2f} m). Posisi relatif yang dipakai.",
                    stacklevel=2,
                )

    @property
    def effective_radius(self):
        """Radius yang dipakai planner (radius, atau width / 2)."""

        if self.radius is not None:
            return self.radius

        return self.width / 2.0

    @classmethod
    def from_dict(cls, d):
        return cls(
            x_rel=d["x_rel"],
            y_rel=d["y_rel"],
            radius=d.get("radius"),
            width=d.get("width"),
            distance=d.get("distance"),
            obstacle_id=d.get("obstacle_id"),
        )


@dataclass(frozen=True)
class GoalRequest(_JsonMixin):
    """
    Tujuan rute: ID checkpoint kampus (0-54) ATAU koordinat peta.

    heading opsional. Bila kosong, planner memilih heading goal yang
    bisa dicapai dari heading start (kelipatan langkah zero-turn).
    """

    checkpoint_id: Optional[int] = None
    x: Optional[float] = None
    y: Optional[float] = None
    heading: Optional[float] = None

    def __post_init__(self):

        has_id = self.checkpoint_id is not None
        has_xy = self.x is not None and self.y is not None

        if has_id == has_xy:
            raise ValueError(
                "GoalRequest butuh checkpoint_id ATAU (x, y), tidak keduanya."
            )

        if has_id:
            if isinstance(self.checkpoint_id, bool) or not isinstance(
                self.checkpoint_id, int
            ):
                raise ValueError("checkpoint_id harus bilangan bulat.")

        else:
            object.__setattr__(self, "x", _finite("x", self.x))
            object.__setattr__(self, "y", _finite("y", self.y))

        if self.heading is not None:
            object.__setattr__(
                self, "heading", normalize_angle(_finite("heading", self.heading))
            )

    @classmethod
    def from_dict(cls, d):
        return cls(
            checkpoint_id=d.get("checkpoint_id"),
            x=d.get("x"),
            y=d.get("y"),
            heading=d.get("heading"),
        )


# ============================================================
# OUTPUT
# ============================================================

@dataclass(frozen=True)
class Waypoint(_JsonMixin):
    """
    Titik rute di frame peta.

    heading adalah orientasi BODI mobil di titik ini. Pada gerak
    diagonal/crab (4WIS) heading tidak sama dengan arah gerak: mobil
    bergerak lurus dari waypoint sebelumnya ke waypoint ini sambil
    mempertahankan heading.
    """

    x: float
    y: float
    heading: float

    @classmethod
    def from_dict(cls, d):
        return cls(x=float(d["x"]), y=float(d["y"]), heading=float(d["heading"]))


@dataclass(frozen=True)
class RouteResponse(_JsonMixin):
    """
    Jawaban modul path planning ke integrasi/kendali.

    status         : OK | NO_PATH | START_IN_COLLISION | INVALID_REQUEST
    route_id       : nomor urut rute (naik setiap rute baru diterbitkan)
    is_replan      : True bila hasil replan
    waypoints      : rute dari pose mobil sekarang sampai goal (kosong
                     bila status bukan OK)
    compute_time_s : waktu komputasi planner (s)
    message        : keterangan singkat (strategi yang dipakai / alasan gagal)
    """

    status: str
    route_id: int
    is_replan: bool
    waypoints: tuple = field(default_factory=tuple)
    compute_time_s: float = 0.0
    message: str = ""

    def __post_init__(self):

        if self.status not in VALID_STATUSES:
            raise ValueError(f"Status tidak dikenal: {self.status}")

        object.__setattr__(self, "waypoints", tuple(self.waypoints))

    @property
    def ok(self):
        return self.status == STATUS_OK

    def to_dict(self):
        return {
            "status": self.status,
            "route_id": self.route_id,
            "is_replan": self.is_replan,
            "waypoints": [w.to_dict() for w in self.waypoints],
            "compute_time_s": self.compute_time_s,
            "message": self.message,
        }

    @classmethod
    def from_dict(cls, d):
        return cls(
            status=d["status"],
            route_id=int(d["route_id"]),
            is_replan=bool(d["is_replan"]),
            waypoints=tuple(Waypoint.from_dict(w) for w in d.get("waypoints", [])),
            compute_time_s=float(d.get("compute_time_s", 0.0)),
            message=d.get("message", ""),
        )

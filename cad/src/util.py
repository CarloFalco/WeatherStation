"""Primitive e strutture dati comuni."""
import math
from dataclasses import dataclass, field

from build123d import (Align, Box, Cylinder, Cone, Plane, Polygon, Pos, RegularPolygon,
                       Rot, extrude, make_face, Polyline, revolve, Axis)

MIN = (Align.CENTER, Align.CENTER, Align.MIN)


def cyl(r, z0, z1, x=0, y=0):
    return Pos(x, y, z0) * Cylinder(r, z1 - z0, align=MIN)


def ring(ri, ro, z0, z1, x=0, y=0):
    return cyl(ro, z0, z1, x, y) - cyl(ri, z0 - 1, z1 + 1, x, y)


def box(x0, x1, y0, y1, z0, z1):
    return Pos(x0, y0, z0) * Box(x1 - x0, y1 - y0, z1 - z0, align=(Align.MIN,) * 3)


def cyl_x(r, x0, x1, y=0, z=0):
    return Pos(x0, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0, align=MIN)


def cyl_y(r, y0, y1, x=0, z=0):
    return Pos(x, y0, z) * Rot(-90, 0, 0) * Cylinder(r, y1 - y0, align=MIN)


def hexprism(af, z0, z1, x=0, y=0):
    """Prisma esagonale con chiave af."""
    return Pos(x, y, z0) * extrude(RegularPolygon(af / math.sqrt(3), 6), z1 - z0)


def polar(r, ang):
    a = math.radians(ang)
    return r * math.cos(a), r * math.sin(a)


def prisma_xz(punti, y0, y1):
    """Estrude in Y un poligono definito da punti (x, z)."""
    faccia = make_face(Polyline(*[(x, y0, z) for x, z in punti], close=True))
    return extrude(faccia, amount=y1 - y0, dir=(0, 1, 0))


def prisma_yz(punti, x0, x1):
    """Estrude in X un poligono definito da punti (y, z)."""
    faccia = make_face(Polyline(*[(x0, y, z) for y, z in punti], close=True))
    return extrude(faccia, amount=x1 - x0, dir=(1, 0, 0))


def rivoluzione(punti):
    """Solido di rivoluzione attorno a Z da un profilo di punti (r, z)."""
    faccia = make_face(Polyline(*[(r, 0, z) for r, z in punti], close=True))
    return revolve(faccia, axis=Axis.Z)


@dataclass
class Pezzo:
    """Pezzo da stampare. `stampa` = rotazione (rx, ry, rz) per metterlo sul piatto."""
    nome: str
    solido: object
    qta: int = 1
    materiale: str = "ASA"
    stampa: tuple = (0, 0, 0)


@dataclass
class Voce:
    """Elemento di un assieme. gruppo: 'fisso' o 'rotante'."""
    nome: str
    solido: object
    colore: tuple
    densita: float
    gruppo: str = "fisso"
    stampato: bool = False
    punta: object = None      # solido davanti alla punta di una vite: deve restare libero


@dataclass
class Assieme:
    nome: str
    voci: list
    rotazione_completa: bool = False
    contatti: set = field(default_factory=set)     # coppie che si toccano per costruzione

    def voce(self, nome):
        return next(v for v in self.voci if v.nome == nome)

    def gruppo(self, g):
        return [v for v in self.voci if v.gruppo == g]

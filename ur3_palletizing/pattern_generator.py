#!/usr/bin/env python3
"""
pattern_generator.py
--------------------
Genera la lista de poses cartesianas de un patron de paletizado parametrizable
a partir de una configuracion (filas x columnas x capas, tamano de caja, origen
del pallet y altura de approach).

Esta es una funcion PURA (sin dependencias de ROS) para que se pueda probar
de forma aislada con `ros2 run ur3_palletizing pattern_demo` y tambien
importarse desde otros modulos.
"""
import sys
import math
import yaml
from dataclasses import dataclass, field
from typing import List, Tuple


@dataclass
class CajaPose:
    """Pose deseada del TCP del robot para depositar una caja."""
    idx: int          # Numero de orden de la caja
    fila: int         # Fila en el pallet (0..N-1)
    columna: int      # Columna en el pallet (0..M-1)
    capa: int         # Capa vertical (0..K-1)
    x: float          # Coordenada X (m) en el frame world
    y: float          # Coordenada Y (m) en el frame world
    z: float          # Coordenada Z (m) en el frame world (altura del TCP)
    yaw: float = 0.0  # Rotacion alrededor de Z (rad)

    def __repr__(self):
        return (f"Caja {self.idx:2d} | F{self.fila} C{self.columna} L{self.capa}"
                f" | xyz=({self.x:.3f}, {self.y:.3f}, {self.z:.3f})"
                f" | yaw={math.degrees(self.yaw):+.1f}°")


@dataclass
class PalletConfig:
    """Configuracion completa de un patron de paletizado."""
    filas: int = 3
    columnas: int = 3
    capas: int = 2
    box_size_x: float = 0.06   # tamano caja eje X (m)
    box_size_y: float = 0.06   # tamano caja eje Y (m)
    box_size_z: float = 0.04   # tamano caja eje Z (altura) (m)
    pallet_origin: Tuple[float, float, float] = (0.30, 0.20, 0.00)
    approach_height: float = 0.10
    rotacion_alterna: bool = False  # rota 90 deg cada capa (para mejor agarre del montaje)


def cargar_config(path_yaml: str) -> PalletConfig:
    """Carga la configuracion del paletizado desde un YAML."""
    with open(path_yaml, 'r') as f:
        data = yaml.safe_load(f)

    pallet_origin = tuple(data.get('pallet_origin', [0.30, 0.20, 0.00]))

    return PalletConfig(
        filas=data.get('filas', 3),
        columnas=data.get('columnas', 3),
        capas=data.get('capas', 2),
        box_size_x=data.get('box_size_x', 0.06),
        box_size_y=data.get('box_size_y', 0.06),
        box_size_z=data.get('box_size_z', 0.04),
        pallet_origin=pallet_origin,
        approach_height=data.get('approach_height', 0.10),
        rotacion_alterna=data.get('rotacion_alterna', False),
    )


def generar_patron(cfg: PalletConfig) -> List[CajaPose]:
    """
    Devuelve la lista ORDENADA de poses para apilar las cajas, capa por capa.

    Orden de apilado:
        1. Primero la capa 0 entera (orden: por filas, dentro de cada fila por columnas).
        2. Despues la capa 1 entera.
        3. ... etc.

    El origen del pallet (cfg.pallet_origin) es la esquina inferior
    izquierda de la primera capa. Cada caja se coloca centrada en su
    rejilla.
    """
    poses: List[CajaPose] = []
    idx = 0

    ox, oy, oz = cfg.pallet_origin

    for capa in range(cfg.capas):
        # Si la rotacion alterna esta activa, las capas pares y impares
        # alternan orientacion (esto da mejor estabilidad estructural en
        # apilado real). Para el paletizado academico lo dejamos opcional.
        yaw_capa = math.radians(90.0) if (cfg.rotacion_alterna and capa % 2 == 1) else 0.0

        for fila in range(cfg.filas):
            for columna in range(cfg.columnas):
                # Centro de la celda de la rejilla en el frame world.
                x = ox + cfg.box_size_x * (columna + 0.5)
                y = oy + cfg.box_size_y * (fila + 0.5)
                # La altura del TCP cuando deposita es el techo de la caja en esa capa.
                z = oz + cfg.box_size_z * (capa + 1)

                poses.append(CajaPose(
                    idx=idx, fila=fila, columna=columna, capa=capa,
                    x=x, y=y, z=z, yaw=yaw_capa
                ))
                idx += 1

    return poses


def main():
    """Punto de entrada para `ros2 run ur3_palletizing pattern_demo`.

    Imprime por pantalla el patron generado a partir del YAML por defecto.
    Sirve para validar a ojo que la configuracion es la deseada antes de
    enviar nada al robot.
    """
    if len(sys.argv) > 1:
        cfg_path = sys.argv[1]
    else:
        # Por defecto, intentar leer la config instalada.
        try:
            from ament_index_python.packages import get_package_share_directory
            cfg_path = (get_package_share_directory('ur3_palletizing')
                        + '/config/palletizing.yaml')
        except Exception:
            cfg_path = 'config/palletizing.yaml'

    print(f"\n=== Patron de paletizado ===")
    print(f"Config: {cfg_path}\n")

    cfg = cargar_config(cfg_path)
    print(f"Dimensiones: {cfg.filas} filas x {cfg.columnas} columnas x {cfg.capas} capas")
    print(f"Total de cajas: {cfg.filas * cfg.columnas * cfg.capas}")
    print(f"Origen pallet: {cfg.pallet_origin}")
    print(f"Tamano caja (m): "
          f"{cfg.box_size_x} x {cfg.box_size_y} x {cfg.box_size_z}")
    print(f"Rotacion alterna: {cfg.rotacion_alterna}\n")

    poses = generar_patron(cfg)
    for p in poses:
        print(p)

    print(f"\nTotal de poses generadas: {len(poses)}")


if __name__ == '__main__':
    main()

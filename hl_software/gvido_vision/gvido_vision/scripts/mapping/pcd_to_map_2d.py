"""Преобразует бинарное облако Point-LIO в карту препятствий PGM и YAML."""

from math import isfinite
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node


def read_xyz(path):
    """Читает координаты из несжатого бинарного PCD с учётом полей записи."""
    header = {}
    with path.open('rb') as stream:
        for raw in stream:
            line = raw.decode('ascii').split('#', 1)[0].split()
            if not line:
                continue
            key, *values = line
            header[key] = values
            if key == 'DATA':
                break
        if header.get('DATA') != ['binary']:
            raise ValueError('Ожидается несжатый PCD с DATA binary, как на выходе Point-LIO.')
        fields = header['FIELDS']
        formats = {'F': 'f', 'I': 'i', 'U': 'u'}
        dtype = np.dtype([
            (name, f'<{formats[kind]}{size}', (int(count),))
            for name, kind, size, count in zip(
                fields, header['TYPE'], header['SIZE'],
                header.get('COUNT', ['1'] * len(fields)), strict=True,
            )
        ])
        if any(name not in dtype.names or dtype[name].shape != (1,) for name in ('x', 'y', 'z')):
            raise ValueError('В PCD должны быть скалярные поля x, y и z.')
        expected_points = int(header['POINTS'][0])
        points = np.fromfile(stream, dtype=dtype)
        if len(points) != expected_points:
            raise ValueError('Размер бинарного облака не совпадает с POINTS в заголовке.')
    return (points[name][:, 0].astype(np.float64) for name in ('x', 'y', 'z'))


def filter_isolated_cells(occupied, min_neighbors):
    """Фильтрует ячейки по восьми соседям, включая диагональные."""
    if min_neighbors == 0:
        return occupied
    height, width = occupied.shape
    padded = np.pad(occupied, 1)
    neighbors = np.zeros(occupied.shape, dtype=np.uint8)
    for row in range(3):
        for col in range(3):
            neighbors += padded[row:row + height, col:col + width]
    return occupied & ((neighbors - occupied) >= min_neighbors)


def project_cloud(pcd, lidar_height, min_height, max_height, resolution, min_points,
                  *, min_neighbors=1):
    """Проецирует срез на XY и оставляет клетки без наблюдений неизвестными."""
    x, y, z = read_xyz(pcd)
    height = z + lidar_height
    selected = np.isfinite(x) & np.isfinite(y) & (height >= min_height) & (height <= max_height)
    if not selected.any():
        raise ValueError('В выбранном диапазоне высоты нет точек.')

    x, y = x[selected], y[selected]
    origin_x = (np.floor(x.min() / resolution) - 1) * resolution
    origin_y = (np.floor(y.min() / resolution) - 1) * resolution
    width = int(np.floor((x.max() - origin_x) / resolution)) + 2
    height = int(np.floor((y.max() - origin_y) / resolution)) + 2
    if width * height > 25_000_000:
        raise ValueError('Сетка превышает 25 млн ячеек. Проверь выбросы или увеличь resolution.')

    col = np.floor((x - origin_x) / resolution).astype(np.intp)
    row = np.floor((y - origin_y) / resolution).astype(np.intp)
    counts = np.bincount(row * width + col, minlength=height * width).reshape(height, width)
    occupied = counts >= min_points
    if not occupied.any():
        raise ValueError('В срезе нет ячеек с заданным min_points.')
    occupied = filter_isolated_cells(occupied, min_neighbors)
    if not occupied.any():
        raise ValueError('Фильтр удалил все занятые ячейки. Уменьши min_neighbors.')
    return np.where(occupied, 0, 205).astype(np.uint8)[::-1], origin_x, origin_y


def save_map(base, pixels, origin_x, origin_y, resolution, lidar_height, min_height, max_height):
    """Записывает пару файлов без перезаписи уже существующей карты."""
    pgm = base.with_name(base.name + '.pgm')
    yaml = base.with_name(base.name + '.yaml')
    height, width = pixels.shape
    created = []
    try:
        with pgm.open('xb') as stream:
            created.append(pgm)
            stream.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
            stream.write(pixels.tobytes())
        with yaml.open('x', encoding='utf-8') as stream:
            created.append(yaml)
            stream.write(
                f'# Лидар: {lidar_height:g} м. Срез над полом: {min_height:g}–{max_height:g} м.\n'
                f'image: "{pgm.name}"\nmode: trinary\nresolution: {resolution}\n'
                f'origin: [{origin_x:.10g}, {origin_y:.10g}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'
            )
    except OSError:
        for path in reversed(created):
            path.unlink(missing_ok=True)
        raise
    return yaml


class PcdToMap(Node):
    """Однократно конвертирует карту по параметрам ROS."""

    def __init__(self):
        super().__init__('pcd_to_map_2d')
        self.declare_parameter('input_pcd', '')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('output_name', '')
        self.declare_parameter('lidar_height', 1.4)
        self.declare_parameter('min_height', 0.15)
        self.declare_parameter('max_height', 0.40)
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('min_points', 3)
        self.declare_parameter('min_neighbors', 1)

    def convert(self):
        def value(name):
            return self.get_parameter(name).value

        if not value('input_pcd'):
            raise ValueError('Укажи путь к PCD в параметре input_pcd.')
        pcd = Path(value('input_pcd')).expanduser().resolve()
        name = value('output_name') or pcd.stem
        if Path(name).name != name or name in ('', '.', '..') or '"' in name or '\n' in name:
            raise ValueError('output_name должен быть именем карты без пути.')
        default_output = next(
            (parent.parent / 'maps_2d' for parent in pcd.parents
             if parent.name == 'pcd' and parent.parent.name == 'maps'),
            pcd.parent / 'maps_2d',
        )
        output = Path(value('output_dir') or default_output).expanduser()
        lidar_height, min_height, max_height, resolution = (
            value(key) for key in ('lidar_height', 'min_height', 'max_height', 'resolution')
        )
        min_points = value('min_points')
        min_neighbors = value('min_neighbors')
        if not 0 <= min_neighbors <= 8:
            raise ValueError('min_neighbors должен быть целым числом от 0 до 8.')
        if (not all(map(isfinite, (lidar_height, min_height, max_height, resolution)))
                or lidar_height < 0 or min_height < 0 or max_height <= min_height
                or resolution <= 0 or min_points < 1):
            raise ValueError('Проверь высоты, разрешение и минимальное число точек.')

        pixels, x, y = project_cloud(
            pcd, lidar_height, min_height, max_height, resolution, min_points,
            min_neighbors=min_neighbors,
        )
        output.mkdir(parents=True, exist_ok=True)
        yaml = save_map(
            output / name, pixels, x, y, resolution, lidar_height, min_height, max_height,
        )
        self.get_logger().info(f'Карта {pixels.shape[1]}×{pixels.shape[0]} сохранена: {yaml}')


def main(args=None):
    """Запускает конвертацию и завершает узел с кодом результата."""
    rclpy.init(args=args)
    node = PcdToMap()
    try:
        node.convert()
        return 0
    except (OSError, ValueError, KeyError) as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

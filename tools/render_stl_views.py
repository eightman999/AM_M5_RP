#!/usr/bin/env python3
"""統合OBJからレポート用の三面図を生成する."""

from __future__ import annotations

import math
from pathlib import Path

from PIL import Image, ImageDraw


ROOT = Path(__file__).resolve().parents[1]
OBJ_PATH = ROOT / "3D_images" / "全部.obj"
OUTPUT_DIR = ROOT / "report" / "assets"
CANVAS = (1800, 1350)
MARGIN = 95


def normalize(vector: tuple[float, float, float]) -> tuple[float, float, float]:
    length = math.sqrt(sum(value * value for value in vector))
    return tuple(value / length for value in vector)


def cross(
    left: tuple[float, float, float],
    right: tuple[float, float, float],
) -> tuple[float, float, float]:
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def dot(
    left: tuple[float, float, float],
    right: tuple[float, float, float],
) -> float:
    return sum(a * b for a, b in zip(left, right))


def subtract(
    left: tuple[float, float, float],
    right: tuple[float, float, float],
) -> tuple[float, float, float]:
    return tuple(a - b for a, b in zip(left, right))


def read_obj(
    path: Path,
) -> list[
    tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
    ]
]:
    vertices: list[tuple[float, float, float]] = []
    triangles = []
    with path.open(encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, start=1):
            if line.startswith("v "):
                values = line.split()
                vertices.append(tuple(float(value) for value in values[1:4]))
                continue
            if not line.startswith("f "):
                continue

            face_indices = []
            for token in line.split()[1:]:
                vertex_index = int(token.split("/", 1)[0])
                if vertex_index < 0:
                    vertex_index = len(vertices) + vertex_index
                else:
                    vertex_index -= 1
                if not 0 <= vertex_index < len(vertices):
                    raise ValueError(
                        f"OBJの頂点参照が範囲外: {path}:{line_number}"
                    )
                face_indices.append(vertex_index)

            for index in range(1, len(face_indices) - 1):
                triangle_vertices = (
                    vertices[face_indices[0]],
                    vertices[face_indices[index]],
                    vertices[face_indices[index + 1]],
                )
                edge_a = subtract(triangle_vertices[1], triangle_vertices[0])
                edge_b = subtract(triangle_vertices[2], triangle_vertices[0])
                normal_vector = cross(edge_a, edge_b)
                if math.isclose(dot(normal_vector, normal_vector), 0.0):
                    continue
                triangles.append((normalize(normal_vector), *triangle_vertices))

    if not triangles:
        raise ValueError(f"OBJに描画可能な面がない: {path}")
    return triangles


def render(
    triangles,
    filename: str,
    view_direction: tuple[float, float, float],
    up_hint: tuple[float, float, float],
) -> None:
    camera = normalize(view_direction)
    horizontal = normalize(cross(up_hint, camera))
    vertical = normalize(cross(camera, horizontal))
    light = normalize((-0.4, -0.7, 1.0))

    projected = []
    all_u = []
    all_v = []
    for normal, *vertices in triangles:
        points = []
        depths = []
        for vertex in vertices:
            u = dot(vertex, horizontal)
            v = dot(vertex, vertical)
            depth = dot(vertex, camera)
            points.append((u, v))
            depths.append(depth)
            all_u.append(u)
            all_v.append(v)
        shade = 0.48 + 0.42 * abs(dot(normal, light))
        projected.append((sum(depths) / 3.0, shade, points))

    min_u, max_u = min(all_u), max(all_u)
    min_v, max_v = min(all_v), max(all_v)
    width, height = CANVAS
    scale = min(
        (width - 2 * MARGIN) / (max_u - min_u),
        (height - 2 * MARGIN) / (max_v - min_v),
    )
    offset_x = (width - (max_u - min_u) * scale) / 2.0
    offset_y = (height - (max_v - min_v) * scale) / 2.0

    image = Image.new("RGB", CANVAS, "white")
    draw = ImageDraw.Draw(image)

    for _, shade, points in sorted(projected, key=lambda item: item[0]):
        screen = [
            (
                offset_x + (u - min_u) * scale,
                height - offset_y - (v - min_v) * scale,
            )
            for u, v in points
        ]
        level = int(245 - 105 * shade)
        edge = max(145, level - 10)
        draw.polygon(screen, fill=(level, level, level), outline=(edge, edge, edge))

    draw.rectangle((20, 20, width - 20, height - 20), outline=(30, 30, 30), width=4)
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    image.save(OUTPUT_DIR / filename, quality=95)


def main() -> None:
    triangles = read_obj(OBJ_PATH)
    render(triangles, "cad_top.png", (0.0, 0.0, 1.0), (0.0, 1.0, 0.0))
    render(triangles, "cad_front.png", (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))
    render(triangles, "cad_side.png", (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0))
    print(f"{len(triangles)} OBJ triangles rendered to {OUTPUT_DIR}")


if __name__ == "__main__":
    main()

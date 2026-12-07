import json
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageOps
import yaml

from .geometry import rasterize

ZONE_COLOR = '#e53935'
ORIGIN_COLOR = '#1565ff'
POINT_COLOR = '#00b94e'


def map_pixel(spec, point):
    """Return the image pixel containing a map-frame point, including map edges."""
    if not all(map(math.isfinite, point)):
        return None
    u, v = spec.world_to_pixel(*point)
    y_up = spec.height - v
    eps = 1e-10  # Roundoff near exact cell boundaries (as in rasterize).
    if not (-eps <= u <= spec.width + eps and -eps <= y_up <= spec.height + eps):
        return None
    col = min(spec.width - 1, max(0, math.floor(u + eps)))
    row = min(spec.height - 1, max(0, math.floor(y_up + eps)))
    return col, spec.height - 1 - row


def parse_points(text, spec):
    points = []
    for line_no, line in enumerate(text.splitlines(), 1):
        if not line.strip():
            continue
        line = line.replace('，', ',')
        fields = line.split(',') if ',' in line else line.split()
        try:
            if len(fields) != 2:
                raise ValueError
            point = tuple(map(float, fields))
            if not all(map(math.isfinite, point)):
                raise ValueError
        except ValueError:
            raise ValueError(f'第 {line_no} 行：请输入两个有限数字，格式为 x, y') from None
        if map_pixel(spec, point) is None:
            raise ValueError(f'第 {line_no} 行：坐标超出地图范围')
        points.append(point)
    return tuple(points)


def map_rgb(source):
    # Pillow's direct RGB conversion clips 16-bit PGM values above 255.
    if source.mode == 'I' or source.mode.startswith('I;16'):
        source = source.convert('I').point(lambda value: value * (1 / 257) + 0.5).convert('L')
    return source.convert('RGB')


def _render(spec, source, zones, points, origins):
    if source.size != (spec.width, spec.height):
        raise ValueError('原图尺寸与地图配置不一致，请重新打开地图')
    image = map_rgb(source)
    # The live mask starts at the map's bottom row; the image starts at the top row.
    if any(zone.enabled for zone in zones):
        mask = Image.frombytes('L', image.size, rasterize(spec, zones))
        image.paste(ZONE_COLOR, mask=ImageOps.flip(mask).point([0] + [255] * 255))
    draw = ImageDraw.Draw(image)
    for point in points:
        pixel = map_pixel(spec, point)
        if pixel is None:
            raise ValueError(f'坐标超出地图范围：{point}')
        x, y = pixel
        draw.polygon([(x, y - 4), (x + 4, y), (x, y + 4), (x - 4, y)], fill=POINT_COLOR)
    for point in origins:
        pixel = map_pixel(spec, point)
        if pixel is not None:
            x, y = pixel
            draw.line((x - 6, y, x + 6, y), fill=ORIGIN_COLOR, width=3)
            draw.line((x, y - 6, x, y + 6), fill=ORIGIN_COLOR, width=3)
    return image


def _replace_image(yaml_text, metadata, image_name):
    if metadata['image'] == image_name:
        return yaml_text
    updated = dict(metadata, image=image_name)
    node = yaml.compose(yaml_text, Loader=yaml.SafeLoader)
    for key, value in reversed(node.value):
        if key.value == 'image' and isinstance(value, yaml.ScalarNode):
            # Usually we can change just this scalar, keeping comments, number
            # formatting, and all other fields byte-for-byte.
            candidate = (yaml_text[:value.start_mark.index] + json.dumps(image_name, ensure_ascii=False) +
                         yaml_text[value.end_mark.index:])
            try:
                if yaml.safe_load(candidate) == updated:
                    return candidate
            except yaml.YAMLError:
                pass
            break
    # An aliased or inherited image field may not have a standalone scalar.
    return yaml.safe_dump(updated, allow_unicode=True, sort_keys=False)


def export_map(spec, source, yaml_source, png_path, zones, *, points=(), origins=()):
    """Write a new annotated PNG/YAML pair without overwriting existing files."""
    png_path = Path(png_path)
    if png_path.suffix.lower() != '.png':
        raise ValueError('导出文件名必须以 .png 结尾')
    yaml_path = png_path.with_suffix('.yaml')
    encoding = 'utf-16' if yaml_source.startswith((b'\xff\xfe', b'\xfe\xff')) else 'utf-8'
    yaml_text = yaml_source.decode(encoding)
    metadata = yaml.safe_load(yaml_text)
    output_yaml = _replace_image(yaml_text, metadata, png_path.name).encode(encoding)
    image = _render(spec, source, tuple(zones), points, origins)
    created = []
    try:
        with png_path.open('xb') as output:
            created.append(png_path)
            image.save(output, format='PNG')
        with yaml_path.open('xb') as output:
            created.append(yaml_path)
            output.write(output_yaml)
    except OSError:
        # Only remove paths this export successfully created with exclusive open.
        for path in reversed(created):
            path.unlink(missing_ok=True)
        raise
    return png_path, yaml_path

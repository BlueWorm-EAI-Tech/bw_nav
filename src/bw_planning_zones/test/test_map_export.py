from pathlib import Path

from PIL import Image, ImageColor
import pytest
import yaml

from bw_planning_zones.geometry import MapSpec, Zone
from bw_planning_zones.map_export import ORIGIN_COLOR, POINT_COLOR, ZONE_COLOR, export_map, map_pixel, parse_points


@pytest.fixture
def source_map(tmp_path):
    image_path = tmp_path / 'base.pgm'
    image = Image.new('L', (48, 32), 254)
    image.putpixel((0, 0), 0)
    image.putpixel((1, 1), 205)
    image.save(image_path)
    yaml_path = tmp_path / 'base.yaml'
    yaml_path.write_bytes(
        b'# original map\r\nimage: base.pgm # relative path\r\nmode: trinary\r\n'
        b'resolution: 0.250000\r\norigin: [-4.0000, -3.0000, 0.0]\r\nnegate: 0\r\n'
        b'occupied_thresh: 0.6500\r\nfree_thresh: 0.1960\r\nextra: {keep: true}\r\n')
    return MapSpec.load(yaml_path), image, yaml_path.read_bytes()


def test_export_keeps_dimensions_yaml_and_unmarked_pixels(source_map, tmp_path):
    spec, image, original_yaml = source_map
    original_image = spec.image.read_bytes()
    enabled = Zone('a', '凹多边形', True,
                   ((2, -2), (4, -2), (4, 0), (3, 0), (3, -1), (2, -1)))
    disabled = Zone('b', 'Disabled', False, ((5, 1), (6, 1), (6, 2), (5, 2)))
    dest = tmp_path / 'export dir'
    dest.mkdir()
    png, out_yaml = export_map(spec, image, original_yaml, dest / '地图 #版本.png', [enabled, disabled],
                               origins=((0, 0), spec.origin[:2]), points=((2.5, 2.5), (3.5, -1.5), (0, 0)))
    with Image.open(png) as output:
        assert output.format == 'PNG' and output.mode == 'RGB'
        assert output.size == image.size
        for point, color in [((3.5, -1.5), POINT_COLOR), ((3.75, -0.25), ZONE_COLOR),
                             ((2.5, -0.25), '#fefefe'), ((5.5, 1.5), '#fefefe'),
                             ((0, 0), ORIGIN_COLOR), (spec.origin[:2], ORIGIN_COLOR),
                             ((2.5, 2.5), POINT_COLOR)]:
            assert output.getpixel(map_pixel(spec, point)) == ImageColor.getrgb(color)
        assert output.getpixel((0, 0)) == (0, 0, 0)
        assert output.getpixel((1, 1)) == (205, 205, 205)
    assert image.getpixel(map_pixel(spec, (0, 0))) == 254
    assert spec.image.read_bytes() == original_image
    assert spec.path.read_bytes() == original_yaml
    assert out_yaml.read_bytes() == original_yaml.replace(b'image: base.pgm', 'image: "地图 #版本.png"'.encode())
    assert yaml.safe_load(out_yaml.read_bytes()) == dict(yaml.safe_load(original_yaml), image=png.name)
    assert MapSpec.load(out_yaml).image == png


def test_map_coordinates_and_edges(source_map):
    spec, _, _ = source_map
    assert map_pixel(spec, spec.origin[:2]) == (0, 31)
    assert map_pixel(spec, (8, 5)) == (47, 0)
    assert map_pixel(spec, (-3.75, -2.75)) == (1, 30)
    assert map_pixel(spec, (0, 0)) == (16, 19)
    assert parse_points('\n-4, -3\n0 0\n2，3\n', spec) == ((-4., -3.), (0., 0.), (2., 3.))
    assert parse_points('', spec) == ()
    for invalid in ('NaN, 0', '0, inf', '0,,0', '1', '1,2,3', '0, 5.01'):
        with pytest.raises(ValueError, match='第 2 行'):
            parse_points(f'0, 0\n{invalid}', spec)


def test_export_normalizes_16_bit_background(tmp_path):
    image_path = tmp_path / 'wide.pgm'
    image_path.write_bytes(b'P5\n8 8\n65535\n' + b'\x23\x45' * 64)
    yaml_path = tmp_path / 'wide.yaml'
    yaml_path.write_text('image: wide.pgm\nresolution: 1.0\norigin: [0, 0, 0]\nnegate: 1\n')
    spec = MapSpec.load(yaml_path)
    zone = Zone('a', '', True, ((1, 1), (3, 1), (3, 3), (1, 3)))
    with Image.open(image_path) as source:
        png, _ = export_map(spec, source, yaml_path.read_bytes(), tmp_path / 'out.png', [zone])
    with Image.open(png) as output:
        assert output.getpixel(map_pixel(spec, (1.5, 1.5))) == ImageColor.getrgb(ZONE_COLOR)
        assert output.getpixel((0, 0)) == (35, 35, 35)


def test_export_preserves_yaml_semantics_with_image_alias(source_map, tmp_path):
    spec, image, _ = source_map
    raw = b'filename: &path base.pgm\nimage: *path\nresolution: 0.25\norigin: [-4, -3, 0]\n'
    png, out_yaml = export_map(spec, image, raw, tmp_path / 'export.png', [])
    assert yaml.safe_load(out_yaml.read_bytes()) == dict(yaml.safe_load(raw), image=png.name)
    assert out_yaml.parent / png.name == png


@pytest.mark.parametrize('existing', ['base.yaml', 'existing.png', 'existing.yaml'])
def test_export_never_overwrites_source_or_other_pair_member(source_map, tmp_path, existing):
    spec, image, original_yaml = source_map
    collision = tmp_path / existing
    if collision != spec.path:
        collision.write_bytes(b'keep')
    original = collision.read_bytes()
    png = tmp_path / ('base.png' if collision == spec.path else 'existing.png')
    with pytest.raises(FileExistsError) as error:
        export_map(spec, image, original_yaml, png, [])
    assert Path(error.value.filename) == collision
    assert collision.read_bytes() == original
    assert not any(path.exists() for path in (png, png.with_suffix('.yaml')) if path != collision)

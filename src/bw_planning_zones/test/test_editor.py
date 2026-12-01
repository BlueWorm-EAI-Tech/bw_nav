import os
from dataclasses import replace
import tkinter as tk
from types import SimpleNamespace

import pytest
from PIL import Image, ImageColor

pytestmark = pytest.mark.skipif(not os.getenv('DISPLAY'), reason='Tk needs an X11 display')
rclpy = pytest.importorskip('rclpy')
pytest.importorskip('bw_interface.srv._replace_planning_zones')

from bw_planning_zones.editor import Editor, MapExportDialog, PointCoordinatesDialog
from bw_planning_zones.geometry import Zone
from bw_planning_zones.map_export import ORIGIN_COLOR, POINT_COLOR, ZONE_COLOR, map_pixel
from bw_planning_zones.server import zone_msg
from bw_planning_zones.store import Store
from bw_interface.msg import PlanningZoneState
from bw_interface.srv import ListPlanningZones
from rclpy.task import Future


@pytest.fixture
def gui(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    Image.new('L', (80, 60), 254).save(tmp_path / 'map.pgm')
    path = tmp_path / 'map.yaml'
    path.write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    rclpy.init(domain_id=185)
    node = rclpy.create_node('planning_zone_gui_test')
    root = tk.Tk()
    errors = []
    root.report_callback_exception = lambda _, error, __: errors.append(error)
    try:
        editor = Editor(root, node)
        editor.load(path)
        root.update()
        editor.fit()
        yield editor
        assert not errors
    finally:
        root.after_cancel(editor.spin_timer)
        root.destroy()
        node.destroy_node()
        rclpy.shutdown()


def event(editor, xy):
    x, y = editor.to_screen(xy)
    return SimpleNamespace(x=round(x), y=round(y))


def state(editor, revision, *zones):
    return PlanningZoneState(map_id=editor.store.spec.id, revision=revision,
                             zones=[zone_msg(zone) for zone in zones])


ZONE = Zone('demo', 'Demo', True, ((0.5, 0.5), (2., 0.5), (2., 2.)))


def test_editor_draws_moves_and_saves(gui):
    gui.new()
    for xy in [(0.5, 0.5), (2.0, 0.5), (2.0, 2.0), (1.0, 1.2), (0.5, 2.0)]:
        gui.click(event(gui, xy))
    gui.finish()
    assert len(gui.zones) == 1 and gui.photo.width() > 1
    original = gui.zones[0].vertices
    gui.click(event(gui, original[0]))
    gui.move_vertex(event(gui, (0.3, 0.4)))
    gui.release()
    assert gui.zones[0].vertices[0] != original[0]
    gui.save_offline()
    assert not gui.dirty
    assert Store(gui.store.spec).snapshot.zones == tuple(gui.zones)


def test_export_from_toolbar_includes_draft_and_both_point_sources(gui, tmp_path, monkeypatch):
    path = tmp_path / 'export.png'
    gui.edit([ZONE])
    gui.scale, gui.u, gui.v = 2.5, -50, 70
    monkeypatch.setattr('tkinter.filedialog.asksaveasfilename', lambda **_: str(path))
    monkeypatch.setattr('tkinter.messagebox.showerror', lambda *args, **_: pytest.fail(str(args)))

    def enter_coordinates():
        dialog = next(w for w in gui.root.winfo_children() if isinstance(w, PointCoordinatesDialog))
        dialog.coordinates.insert('1.0', '3, 2')
        dialog.newline(None)
        dialog.coordinates.insert('insert', '3, 1')
        dialog.ok()

    gui.new()
    assert gui.export_button.instate(['disabled'])
    assert gui.place_button.instate(['disabled'])
    gui.cancel()
    assert gui.export_button.instate(['!disabled'])

    gui.place_button.invoke()
    gui.canvas.event_generate('<Button-1>', x=0, y=30)  # Outside the image.
    assert not gui.markers
    selected = gui.selected
    click = event(gui, (1.5, 0.75))  # Inside the zone, but does not select or edit it.
    gui.canvas.event_generate('<Button-1>', x=click.x, y=click.y)
    assert len(gui.markers) == 1 and gui.selected == selected and not gui.drag
    clicked_point = gui.markers[0]
    gui.cancel()  # Esc exits point mode without dropping any markers.
    assert not gui.placing_markers.get()

    gui.root.after(0, enter_coordinates)
    gui.coordinates_button.invoke()
    assert gui.markers == [clicked_point, (3, 2), (3, 1)]
    assert len(gui.canvas.find_withtag('export-marker')) == 3
    gui.remove_marker_button.invoke()
    assert gui.markers == [clicked_point, (3, 2)]

    def confirm_export():
        next(w for w in gui.root.winfo_children() if isinstance(w, MapExportDialog)).ok()

    gui.fit()  # A viewport change must not move the exported markers.
    gui.root.after(0, confirm_export)
    gui.export_button.invoke()
    with Image.open(path) as image:
        spec = gui.store.spec
        assert image.format == 'PNG' and image.size == (80, 60)
        for point, color in [((0, 0), ORIGIN_COLOR), ((1.85, 1.5), ZONE_COLOR),
                             (clicked_point, POINT_COLOR), ((3, 2), POINT_COLOR), ((3, 1), '#fefefe')]:
            assert image.getpixel(map_pixel(spec, point)) == ImageColor.getrgb(color)
    assert path.with_suffix('.yaml').exists()
    assert gui.dirty and not gui.store.path.exists()
    gui.clear_markers_button.invoke()
    assert not gui.markers and not gui.canvas.find_withtag('export-marker')


@pytest.mark.parametrize('interaction', ['drag', 'rename'])
def test_external_edit_does_not_rebase_active_interaction(gui, monkeypatch, interaction):
    gui.on_state(state(gui, 1, ZONE))
    gui.selected = ZONE.id
    newer = state(gui, 2, replace(ZONE, enabled=False))
    if interaction == 'drag':
        gui.click(event(gui, ZONE.vertices[0]))
        gui.on_state(newer)
        gui.move_vertex(event(gui, (0.3, 0.4)))
        gui.release()
    else:
        def rename(*args, **kwargs):
            gui.on_state(newer)
            return 'Renamed'
        monkeypatch.setattr('tkinter.simpledialog.askstring', rename)
        gui.rename()
    assert gui.dirty and gui.revision == 1
    gui.client = SimpleNamespace(service_is_ready=lambda: True,
                                 call_async=lambda _: pytest.fail('cannot submit a stale draft'))
    gui.save_online()
    assert gui.pending is None


def test_equal_revision_with_different_base_cannot_submit(gui):
    gui.edit([ZONE])
    gui.on_state(state(gui, gui.revision, replace(ZONE, name='Different config')))
    gui.client = SimpleNamespace(service_is_ready=lambda: True,
                                 call_async=lambda _: pytest.fail('cannot replace a different base'))
    gui.save_online()
    assert gui.pending is None and gui.dirty


@pytest.mark.parametrize('committed', [False, True])
def test_timeout_reconciles_before_retry(gui, monkeypatch, committed):
    gui.on_state(state(gui, 1, ZONE))
    changed = replace(ZONE, name='Changed')
    gui.edit([changed])
    first, query = Future(), Future()
    gui.client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda _: first)
    gui.list_client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda _: query)
    gui.save_online()
    monkeypatch.setattr('time.monotonic', lambda: float('inf'))
    gui.expire_request()
    assert gui.pending is None and gui.dirty and gui.uncertain
    gui.client.call_async = lambda _: pytest.fail('must reconcile before retrying')
    gui.save_online()
    assert gui.pending is None
    gui.refresh()
    recorded = state(gui, 2, changed) if committed else state(gui, 1, ZONE)
    query.set_result(ListPlanningZones.Response(success=True, map_id=recorded.map_id,
                                                revision=recorded.revision, zones=recorded.zones))
    assert gui.pending is None and not gui.uncertain and gui.dirty != committed
    assert gui.zones == [changed]

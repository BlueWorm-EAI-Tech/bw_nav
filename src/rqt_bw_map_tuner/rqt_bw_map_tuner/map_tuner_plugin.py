"""rqt plugin entry point."""

from __future__ import annotations

from rqt_gui_py.plugin import Plugin

from .panel import MapTunerPanel


class MapTuner(Plugin):
    """Dockable rqt plugin wrapping :class:`MapTunerPanel`."""

    def __init__(self, context):
        super(MapTuner, self).__init__(context)
        self.setObjectName("MapTuner")
        self._panel = MapTunerPanel(context)
        context.add_widget(self._panel)

    def shutdown_plugin(self):
        self._panel.shutdown()

    def save_settings(self, plugin_settings, instance_settings):
        self._panel.save_plugin_settings(instance_settings)

    def restore_settings(self, plugin_settings, instance_settings):
        self._panel.restore_plugin_settings(instance_settings)

"""Settings of a real robot, written to config.py by the code of the legacy page."""
from setting_page import SettingPageManager

from . import settings_schema

HTML_CLASSES = {
    settings_schema.CHECKBOX: "Checkbox",
    settings_schema.RADIO: "RadioButton",
    settings_schema.SLIDER: "Slider",
    settings_schema.SELECT: "Selector",
}


class _NoSocket:
    """SettingPageManager registers its own handler: keep the legacy page's one."""

    def on_event(self, *args, **kwargs):
        pass

    def emit(self, *args, **kwargs):
        pass


class RobotSettings:

    def __init__(self, get_config, ui_languages, reload_config):
        self.__get_config = get_config
        self.__ui_languages = ui_languages
        self.__reload_config = reload_config

    def values(self):
        config = self.__get_config()
        return {item["id"]: getattr(config, item["key"]) for item in settings_schema.items()}

    def save(self, values):
        manager = SettingPageManager(
            _NoSocket(), self.__ui_languages, self.__get_config(), self.__reload_config)
        manager.generate_html()  # builds the list of settings
        manager._SettingPageManager__save_event({
            "{}-{}".format(HTML_CLASSES[item["type"]], item["id"]): values[item["id"]]
            for item in settings_schema.items()})

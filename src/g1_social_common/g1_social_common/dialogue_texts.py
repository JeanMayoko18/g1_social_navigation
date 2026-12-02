"""Shared language catalogue for navigation, perception and dialogue."""

from functools import lru_cache
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


@lru_cache(maxsize=1)
def _load_catalog():
    """Load and validate the installed catalogue once per process."""
    share = Path(get_package_share_directory("g1_social_common"))
    path = share / "config" / "languages.yaml"

    with path.open(encoding="utf-8") as stream:
        catalog = yaml.safe_load(stream)

    languages = catalog["languages"]
    default = catalog["default_language"]

    if default not in languages:
        raise ValueError(f"{path}: unknown default language {default!r}")

    required_keys = set(languages[default]["texts"])

    for code, entry in languages.items():
        for field in ("display_name", "locale", "asr_language", "piper_model", "texts"):
            if field not in entry:
                raise ValueError(f"{path}: missing {code}.{field}")

        missing = required_keys.difference(entry["texts"])
        if missing:
            raise ValueError(f"{path}: {code} lacks translations for {sorted(missing)}")

        for key in required_keys:
            value = entry["texts"][key]
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f"{path}: empty translation for {code}.{key}")

    return catalog


DEFAULT_DIALOGUE_LANGUAGE = _load_catalog()["default_language"]


def supported_languages():
    """Return all language codes declared in the catalogue."""
    return tuple(_load_catalog()["languages"])


def normalize_dialogue_language(language):
    """Resolve a configured code or locale, with the deployment default as fallback."""
    value = str(language or "").strip().lower().replace("-", "_")

    for code, entry in _load_catalog()["languages"].items():
        locale = entry["locale"].lower().replace("-", "_")
        if value in (code.lower(), locale):
            return code

    return DEFAULT_DIALOGUE_LANGUAGE


def language_settings(language):
    """Return metadata and translations for the selected language."""
    code = normalize_dialogue_language(language)
    return _load_catalog()["languages"][code]


def get_dialogue_text(key, language=None):
    """Return one translation identified by its semantic event key."""
    return language_settings(language)["texts"][key]
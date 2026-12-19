"""
Shared language catalogue for navigation, perception and dialogue.

The language index defines deployment metadata and references
independent language-specific translation files.

The complete catalogue is reconstructed and validated once
per process.

The public API remains independent of the catalogue's
internal file organization.
"""

from functools import lru_cache
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory


# --------------------------------------------------
# LOAD AND VALIDATE LANGUAGE CATALOGUE
# --------------------------------------------------

@lru_cache(maxsize=1)
def _load_catalog():
    """Reconstruct and validate the installed catalogue once per process."""

    # --------------------------------------------------
    # 1. LOAD LANGUAGE INDEX
    # --------------------------------------------------

    config = (
        Path(get_package_share_directory("g1_social_common"))
        / "config"
    )

    path = config / "languages.yaml"

    with path.open(encoding="utf-8") as stream:
        catalog = yaml.safe_load(stream)

    languages = catalog["languages"]

    default = catalog["default_language"]

    if default not in languages:

        raise ValueError(
            f"{path}: unknown default language {default!r}"
        )

    # --------------------------------------------------
    # 2. RECONSTRUCT LANGUAGE ENTRIES
    # --------------------------------------------------

    for code, entry in languages.items():

        for field in (
            "display_name",
            "locale",
            "asr_language",
            "piper_model",
            "texts_file",
        ):

            if field not in entry:

                raise ValueError(
                    f"{path}: missing {code}.{field}"
                )

        texts_path = config / entry["texts_file"]

        with texts_path.open(encoding="utf-8") as stream:

            texts = yaml.safe_load(stream)

        if not isinstance(texts, dict):

            raise ValueError(
                f"{texts_path}: expected a translation mapping"
            )

        entry["texts"] = texts

        del entry["texts_file"]

    # --------------------------------------------------
    # 3. VALIDATE TRANSLATION COVERAGE AND CONTENT
    # --------------------------------------------------

    required_keys = set(
        languages[default]["texts"]
    )

    for code, entry in languages.items():

        missing = required_keys.difference(
            entry["texts"]
        )

        if missing:

            raise ValueError(
                f"{path}: {code} lacks translations "
                f"for {sorted(missing)}"
            )

        for key in required_keys:

            value = entry["texts"][key]

            if (
                not isinstance(value, str)
                or not value.strip()
            ):

                raise ValueError(
                    f"{path}: empty translation for {code}.{key}"
                )

    return catalog


# --------------------------------------------------
# DEFAULT DIALOGUE LANGUAGE
# --------------------------------------------------

DEFAULT_DIALOGUE_LANGUAGE = (
    _load_catalog()["default_language"]
)


# --------------------------------------------------
# SUPPORTED LANGUAGES
# --------------------------------------------------

def supported_languages():
    """Return all language codes declared in the catalogue."""

    return tuple(
        _load_catalog()["languages"]
    )


# --------------------------------------------------
# NORMALIZE DIALOGUE LANGUAGE
# --------------------------------------------------

def normalize_dialogue_language(language):
    """Resolve a configured code or locale, with the deployment default as fallback."""

    # --------------------------------------------------
    # 1. INPUT NORMALIZATION
    # --------------------------------------------------

    value = (
        str(language or "")
        .strip()
        .lower()
        .replace("-", "_")
    )

    # --------------------------------------------------
    # 2. CONFIGURED LANGUAGE RESOLUTION
    # --------------------------------------------------

    for code, entry in _load_catalog()["languages"].items():

        locale = (
            entry["locale"]
            .lower()
            .replace("-", "_")
        )

        if value in (code.lower(), locale):

            return code

    # --------------------------------------------------
    # 3. DEFAULT LANGUAGE FALLBACK
    # --------------------------------------------------

    return DEFAULT_DIALOGUE_LANGUAGE


# --------------------------------------------------
# LANGUAGE SETTINGS
# --------------------------------------------------

def language_settings(language):
    """Return metadata and translations for the selected language."""

    code = normalize_dialogue_language(language)

    return _load_catalog()["languages"][code]


# --------------------------------------------------
# DIALOGUE TEXT LOOKUP
# --------------------------------------------------

def get_dialogue_text(key, language=None):
    """Return one translation identified by its semantic event key."""

    return language_settings(language)["texts"][key]
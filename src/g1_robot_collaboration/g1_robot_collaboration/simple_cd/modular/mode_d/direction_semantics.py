"""Direction and perspective semantics for negotiated robot passage.

Workflow:
    Interpret human directional preferences in English, French
    and Spanish.

    Preserve the original requested direction and identify its
    spatial reference before resolving it into the robot frame.

    Detect contradictory, incomplete or unresolved spatial
    expressions before directional confirmation.

Flow:
    ┌──────────────────────────────────────────────────────────┐
    │                       dialogue.py                        │
    │              Human utterance and parsed intent           │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │           _spatial_response_is_ambiguous()               │
    │                                                          │
    │           Check direction and spatial expression         │
    └────────────────────────────┬─────────────────────────────┘
                                 │
                  ┌──────────────┴───────────────┐
                  ▼                              ▼
    ┌───────────────────────────┐ ┌────────────────────────────┐
    │         Ambiguous         │ │    No detected ambiguity   │
    │                           │ │                            │
    │   Request clarification   │ │ Interpret valid direction  │
    └───────────────────────────┘ └──────────────┬─────────────┘
                                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              interpret_passage_direction()               │
    │               Identify spatial reference                 │
    └────────────────────────────┬─────────────────────────────┘
                                 │
          ┌──────────────────────┼──────────────────────┐
          ▼                      ▼                      ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │     PERSON      │ │      ROBOT      │ │    AMBIGUOUS    │
    │                 │ │                 │ │                 │
    │ Person-relative │ │ Robot-relative  │ │ Reference not   │
    │    direction    │ │    direction    │ │  established    │
    └────────┬────────┘ └────────┬────────┘ └────────┬────────┘
             │                   │                   │
             ▼                   ▼                   ▼
    ┌─────────────────┐ ┌─────────────────┐ ┌─────────────────┐
    │ Spatial relation│ │ Preserve given  │ │ Clarify whose   │
    │    required     │ │    direction    │ │    left/right   │
    └────────┬────────┘ └────────┬────────┘ └─────────────────┘
             │                   │
             └─────────┬─────────┘
                       ▼
    ┌──────────────────────────────────────────────────────────┐
    │              resolve_robot_direction()                   │
    │                                                          │
    │         Resolve direction or return None                 │
    └────────────────────────────┬─────────────────────────────┘
                                 ▼
    ┌──────────────────────────────────────────────────────────┐
    │              directional_confirmation.py               │
    │               Existing confirmation policy              │
    └──────────────────────────────────────────────────────────┘

Components:
    PassageDirection
        Immutable representation of the requested direction
        and its spatial reference.

    PERSON_PATTERNS
        Recognize expressions referring to the human.

    ROBOT_PATTERNS
        Recognize expressions referring to the robot.

    interpret_passage_direction()
        Interpret directional preferences and spatial references.

    resolve_robot_direction()
        Resolve an established direction into the robot frame.

    DirectionSemanticsMixin
        Detect contradictory or incomplete spatial instructions.

Integration:
    dialogue.py
        Uses semantic interpretation and ambiguity detection
        when processing human responses.

    directional_confirmation.py
        Handles spatial clarification and confirmation.

    directional_constraints.py
        Uses finalized robot-relative directional information.

Constraints:
    - Preserve the original requested direction.
    - Do not infer an unspecified spatial reference.
    - Do not automatically correct ambiguous ASR expressions.
    - Missing direction does not imply unrestricted consent.
    - Preserve existing spatial conversion conditions.
    - Semantic interpretation is not human confirmation.
    - Semantic resolution does not authorize physical motion.
    - Do not publish navigation commands or directional constraints.
"""

import re
from dataclasses import dataclass
from typing import Optional


# --------------------------------------------------
# SEMANTIC CONSTANTS
# --------------------------------------------------

VALID_DIRECTIONS = {"LEFT", "RIGHT"}
VALID_REFERENCES = {"PERSON", "ROBOT", "AMBIGUOUS"}

FACE_TO_FACE_ASSUMED = "FACE_TO_FACE_ASSUMED"
ORIENTATION_UNKNOWN = "UNKNOWN"


# --------------------------------------------------
# DIRECTIONAL SEMANTIC REPRESENTATION
# --------------------------------------------------

@dataclass(frozen=True)
class PassageDirection:
    """Preserve the requested direction and its reference frame."""

    direction: str
    reference: str
    explicit_reference: bool


# --------------------------------------------------
# MULTILINGUAL SPATIAL REFERENCES
# --------------------------------------------------

SIDE_WORDS = r"(?:left|right|gauche|droite|izquierda|derecha)"

# The human is speaking to the robot.
# First-person expressions refer to the human.
PERSON_PATTERNS = (
    # English, French, Spanish
    rf"\b(?:my|mon|ma|mes|mi|mis)\s+{SIDE_WORDS}\b",

    # Short answers: "mine", "la mienne", "la mía"
    r"\bmine\b",
    r"\b(?:la|le|de la|de le)\s+mienne\b",
    r"\b(?:la|le|de la|de le)\s+mien\b",
    r"\b(?:la|el|de la|del)\s+m[ií]a\b",
    r"\b(?:el|lo|del)\s+m[ií]o\b",
)

# Second-person expressions refer to the robot.
ROBOT_PATTERNS = (
    # English, French, Spanish (informal and formal address)
    rf"\b(?:your|ton|ta|tes|votre|vos|tu|tus|su|sus)\s+{SIDE_WORDS}\b",

    # Short answers: "yours", "la vôtre", "la suya"
    r"\byours\b",
    r"\b(?:la|le|de la|de le)\s+v[oô]tre\b",
    r"\b(?:les|des)\s+v[oô]tres\b",
    r"\b(?:la|el|de la|del)\s+suya\b",
    r"\b(?:el|lo|del)\s+suyo\b",
)


# --------------------------------------------------
# SPATIAL REFERENCE MATCHING
# --------------------------------------------------

def _matches_any(patterns, utterance):
    return any(
        re.search(pattern, utterance, flags=re.IGNORECASE)
        for pattern in patterns
    )


# --------------------------------------------------
# DIRECTIONAL INTERPRETATION
# --------------------------------------------------

def interpret_passage_direction(
    direction,
    utterance,
) -> Optional[PassageDirection]:
    """
    Interpret the direction and the human/robot perspective.

    Supported languages: French, English, Spanish.

    First person -> PERSON.
    Second person -> ROBOT.
    No reference or conflicting references -> AMBIGUOUS.

    Short possessive answers retain the direction supplied
    by the calling dialogue context.

    This function never grants navigation authorization.
    """
    direction = str(direction or "").strip().upper()
    utterance = str(utterance or "").strip().lower()

    if direction not in VALID_DIRECTIONS:
        return None

    person_match = _matches_any(
        PERSON_PATTERNS,
        utterance,
    )

    robot_match = _matches_any(
        ROBOT_PATTERNS,
        utterance,
    )

    if person_match and robot_match:
        reference = "AMBIGUOUS"

    elif person_match:
        reference = "PERSON"

    elif robot_match:
        reference = "ROBOT"

    else:
        reference = "AMBIGUOUS"

    return PassageDirection(
        direction=direction,
        reference=reference,
        explicit_reference=(
            reference != "AMBIGUOUS"
        ),
    )


# --------------------------------------------------
# ROBOT-RELATIVE DIRECTION RESOLUTION
# --------------------------------------------------

def resolve_robot_direction(
    passage: PassageDirection,
    *,
    spatial_relation: str,
) -> Optional[str]:
    """
    Resolve a confirmed direction into the robot frame.

    PERSON is inverted only when FACE_TO_FACE_ASSUMED
    has been explicitly established.

    This function does not authorize navigation.
    """
    if passage.direction not in VALID_DIRECTIONS:
        return None

    if passage.reference == "ROBOT":
        return passage.direction

    if passage.reference != "PERSON":
        return None

    if spatial_relation != FACE_TO_FACE_ASSUMED:
        return None

    return (
        "RIGHT"
        if passage.direction == "LEFT"
        else "LEFT"
    )


# --------------------------------------------------
# SPATIAL AMBIGUITY DETECTION
# --------------------------------------------------

class DirectionSemanticsMixin:
    """Detect unresolved spatial instructions in HRI responses."""

    def _spatial_response_is_ambiguous(self, msg):
        """
        Detect an unresolved spatial instruction.

        Never correct ASR words automatically.
        A direction absent from a spatial expression is
        not equivalent to an unrestricted permission.
        """
        import re

        text = " ".join(
            str(msg.utterance or "").lower().split()
        )

        intent = str(
            msg.intent or ""
        ).strip().upper()

        if intent not in {
            "CONFIRM",
            "ALLOW_PASSAGE",
            "REQUEST_LEFT",
            "REQUEST_RIGHT",
        }:
            return False

        left = bool(re.search(
            r"\b(left|gauche|izquierda)\b",
            text,
        ))

        right = bool(re.search(
            r"\b(right|droite|derecha)\b",
            text,
        ))

        parsed = self._normalize_direction(
            msg.direction
        )

        # Contradictory directions.
        if left and right:
            return True

        # A direction is mentioned but the interpreter
        # has not retained it correctly.
        if left and parsed not in {"LEFT"}:
            return True

        if right and parsed not in {"RIGHT"}:
            return True

        # Suspicious spatial expression:
        # "on the lift", "to my ...", "sur la ...", etc.
        # The side cannot be established reliably.
        spatial_expression = bool(re.search(
            r"\b("
            r"on\s+(?:the|my|your)\s+\w+"
            r"|to\s+(?:the|my|your)\s+\w+"
            r"|(?:my|your)\s+side"
            r"|(?:à|sur)\s+(?:ma|ta|votre|la)\s+\w+"
            r"|(?:a|por)\s+(?:la|mi|tu|su)\s+\w+"
            r")\b",
            text,
        ))

        if spatial_expression and not (left or right):
            return True

        return False
"""Which engine model something flies by, and whether that is a 3D one.

One place to ask, so a new 3D model is added here and nowhere else.
"""

MODELS_3D = (3, 4)     # a height in every row and 3D distances


def model_of(what):
    """The engine model of a World, or of a scenario (or run meta) dict. 2, the
    engine's default, for one that does not say."""
    if isinstance(what, dict):
        return what.get("model", 2)
    return what.model_version() if hasattr(what, "model_version") else 2


def is_3d(what):
    """True for a World, scenario or meta of a 3D model (3 or 4)."""
    return model_of(what) in MODELS_3D

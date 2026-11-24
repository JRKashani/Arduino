"""Keys typed with a non-Latin keyboard layout, mapped back to the Latin key."""

# Windows Hebrew (standard) layout: the character each Latin key types.
_HEBREW = "/'קראטוןםפשדגכעיחלךזסבהנמצ"
_LATIN = "qwertyuiopasdfghjklzxcvbnm"
_TO_LATIN = dict(zip(_HEBREW, _LATIN))


def to_latin(char):
    """The Latin key that typed char on a Hebrew layout; other characters unchanged."""
    return _TO_LATIN.get(char, char)

"""Load compiled control. No Python control fallback is provided."""
try:
    from . import _control_native as control
except ImportError as exc:
    raise ImportError(
        "C++ control is not built or its runtime dependencies cannot be loaded. "
        "Run ./scripts/build_native_control.sh from this project copy. "
        f"Original loader error: {exc}"
    ) from exc

native = control
control_native = control

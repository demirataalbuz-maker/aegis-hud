"""PyYAML varsa PyYAML ile, yoksa sıfır bağımlılıkla config.yaml okuyan yardımcı."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict


def _parse_scalar(raw: str) -> Any:
    val = raw.strip()
    if (val.startswith('"') and val.endswith('"')) or (val.startswith("'") and val.endswith("'")):
        return val[1:-1]
    low = val.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    if low in ("null", "none"):
        return None
    try:
        return int(val)
    except ValueError:
        pass
    try:
        return float(val)
    except ValueError:
        return val


def _simple_yaml_load(text: str) -> Dict[str, Any]:
    """İki seviyeli anahtar: değer YAML dosyaları için hafif standart kütüphane çözücüsü."""
    root: Dict[str, Any] = {}
    current_section: Dict[str, Any] | None = None

    for raw_line in text.splitlines():
        # Satır içi yorumları (tırnak dışında) temizle
        line = raw_line
        in_quote = False
        quote_char = ""
        for idx, ch in enumerate(raw_line):
            if ch in ('"', "'") and (not in_quote or ch == quote_char):
                in_quote = not in_quote
                quote_char = ch if in_quote else ""
            elif ch == "#" and not in_quote:
                line = raw_line[:idx]
                break

        if not line.strip():
            continue

        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        if ":" not in stripped:
            continue
        key, rest = stripped.split(":", 1)
        key = key.strip()
        rest = rest.strip()

        if indent == 0:
            if not rest:
                section: Dict[str, Any] = {}
                root[key] = section
                current_section = section
            else:
                root[key] = _parse_scalar(rest)
                current_section = None
        elif current_section is not None:
            current_section[key] = _parse_scalar(rest)

    return root


def load_config(path: str | Path) -> Dict[str, Any]:
    file_path = Path(path)
    text = file_path.read_text(encoding="utf-8")
    try:
        import yaml  # type: ignore

        loaded = yaml.safe_load(text)
        return loaded if isinstance(loaded, dict) else {}
    except ImportError:
        return _simple_yaml_load(text)

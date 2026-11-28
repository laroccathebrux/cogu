"""Copies the Cogu's recorded phrases (his ElevenLabs voice, ADR-004 item 5) into the app, with an index.

`sim/brain/eleven.py --say` / `Voice.record` keep every short phrase they made in
`build/elevenlabs/frases/<voice>/<sha1("eleven_flash_v2_5|text")[:16]>.mp3`. The app plays these offline and without
a key (the fixed phrases, and the face's demo). This finds the ones that are `eleven.fixed_phrases()` (plus the
"offline" phrase), copies them to `app/ios/Cogu/Voice/Frases/` and writes `frases.json` (text -> file).

    uv run python app/ios/tools/export_phrases.py        # from the repo root; no key, no network

Phrases not recorded yet are listed; record them with  uv run python sim/brain/eleven.py --say "..."  (needs the
key, in your shell only) and run this again.
"""

from __future__ import annotations

import hashlib
import json
import pathlib
import shutil
import sys

ROOT = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim" / "brain"))
import conversation as conv  # noqa: E402
import eleven  # noqa: E402

OUT = pathlib.Path(__file__).resolve().parents[1] / "Cogu" / "Voice" / "Frases"


def main() -> int:
    cfg = eleven.load_agent(missing_ok=True) or {}
    voice = cfg.get("voice_id") or eleven.VOICE
    src = eleven.CONFIG.parent / "frases" / voice
    phrases = list(dict.fromkeys(eleven.fixed_phrases() + [conv.OFFLINE]))
    OUT.mkdir(parents=True, exist_ok=True)
    for old in OUT.glob("frase_*.mp3"):
        old.unlink()
    index, missing = [], []
    for text in phrases:
        h = hashlib.sha1(f"{eleven.TTS_MODEL}|{text}".encode()).hexdigest()[:16]
        f = src / f"{h}.mp3"
        if not f.exists():
            missing.append(text)
            continue
        name = f"frase_{h}.mp3"           # (the app's resources are flattened: a unique prefix)
        shutil.copyfile(f, OUT / name)
        index.append({"text": text, "file": name})
    (OUT / "frases.json").write_text(json.dumps({"voice_id": voice, "model": eleven.TTS_MODEL, "phrases": index},
                                                ensure_ascii=False, indent=1) + "\n")
    print(f"{len(index)} phrases -> {OUT.relative_to(ROOT)}")
    for text in missing:
        print(f"  not recorded yet: {text}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

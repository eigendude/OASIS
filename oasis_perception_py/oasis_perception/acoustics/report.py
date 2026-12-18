################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Portable, media-synchronized acoustic review for one or more chapters."""

from __future__ import annotations

import html
import json
import re
import subprocess
import tempfile
import wave
from pathlib import Path
from urllib.parse import quote

import numpy as np
from oasis_perception.acoustics.recording import NS
from oasis_perception.acoustics.recording import RATE
from oasis_perception.acoustics.spectrum import FREQ
from oasis_perception.acoustics.spectrum import HOP
from oasis_perception.acoustics.telemetry import Row


def listening_copy(path: Path, pcm: np.ndarray) -> None:
    if path.suffix == ".flac":
        with tempfile.TemporaryDirectory(dir=path.parent) as scratch:
            dest: Path = Path(scratch) / "audio.flac"
            subprocess.run(
                [
                    "flac",
                    "-s",
                    "-5",
                    "--verify",
                    "--no-padding",
                    "--no-seektable",
                    "--force-raw-format",
                    "--endian=little",
                    "--sign=signed",
                    "--channels=1",
                    "--bps=16",
                    f"--sample-rate={RATE}",
                    "-o",
                    str(dest),
                    "-",
                ],
                input=pcm.astype("<i2", copy=False).tobytes(),
                check=True,
            )
            dest.replace(path)
        return
    with wave.open(str(path), "wb") as out:
        out.setparams((1, 2, RATE, 0, "NONE", "not compressed"))
        out.writeframes(pcm.tobytes())


def listening_path(folder: Path, stem: str) -> Path:
    """Prefer a FLAC listening track and allow historical WAV reports."""
    path: Path = folder / (stem + ".flac")
    return path if path.is_file() else folder / (stem + ".wav")


def listening_samples(path: Path) -> np.ndarray:
    """Decode the mono Station preview at its native sample rate."""
    if path.suffix == ".flac":
        data: bytes = subprocess.check_output(
            [
                "flac",
                "-s",
                "-d",
                "-c",
                "--force-raw-format",
                "--endian=little",
                "--sign=signed",
                str(path),
            ]
        )
    else:
        with wave.open(str(path)) as f:
            data = f.readframes(f.getnframes())
    return np.frombuffer(data, dtype="<i2")


def listening_duration(path: Path) -> float:
    """Read sample count from STREAMINFO without decoding a whole study."""
    if path.suffix == ".flac":
        with path.open("rb") as handle:
            header: bytes = handle.read(26)
        if (
            len(header) != 26
            or header[:4] != b"fLaC"
            or header[4] & 127
            or header[5:8] != bytes([0, 0, 34])
        ):
            raise ValueError("Missing FLAC STREAMINFO")
        # STREAMINFO packs rate (20), channels-1 (3), bits-1 (5), samples (36)
        fields: int = int.from_bytes(header[18:26], "big")
        samples: int = fields & ((1 << 36) - 1)
        if fields >> 44 != RATE or (fields >> 36) & 255 != 15 or not samples:
            raise ValueError("Expected a complete mono 16-bit Station track")
        return samples / RATE
    with wave.open(str(path)) as stream:
        return stream.getnframes() / stream.getframerate()


def points(
    rows: list[Row],
    spectra: np.ndarray,
    zero: int,
    offset: float,
    duration: float,
    name: str,
) -> list[list[object]]:
    # Display maximum amplitude per 62.5 Hz band up to Nyquist
    bands: np.ndarray = np.rint(
        spectra[:, :-1].reshape(len(rows), -1, 8).max(axis=2)
    ).astype(int)
    data: list[list[object]] = []
    for row, band in zip(rows, bands):
        t: float = (row["stamp_ns"] - zero) / NS
        if 0 <= t < duration:
            data.append(
                [
                    round(t + offset, 6),
                    row["dominant_hz"],
                    row["rms_dbfs"],
                    row["pwm1_dbfs"],
                    row["volts"],
                    row["station_ma"],
                    row["far_ma"],
                    row["speed_mm_s"],
                    row.get("phase", row["state"]),
                    name,
                    str(row["stamp_ns"]),
                    band.tolist(),
                ]
            )
    return data


def summary(session: Path, rows: list[Row], spectra: np.ndarray) -> str:
    meta: Row = json.loads((session / "manifest.yaml").read_text())["metadata"]
    mic: Row = json.loads((session / "microphone/audio.json").read_text())
    placement: Row = meta.get("microphone_placement", {})
    setup: list[str] = [
        str(meta.get("model") or mic.get("usb_id") or "Station microphone"),
        "48 kHz mono PCM",
    ]
    if "gain_step" in mic:
        setup.append(f"Gain step {mic['gain_step']}")
    if "motor_to_mic_surface_cm" in placement:
        setup.append(
            f"{placement['motor_to_mic_surface_cm']} cm from track motors to mic surface"
        )
    if placement.get("support"):
        setup.append(placement["support"])
    level: np.ndarray = np.median(spectra, axis=0)
    peaks: np.ndarray = (
        np.flatnonzero((level[1:-1] > level[:-2]) & (level[1:-1] > level[2:])) + 1
    )
    loudest: np.ndarray = peaks[np.argsort(-level[peaks])[:4]]
    tones: str = ", ".join(f"{FREQ[i]:,.1f} Hz" for i in loudest) or "None"
    rms: float = float(np.median([r["rms_dbfs"] for r in rows]))
    pwm: float = float(np.median([r["pwm1_dbfs"] for r in rows]))
    off: int = sum(r["state"] == "off" for r in rows)
    return f"""<p>{html.escape(" · ".join(setup))}</p>
<p>{off} of {len(rows)} windows with traction off &nbsp; · &nbsp; Median RMS {rms:.1f} dBFS &nbsp; · &nbsp; Median PWM band {pwm:.1f} dBFS</p>
<p>Strongest peaks in the median spectrum &nbsp; {tones}</p>"""


def report(
    path: Path,
    media: Path,
    duration: float,
    data: list[list[object]],
    template: Path | None = None,
    details: str = "",
    findings: str = "",
) -> None:
    title: str = html.escape(media.stem.replace("-", " ").capitalize())
    tag: str = "video" if media.suffix.lower() == ".mp4" else "audio"
    player: str = (
        f'<{tag} controls preload="metadata" src="{quote(media.name)}"></{tag}>'
    )
    value: str = json.dumps(data, separators=(",", ":"), allow_nan=False).replace(
        "<", "\\u003c"
    )
    content: str = (
        PANEL.replace("__DURATION__", str(duration))
        .replace("__HOP__", str(HOP / RATE))
        .replace("__DATA__", value)
    )
    if template:
        page: str = template.read_text()
        if "</body>" not in page or "<video" not in page:
            raise ValueError("Expected a report with a video and closing body")
        if path.parent.resolve() != template.parent.resolve():
            raise ValueError("Keep the report beside its existing assets")
        page, count = re.subn(
            r"""(<video\b[^>]*?\bsrc=)["'][^"']+["']""",
            lambda m: m[1] + '"' + quote(media.name) + '"',
            page,
            count=1,
        )
        if not count:
            raise ValueError("Expected a video source attribute")
        page = page.replace("</body>", content + "</body>", 1)
    else:
        page = f"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>{title} · Acoustic review</title><style>
body{{background:#081623;color:#eaf3fa;max-width:1140px;margin:auto;padding:3vw;font:16px/1.5 system-ui}}
a{{color:#75dfcf}}th,td{{padding:6px 9px;border-bottom:1px solid #274052}}video,audio{{width:100%;max-height:49vh}}h1{{font-size:clamp(24px,4vw,44px);letter-spacing:-.04em;margin:0 0 18px}}
small{{letter-spacing:.12em;color:#63dbbe}}</style><body>
<small>LEGO AI &nbsp; / &nbsp; ACOUSTIC TELEMETRY</small><h1>{title}</h1>
{details}{player}{content}{findings}</body></html>"""
    path.write_text(page)


PANEL: str = """<section id="acoustics">
<style>
#acoustics{background:#0d2132;color:#ecf5fb;font:15px/1.5 system-ui;padding:20px;margin:18px 0;border-radius:12px}
#acoustics canvas{width:100%;height:auto;cursor:crosshair;display:block}
#acoustics h2{font-size:20px;margin:0 0 8px}
#acoustics select{background:#1d384b;color:#fff;padding:5px;border:0;border-radius:4px;float:right}
#acoustics p{color:#adbfce;margin:8px 0}#ac-readout{font-variant-numeric:tabular-nums;color:#76ecd0;min-height:3em}
</style>
<label><select id="ac-limit" aria-label="Frequency range"><option value="6000">0–6 kHz</option>
<option value="2000">0–2 kHz</option><option value="24000">0–24 kHz</option></select></label>
<h2>Motor acoustics</h2>
<div id="ac-readout"></div>
<canvas id="ac-track" width="1100" height="450" aria-label="Spectrogram and dominant frequency by playback time"></canvas>
<p>Click either plot to seek. The dashed line marks 976.5625 Hz PWM. Brighter bands indicate higher amplitude, from −110 to −40 dBFS. The lower trace follows the strongest tone above 40 Hz. Gaps indicate unavailable audio.</p>
</section>
<script>
(()=>{
const data=__DATA__, duration=__DURATION__, hop=__HOP__;
const player=document.querySelector('video')||document.querySelector('audio'),c=document.querySelector('#ac-track'),
g=c.getContext('2d'),label=document.querySelector('#ac-readout'),limit=document.querySelector('#ac-limit');
const base=document.createElement('canvas');base.width=c.width;base.height=c.height;
const b=base.getContext('2d'),x=t=>78+1000*t/duration;
function render(){
 const max=+limit.value, n=max/62.5;
 b.fillStyle='#081623';b.fillRect(0,0,1100,450);b.font='15px system-ui';
 for(let r of data){
   let w=Math.max(1,1000*hop/duration);
   for(let j=0;j<n;j++){
     const a=Math.max(0,Math.min(1,(r[11][j]+110)/70));
     b.fillStyle='rgb('+Math.round(12+243*a*a)+','+Math.round(26+196*a)+','+Math.round(45+110*Math.sin(a*Math.PI))+')';
     b.fillRect(x(r[0])-w/2,254-224*(j+1)/n,w+.4,224/n+.5);
   }
 }
 b.fillStyle='#d4e6f0';b.fillText('Spectrogram  ·  Hz',78,20);b.fillText('Dominant frequency  ·  Hz',78,289);
 for(const [y,h] of [[254,224],[405,102]]){
   for(let k=0;k<=2;k++)b.fillText(String(k*max/2),12,y-h*k/2+4);
   b.strokeStyle='#ffd287';b.setLineDash([5,5]);b.beginPath();b.moveTo(78,y-h*976.5625/max);b.lineTo(1078,y-h*976.5625/max);b.stroke();b.setLineDash([]);
 }
 b.beginPath();b.strokeStyle='#66e2c4';b.lineWidth=2;let prev=-1;
 for(let [t,f] of data){
    if(f==null||f>max){prev=-1;continue}
    const y=405-102*f/max;
    if(t-prev>hop*1.6)b.moveTo(x(t),y);else b.lineTo(x(t),y);
    prev=t;
 }
 b.stroke();b.textAlign='center';
 for(let i=0;i<=5;i++)b.fillText((duration*i/5).toFixed(1)+' s',x(duration*i/5),435);
 b.textAlign='left';draw(player.currentTime);
}
const fmt=(n,unit)=>n==null?'—':n.toFixed(1)+unit;
function draw(t){
 g.drawImage(base,0,0);g.fillStyle='white';g.fillRect(x(t),28,2,379);
 let lo=0,hi=data.length;
 while(lo<hi){const m=(lo+hi)>>1;if(data[m][0]<t-hop/2)lo=m+1;else hi=m}
 const r=data[lo];let text=t.toFixed(3)+' s  ·  ';
 if(!r||Math.abs(r[0]-t)>hop*.55)text+='No complete window';
 else text+=r[9]+'  ·  '+r[8]+'  ·  '+fmt(r[1],' Hz')+'  ·  RMS '+fmt(r[2],' dBFS')+'  ·  PWM '+fmt(r[3],' dBFS')+'  ·  '+fmt(r[4],' V')+'  ·  Station '+fmt(r[5],' mA')+'  ·  Far '+fmt(r[6],' mA')+'  ·  '+fmt(r[7],' mm/s')+'  ·  '+r[10]+' ns';
 label.textContent=text;
}
c.onclick=e=>{player.currentTime=duration*Math.max(0,Math.min(1,(e.offsetX*c.width/c.clientWidth-78)/1000));draw(player.currentTime)};
limit.onchange=render;render();
player.addEventListener('seeked',()=>draw(player.currentTime));
if(player.requestVideoFrameCallback){
 function frame(now,meta){draw(meta.mediaTime);player.requestVideoFrameCallback(frame)}
 player.requestVideoFrameCallback(frame);
}else{
 function tick(){draw(player.currentTime);if(!player.paused)requestAnimationFrame(tick)}
 player.addEventListener('play',tick);
}
})();
</script>"""

#!/usr/bin/env python3
"""Generate the CAS aural alert clips of groundstation/aural/ (H135 Helionix style).

A warning is the attention tone then the voice (repeated by the simulator until acknowledged), a
caution the single chime then the voice (once); advisories are silent. The simulator decides what
to say and which player says it (sim/aural.c; the image generator when it is connected with its
sound on, else the ground station's js/aural.js), and both players play these files:

    tone-warning.wav    attention tone (two tones, twice), synthesised here
    tone-caution.wav    single chime, synthesised here
    <clip>.wav          the voice of each warning and caution of the CAS table
                        (apps/fcs/src/fcs_lane.c k_cas), <clip> = the text in lower case with
                        dashes ("ENG 1 FAIL" -> eng-1-fail.wav, as sim/aural.c aural_clip_name)
    index.json          clip, text, level and words spoken of each

The voices are made offline with the Windows speech synthesiser (System.Speech, the "Zira" voice
when installed, else the default one) through PowerShell, as 16-bit mono PCM at 11025 Hz (small
files, plain for both players). Abbreviations are spoken as words (SPOKEN below).

    python tools/gen_aural.py            write the clips (Windows; tones anywhere)
    python tools/gen_aural.py --check    exit 1 if a warning or caution has no clip, or if
                                         index.json is out of date (any OS, for CI)

Plain Python 3.6 or later, standard library only.
"""

import argparse
import json
import math
import os
import re
import struct
import subprocess
import sys
import tempfile
import wave

ROOT = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
CAS_SOURCE = os.path.join(ROOT, 'apps', 'fcs', 'src', 'fcs_lane.c')
OUT = os.path.join(ROOT, 'groundstation', 'aural')
RATE = 11025
VOICE = 'Zira'
SPEECH_RATE = 1  # System.Speech -10..10: a little brisker than the default

# How an abbreviation of a CAS text is spoken
SPOKEN = {
    'ENG': 'engine', 'HYD': 'hydraulic', 'PRESS': 'pressure', 'TOT': 'T O T', 'MGB': 'main gearbox',
    'TGB': 'tail gearbox', 'FCC': 'F C C', 'FCS': 'F C S', 'OEI': 'O E I', 'XFER': 'transfer',
    'ACT': 'actuator', 'FWD': 'forward', 'AHRS': 'A H R S', 'IMU': 'I M U', 'FMS': 'F M S',
    'TEMP': 'temperature', 'NO': 'no', 'A': 'A', 'B': 'B', 'C': 'C', '1': 'one', '2': 'two',
    'MSA': 'minimum safe altitude', 'DEST': 'destination',
    'GEN': 'generator', 'DISCON': 'disconnected', 'DC': 'D C', 'ESS': 'essential', 'BATT': 'battery',
    'DISCH': 'discharging', 'AUTOROT': 'autorotation', 'LAND': 'landing',
}


def cas_table():
    """(text, level) of every CAS message, from the k_cas table of fcs_lane.c."""
    src = open(CAS_SOURCE, encoding='utf-8').read()
    m = re.search(r'k_cas\[CAS_COUNT\]\s*=\s*\{(.*?)\n\};', src, re.S)
    if not m:
        sys.exit('gen_aural: k_cas not found in %s' % CAS_SOURCE)
    return re.findall(r'\{\s*"([^"]+)"\s*,\s*CAS_(WARNING|CAUTION|ADVISORY)\s*\}', m.group(1))


def clip_name(text):
    """As sim/aural.c aural_clip_name: lower case, runs of other characters become one dash."""
    words = re.findall(r'[A-Za-z0-9]+', text)
    return '-'.join(w.lower() for w in words)


def spoken(text):
    return ' '.join(SPOKEN.get(w, w.lower()) for w in text.split())


def write_wav(path, samples):
    with wave.open(path, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(b''.join(struct.pack('<h', max(-32767, min(32767, int(round(s * 32767))))) for s in samples))


def tone(freqs, seconds, amp, decay=0.0, ramp=0.01):
    """A sum of sines (equal parts), an exponential decay (1/s) and short ramps against clicks."""
    n = int(seconds * RATE)
    out = []
    for i in range(n):
        t = i / RATE
        env = min(1.0, t / ramp, (seconds - t) / ramp) * math.exp(-decay * t)
        out.append(amp * env * sum(math.sin(2.0 * math.pi * f * t) for f in freqs) / len(freqs))
    return out


def silence(seconds):
    return [0.0] * int(seconds * RATE)


def make_tones():
    # warning: high-low attention tone, twice (about 0.8 s)
    hi_lo = tone([988.0], 0.17, 0.55) + silence(0.02) + tone([740.0], 0.17, 0.55) + silence(0.04)
    write_wav(os.path.join(OUT, 'tone-warning.wav'), hi_lo + hi_lo)
    # caution: one chime, a bell's partials dying away (0.6 s)
    write_wav(os.path.join(OUT, 'tone-caution.wav'), tone([1046.5, 2093.0, 3140.0], 0.6, 0.6, decay=6.0, ramp=0.004))


def make_voices(items):
    """All voices in one PowerShell run (System.Speech), 16-bit mono 11025 Hz."""
    lines = ['Add-Type -AssemblyName System.Speech',
             '$s = New-Object System.Speech.Synthesis.SpeechSynthesizer',
             "$v = $s.GetInstalledVoices() | Where-Object { $_.VoiceInfo.Name -like '*%s*' } | Select-Object -First 1" % VOICE,
             'if ($v) { $s.SelectVoice($v.VoiceInfo.Name) }',
             '$s.Rate = %d' % SPEECH_RATE,
             '$f = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(%d, '
             '[System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono)' % RATE,
             'Write-Output ("voice: " + $s.Voice.Name)']
    for clip, words in items:
        path = os.path.join(OUT, clip + '.wav').replace("'", "''")
        lines.append("$s.SetOutputToWaveFile('%s', $f); $s.Speak('%s')" % (path, words.replace("'", "''")))
    lines.append('$s.SetOutputToNull(); $s.Dispose()')
    fd, script = tempfile.mkstemp(suffix='.ps1')
    with os.fdopen(fd, 'w', encoding='utf-8-sig') as f:
        f.write('\n'.join(lines) + '\n')
    try:
        subprocess.check_call(['powershell', '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', script])
    finally:
        os.remove(script)


def trim(path, threshold=400, margin=0.03):
    """Cut the synthesiser's silence before and after the words (smaller files, prompter voice)."""
    with wave.open(path, 'rb') as w:
        n = w.getnframes()
        data = struct.unpack('<%dh' % n, w.readframes(n))
    loud = [i for i, x in enumerate(data) if abs(x) >= threshold]
    if not loud:
        return
    pad = int(margin * RATE)
    a, b = max(0, loud[0] - pad), min(n, loud[-1] + pad)
    with wave.open(path, 'wb') as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(struct.pack('<%dh' % (b - a), *data[a:b]))


def index(table):
    return [{'clip': clip_name(t), 'text': t, 'level': lvl.lower(), 'words': spoken(t)}
            for t, lvl in table if lvl != 'ADVISORY']


def index_text(items):
    return json.dumps({'tones': {'warning': 'tone-warning', 'caution': 'tone-caution'}, 'rate': RATE,
                       'clips': items}, indent=1) + '\n'


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--check', action='store_true', help='exit 1 if a clip is missing or index.json is stale')
    a = ap.parse_args()
    items = index(cas_table())
    text = index_text(items)
    idx = os.path.join(OUT, 'index.json')
    if a.check:
        bad = [i['clip'] for i in items if not os.path.isfile(os.path.join(OUT, i['clip'] + '.wav'))]
        bad += [t for t in ('tone-warning', 'tone-caution') if not os.path.isfile(os.path.join(OUT, t + '.wav'))]
        old = open(idx, encoding='utf-8').read() if os.path.isfile(idx) else ''
        if bad or old != text:
            print('gen_aural: %s; run python tools/gen_aural.py on Windows' %
                  ('missing clips: ' + ', '.join(bad) if bad else 'index.json out of date'))
            return 1
        print('gen_aural: %d voice clips and 2 tones present' % len(items))
        return 0
    os.makedirs(OUT, exist_ok=True)
    make_tones()
    if os.name == 'nt':
        make_voices([(i['clip'], i['words']) for i in items])
        for i in items:
            trim(os.path.join(OUT, i['clip'] + '.wav'))
    else:
        print('gen_aural: the voices need Windows (System.Speech); only the tones were written')
    with open(idx, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    total = sum(os.path.getsize(os.path.join(OUT, n)) for n in os.listdir(OUT))
    print('gen_aural: %d voice clips, 2 tones, %.0f kB in %s' % (len(items), total / 1024.0, OUT))
    return 0


if __name__ == '__main__':
    sys.exit(main())

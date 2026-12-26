"""Offline MDX qlog review for ACpilot bfcd2ec, Python 3.14+.

Run python mdx_review.py ROUTE_SUFFIX with a ten-digit hex route suffix.
Looks only in ~/Downloads unless --folder is supplied. No device or network I/O.
Output is relative to the first carState. No coordinates, raw text or identifiers.
Only for this cereal schema. Cross-check with the native reader before drawing
conclusions. latActive is a control request, not measured steering response.
"""
import argparse
from collections import Counter, defaultdict
from compression import zstd
import math
from pathlib import Path
import re
import struct

BUILD = b'bfcd2ec602a6d97a532ade0d3c844ff18ba61944'
TOPICS = {13: 'radarState', 19: 'calibration', 22: 'carState', 23: 'carControl',
          24: 'plan', 107: 'mads', 128: 'lane', 129: 'pose', 130: 'selfdrive', 151: 'monitoring'}
LIMIT = 128 * 1024 * 1024


def require(ok):
  if not ok:
    raise ValueError('incomplete or incompatible data')


def pointer(buf, p):
  word, count = struct.unpack_from('<iI', buf, p)
  require(word & 3 == 0)
  start = p + 8 + (word >> 2) * 8
  size, n = (count & 65535) * 8, count >> 16
  require(0 <= start <= start + size + n * 8 <= len(buf))
  return buf[start:start + size], start + size, n


def child(buf, pos, n, k):
  return pointer(buf, pos + 8 * k)[0] if k < n else None


def alert_name(buf, pos, n):
  if n < 3:
    return None
  word, info = struct.unpack_from('<iI', buf, pos + 16)
  if not word and not info:
    return ''
  require(word & 3 == 1 and info & 7 == 2)
  start = pos + 24 + 8 * (word >> 2)
  end = start + (info >> 3)
  require(0 <= start < end <= len(buf) and buf[end - 1] == 0)
  name = bytes(buf[start:end - 1])
  if not name:
    return ''
  if re.fullmatch(rb'[A-Za-z0-9_]{1,64}/[A-Za-z0-9_]{1,32}', name):
    return name.decode('ascii')
  return 'unclassified'


def decode(kind, buf, data, pos, n):
  if kind == 22:
    speed = struct.unpack_from('<f', data)[0] * 2.236936292
    require(math.isfinite(speed) and -10 <= speed <= 200)
    cruise = child(buf, pos, n, 2)
    return dict(mph=round(speed, 1), acc=bool(cruise[0] & 1) if cruise else None,
                gas=bool(data[8] & 1), brake=bool(data[8] & 2), steeringPressed=bool(data[8] & 4),
                signal=('off', 'left', 'right', 'both')[(data[8] >> 5) & 3],
                tempFault=bool(data[44] & 4), permanentFault=bool(data[44] & 8))
  if kind == 23:
    return dict(lat=bool(data[0] & 4), longitudinal=bool(data[0] & 8))
  if kind == 107:
    m = child(buf, pos, n, 0)
    return dict(mads=bool(m[2] & 2) if m else None)
  if kind == 128:
    m = child(buf, pos, n, 2)
    if not m:
      return dict(lane=None)
    state, direction = struct.unpack_from('<HH', m)
    require(state <= 3 and direction <= 2)
    return dict(lane=('off' if not state else ('?', 'left', 'right')[direction] + '-' +
                      ('off', 'prepare', 'start', 'finish')[state]))
  if kind == 130:
    return dict(engaged=bool(data[2] & 1), override=struct.unpack_from('<H', data)[0] == 4,
                alert=alert_name(buf, pos, n))
  return {}


def read_segment(raw):
  rows, seen, invalid = [], Counter(), Counter()
  p = 0
  end_marker = build = False
  while p < len(raw):
    count = struct.unpack_from('<I', raw, p)[0] + 1
    require(count <= 512)
    sizes = struct.unpack_from(f'<{count}I', raw, p + 4)
    base = p + (1 + count // 2) * 8
    p = base + 8 * sum(sizes)
    require(p <= len(raw) and sizes[0] >= 4)
    buf = memoryview(raw)[base:base + 8 * sizes[0]]
    root, pos, n = pointer(buf, 0)
    require(len(root) == 16 and n == 1)
    stamp, tag, flags = struct.unpack_from('<QHB', root)
    kind = tag + 1 + (tag >= 66)
    if kind == 1:
      build |= BUILD in raw[base:p]
      continue
    if kind == 73:
      marker = pointer(buf, pos)[0]
      end_marker |= struct.unpack_from('<H', marker)[0] in (0, 1)
      continue
    if kind not in TOPICS:
      continue
    seen[kind] += 1
    fields = None
    if flags & 1:
      invalid[kind] += 1
    elif kind in (22, 23, 107, 128, 130):
      fields = decode(kind, buf, *pointer(buf, pos))
    if kind in (22, 23, 107, 128, 130):
      rows.append((stamp / 1e9, kind, fields))
  require(end_marker and seen[22])
  return rows, seen, invalid, build


def report(rows):
  rows.sort(key=lambda r: r[0])
  origin = next(t for t, k, _ in rows if k == 22)
  cache, last, totals, overrides = {}, {}, Counter(), Counter()
  previous = None
  events = []
  for t, k, values in rows:
    cache[k] = (t, values)
    if k != 22:
      continue
    if not values or (previous is not None and t - previous > .35):
      last = {}
    previous = t
    if not values:
      continue
    row = dict(values)
    for topic, (when, packet) in cache.items():
      if packet and t - when <= (.8 if topic == 128 else .25):
        row.update(packet)
    def state(key):
      return {True: 'on', False: 'off', None: '?'}.get(row.get(key), row.get(key))
    totals[(state('lat'), state('acc'))] += 1
    if row.get('override'):
      overrides[('steer+gas' if row['steeringPressed'] and row['gas'] else 'steer' if row['steeringPressed']
                 else 'gas' if row['gas'] else 'neither')] += 1
    changes = []
    for key in ('lat', 'acc', 'engaged', 'mads', 'longitudinal', 'signal', 'lane', 'alert',
                'override', 'tempFault', 'permanentFault'):
      v = row.get(key)
      if v is not None and v != last.get(key) and (v or key in last or key in ('lat', 'acc', 'mads', 'engaged')):
        changes.append(f'{key}={state(key) or "clear"}')
    if changes:
      events.append(f'{t-origin:7.1f}s {row["mph"]:5.1f}mph lat={state("lat")} acc={state("acc")} ' +
                    ' '.join(changes))
    last = row
  print('Valid vehicle samples by lateral request / cruise enabled')
  for (lat, acc), count in sorted(totals.items()):
    print(lat, acc, count)
  print('Override samples by concurrent driver inputs', dict(overrides))
  print('Transitions relative to first carState. ? means unavailable. Gaps restart state.')
  print(*events, sep='\n')


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('suffix')
  parser.add_argument('--folder', type=Path, default=Path.home() / 'Downloads')
  parser.add_argument('--expected', type=int, default=22)
  args = parser.parse_args()
  if not re.fullmatch('[0-9a-f]{10}', args.suffix) or not 1 <= args.expected <= 1000:
    parser.error('Check the route suffix and segment count.')
  files = defaultdict(list)
  for path in args.folder.glob('*' + args.suffix + '--*qlog*.zst'):
    m = re.search(r'--' + args.suffix + r'--(\d+)--qlog(?: \(\d+\))?\.zst$', path.name)
    if m and path.is_file():
      files[int(m[1])].append(path)
  rows, seen, invalid = [], Counter(), Counter()
  missing = []
  for i in range(args.expected):
    for path in sorted(files[i], key=lambda x: len(x.name)):
      try:
        with zstd.open(path, 'rb') as f:
          raw = f.read(LIMIT + 1)
        require(len(raw) <= LIMIT)
        part, counts, bad, build = read_segment(raw)
        require(build or i != 0)
      except (OSError, EOFError, ValueError, IndexError, struct.error, zstd.ZstdError) as e:
        print('Rejected segment', i, type(e).__name__)
        continue
      rows.extend(part)
      seen.update(counts)
      invalid.update(bad)
      break
    else:
      missing.append(i)
  print('Segments accepted', args.expected - len(missing), 'of', args.expected)
  print('Missing or unreadable', missing)
  if 0 in missing:
    raise SystemExit('Need segment zero with matching build. No analysis generated.')
  for k, name in TOPICS.items():
    print(name, 'samples', seen[k], 'invalid', invalid[k])
  report(rows)
  if missing:
    raise SystemExit('Partial coverage only.')


if __name__ == '__main__':
  main()

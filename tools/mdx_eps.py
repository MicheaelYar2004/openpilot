"""Read-only MDX EPS analysis for bfcd2ec. Python 3.14+, no dependencies.

python mdx_eps.py ROUTE_SUFFIX [--folder PATH] [--segments 1 3 6 7 9 10 12 17]
Read standard downloaded rlogs only. Print aggregate observations, no route IDs or GPS.
The EPS active bit, angle and torque sensor do not establish delivered motor torque.
"""
import argparse
from collections import Counter, defaultdict
from compression import zstd
import math
from pathlib import Path
import re
import struct

BUILD = b'bfcd2ec602a6d97a532ade0d3c844ff18ba61944'
STATUS = ('normal', 'TJA-lockout', 'no-torque-1', 'low-speed-lockout', 'no-torque-2', 'fault-1', 'temporary')


def check(condition):
  if not condition:
    raise ValueError('unsupported or incomplete recording')


def frames(f):
  total = 0
  while header := f.read(8):
    count, first = struct.unpack('<II', header)
    count += 1
    check(count <= 512 and first >= 4)
    table = header + f.read(8 * (count // 2))
    length = 8 * sum(struct.unpack_from(f'<{count}I', table, 4))
    total += length
    check(length <= 64 * 1024**2 and total <= 768 * 1024**2)
    raw = f.read(length)
    check(len(raw) == length and struct.unpack_from('<II', raw) == (0, 65538))
    stamp, tag, invalid = struct.unpack_from('<QHB', raw, 8)
    yield stamp, tag + 1 + (tag >= 66), not (invalid & 1), memoryview(raw)[:8 * first], raw


def ptr(buf, p, kind=0):
  word, high = struct.unpack_from('<iI', buf, p)
  check(word & 3 == kind)
  start = p + 8 + (word >> 2) * 8
  check(0 <= start <= len(buf))
  return start, high


def obj(buf, p):
  start, high = ptr(buf, p)
  end, n = start + (high & 65535) * 8, high >> 16
  check(end + 8 * n <= len(buf))
  return buf[start:end], end, n


def eps_frame(buf):
  # cereal CanData composite list, Bosch MDX powertrain receive bus only.
  start, info = ptr(buf, 24, 1)
  check(info & 7 == 7)
  tag, words, pointers = struct.unpack_from('<IHH', buf, start)
  count = tag >> 2
  check(tag & 3 == 0 and words == pointers == 1 and count * 2 == info >> 3)
  check(start + 8 + count * 16 <= len(buf))
  results = []
  for i in range(count):
    p = start + 8 + 16 * i
    if struct.unpack_from('<I', buf, p)[0] != 399 or buf[p + 6] != 1:
      continue
    data, size = ptr(buf, p + 8, 1)
    check(size == (7 << 3 | 2) and data + 7 <= len(buf))
    # _bosch_2018.dbc STEER_STATUS, status nibble and STEER_CONTROL_ACTIVE.
    flags = buf[data + 4]
    results.append((flags >> 4, bool(flags & 8)))
  return results[0] if len(results) == 1 else None


def collect(stream):
  rows = []
  build = platform = ended = False
  for t, k, valid, buf, raw in frames(stream):
    if k == 1:
      build |= BUILD in raw
    elif k == 69 and valid:
      _, pos, n = obj(buf, 24)
      check(n >= 2)
      start, size = ptr(buf, pos + 8, 1)
      check(size & 7 == 2 and bytes(buf[start:start + (size >> 3)]) == b'ACURA_MDX_4G\0')
      platform = True
    elif k == 73:
      ended |= struct.unpack_from('<H', obj(buf, 24)[0])[0] in (0, 1)
    elif k in (5, 22, 23, 127):
      value = None
      if valid and k == 5:
        value = eps_frame(buf)
        if value is None:
          # Never carry a previous active bit through an absent frame.
          rows.append((t, k, None))
          continue
      elif valid:
        data, pos, n = obj(buf, 24)
        if k == 22:
          speed = struct.unpack_from('<f', data, 0)[0] * 2.236936292
          angle, driver_torque = struct.unpack_from('<ff', data, 16)
          check(all(map(math.isfinite, (speed, angle, driver_torque))) and -10 <= speed <= 200)
          if data[9] & 4:
            value = speed, angle, driver_torque, bool(data[8] & 4), bool(data[44] & 4)
        elif k == 23:
          value = bool(data[0] & 4)
        elif n:
          actuators = obj(buf, pos)[0]
          if len(actuators) >= 36:
            value = struct.unpack_from('<f', actuators, 32)[0]
            check(math.isfinite(value))
      rows.append((t, k, value))
  check(build and platform and ended and any(k == 22 and v is not None for t, k, v in rows))
  return sorted(rows, key=lambda x: (x[0], x[1] == 22))


def summarize(rows):
  stats = defaultdict(Counter)
  recent = {}
  transitions = []
  prior = None
  origin = rows[0][0]
  for t, k, value in rows:
    if k != 22:
      recent[k] = (t, value)
      continue
    if value is None:
      prior = None
      continue
    def fresh(topic):
      stamp, item = recent.get(topic, (-1, None))
      return item if 0 <= t - stamp <= 30_000_000 else None
    mph, angle, torque, pressed, fault = value
    lat, out, eps = fresh(23), fresh(127), fresh(5)
    band = '<40' if mph < 40 else '40-<46' if mph < 46 else '46+'
    group = stats[(band, 'unknown' if lat is None else 'request' if lat else 'off')]
    group['samples'] += 1
    group['driver_input'] += int(pressed)
    group['temporary_fault'] += int(fault)
    if eps is None:
      group['no_feedback'] += 1
    else:
      code, active = eps
      group[STATUS[code] if code < len(STATUS) else 'other'] += 1
      group['active_bit'] += int(active)
    if out is None:
      group['no_output_sample'] += 1
    elif lat and out != 0 and not pressed:
      group['nonzero_output_no_driver_flag'] += 1
      group['feedback_unknown' if eps is None else 'feedback_active' if eps[1] else 'feedback_inactive'] += 1
    state = (lat, fault, band, eps[0] if eps else None)
    if state != prior and (lat or fault or (prior and (prior[0] or prior[1]))):
      transitions.append((round((t-origin)/1e9, 3), round(mph, 2), lat, out, eps, round(angle, 2), torque, pressed, fault))
    prior = state
  return stats, transitions


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('suffix')
  parser.add_argument('--folder', type=Path, default=Path.home() / 'Downloads')
  parser.add_argument('--segments', type=int, nargs='+', default=[1, 3, 6, 7, 9, 10, 12, 17])
  args = parser.parse_args()
  if not re.fullmatch('[0-9a-f]{10}', args.suffix):
    parser.error('Expected ten hexadecimal characters')
  files = defaultdict(list)
  for path in args.folder.glob('*--' + args.suffix + '--*rlog*.zst'):
    match = re.search(r'--' + args.suffix + r'--(\d+)--rlog(?: \(\d+\))?\.zst$', path.name)
    if match and path.is_file():
      files[int(match[1])].append(path)
  missing = []
  for i in sorted(set(args.segments)):
    for path in sorted(files[i], key=lambda p: len(p.name)):
      try:
        with zstd.open(path, 'rb') as stream:
          rows = collect(stream)
        stats, changes = summarize(rows)
      except (ValueError, IndexError, struct.error, OSError, EOFError, zstd.ZstdError) as e:
        print('Rejected', i, type(e).__name__)
        continue
      print('Segment', i, 'by mph and lateral request')
      for key, counts in sorted(stats.items()):
        print(*key, dict(counts))
      print('seconds mph lat outputCAN (EPSstatus,active) angleDeg driverSensor driverFlag tempFault')
      for row in changes[:40]:
        print(*row)
      if len(changes) > 40:
        print('Additional transitions omitted', len(changes) - 40)
      break
    else:
      missing.append(i)
  if missing:
    raise SystemExit(f'Missing or incompatible segments {missing}')


if __name__ == '__main__':
  main()

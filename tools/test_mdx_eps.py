"""Run python tools/test_mdx_eps.py on Python 3.14+ without device dependencies."""
import ast
import io
from pathlib import Path
import struct
from types import SimpleNamespace as Obj
import unittest

if __package__:
  from . import mdx_eps as eps
else:
  import mdx_eps as eps


def load_label():
  # Run the actual pure functions without initializing raylib, sockets or Params.
  root = Path(__file__).resolve().parents[1]
  hud = root / 'selfdrive/ui/sunnypilot/mici/onroad/acpilot_hud.py'
  tree = ast.parse(hud.read_text(encoding='utf-8'))
  tree.body = [f for f in tree.body if isinstance(f, ast.FunctionDef) and f.name in ('_fresh', '_mdx_eps_label', '_mdx_steering_label')]
  namespace = {}
  exec(compile(tree, str(hud), 'exec'), namespace)
  return namespace['_mdx_steering_label']


class Signals(dict):
  pass


class TestMDX(unittest.TestCase):
  def test_hud(self):
    label = load_label()
    cs = Obj(canValid=True, steerFaultPermanent=False, steerFaultTemporary=False, cruiseState=Obj(enabled=True))
    cc = Obj(latActive=True)
    sm = Signals(carState=cs, carControl=cc, selfdriveState=Obj(enabled=True), selfdriveStateSP=Obj(mads=Obj(enabled=True)))
    sm.valid, sm.alive = dict.fromkeys(sm, True), dict.fromkeys(sm, True)
    sm.recv_frame, sm.recv_time = dict.fromkeys(sm, 5), dict.fromkeys(sm, 10.0)
    state = Obj(started=True, started_frame=1, CP=Obj(carFingerprint='ACURA_MDX_4G'), sm=sm)
    self.assertEqual(label(state, 10), 'REQ / EPS UNKNOWN')
    self.assertEqual(label(state, 10.3), 'STEERING UNKNOWN')
    cs.steerFaultTemporary = True
    self.assertEqual(label(state, 10), 'ASSIST UNAVAILABLE')
    cs.steerFaultTemporary = False
    cc.latActive = False
    self.assertEqual(label(state, 10), 'NO STEER REQUEST')
    cs.canValid = False
    self.assertEqual(label(state, 10), 'STEERING UNKNOWN')
    state.CP.carFingerprint = 'OTHER'
    self.assertIsNone(label(state, 10))

  def test_feedback(self):
    root = Path(__file__).resolve().parents[1]
    source = root / 'opendbc_repo/opendbc/car/honda/carstate.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    tree.body = [f for f in tree.body if isinstance(f, ast.FunctionDef) and f.name == '_copy_mdx_eps']
    namespace = {}
    exec(compile(tree, str(source), 'exec'), namespace)
    copy = namespace['_copy_mdx_eps']
    label = load_label()
    cs = Obj(canValid=True, steerFaultPermanent=False, steerFaultTemporary=False)
    sm = Signals(carState=cs, carStateSP=Obj(), carControl=Obj(latActive=True),
                 selfdriveState=Obj(enabled=True), selfdriveStateSP=Obj())
    sm.valid, sm.alive = dict.fromkeys(sm, True), dict.fromkeys(sm, True)
    sm.recv_frame, sm.recv_time = dict.fromkeys(sm, 5), dict.fromkeys(sm, 10.0)
    state = Obj(started=True, started_frame=1, CP=Obj(carFingerprint='ACURA_MDX_4G'), sm=sm)
    self.assertEqual(label(state, 10), 'REQ / EPS UNKNOWN')
    for status, active, expected in [(0, 0, 'INACTIVE'), (1, 0, 'LOCKOUT'), (3, 0, 'LOCKOUT'),
                                     (3, 1, 'UNKNOWN'), (4, 1, 'UNKNOWN'), (0, 2, 'UNKNOWN'), (0, 1, 'ACTIVE')]:
      signals = dict(STEER_STATUS=status, STEER_CONTROL_ACTIVE=active)
      times = dict.fromkeys(signals, 9_900_000_000)
      cp = Obj(vl={'STEER_STATUS': signals}, ts_nanos={'STEER_STATUS': times})
      sm['carStateSP'] = Obj(mdxEpsMonoTime=0)
      copy(cp, sm['carStateSP'])
      self.assertEqual(label(state, 10), 'REQ / EPS ' + expected)
    sp = sm['carStateSP']
    self.assertEqual(label(state, 10.001), 'REQ / EPS UNKNOWN')
    sp.mdxEpsMonoTime = 10_000_000_001
    self.assertEqual(label(state, 10), 'REQ / EPS UNKNOWN')
    sp.mdxEpsMonoTime = 10_000_000_000
    sm.valid['carStateSP'] = False
    self.assertEqual(label(state, 10), 'REQ / EPS UNKNOWN')
    sm.valid['carStateSP'] = True
    cs.steerFaultPermanent = True
    self.assertEqual(label(state, 10), 'ASSIST UNAVAILABLE')
    cs.steerFaultPermanent = False
    sm['carControl'].latActive = False
    self.assertEqual(label(state, 10), 'NO STEER REQUEST')
    times['STEER_STATUS'] += 1
    out = Obj(mdxEpsMonoTime=0)
    copy(cp, out)
    self.assertEqual(out.mdxEpsMonoTime, 0)
    copy(Obj(), out)
    self.assertEqual(out.mdxEpsMonoTime, 0)

  def test_recorded_status(self):
    # Synthetic receive-only Cap'n Proto list fixture, never sent to a vehicle.
    b = bytearray(64)
    struct.pack_into('<II', b, 24, 1, 23)
    struct.pack_into('<IHH', b, 32, 4, 1, 1)
    struct.pack_into('<I', b, 40, 399)
    b[46] = 1
    struct.pack_into('<II', b, 48, 1, 58)
    b[60] = 0x30
    self.assertEqual(eps.eps_frame(b), (3, False))
    b[60] = 8
    self.assertEqual(eps.eps_frame(b), (0, True))
    b[46] = 0
    self.assertIsNone(eps.eps_frame(b))
    b[46] = 1
    with self.assertRaises(ValueError):
      eps.eps_frame(b[:-2])

  def test_age_override_and_bands(self):
    rows = [(0, 23, True), (0, 127, 90), (0, 5, (0, True)), (0, 22, (39, 1, 2, False, False)),
            (1, 22, (40, 1, 2, True, False)), (2, 5, (3, False)), (2, 22, (46, 1, 2, False, False)),
            (40_000_000, 22, (39, 1, 2, False, True))]
    counts, _ = eps.summarize(rows)
    self.assertEqual(counts['<40', 'request']['feedback_active'], 1)
    self.assertEqual(counts['40-<46', 'request']['nonzero_output_no_driver_flag'], 0)
    self.assertEqual(counts['46+', 'request']['feedback_inactive'], 1)
    self.assertEqual(counts['<40', 'unknown']['no_feedback'], 1)
    self.assertEqual(counts['<40', 'unknown']['temporary_fault'], 1)

  def test_truncation(self):
    with self.assertRaises(ValueError):
      eps.collect(io.BytesIO(struct.pack('<II', 0, 4)))


if __name__ == '__main__':
  unittest.main()

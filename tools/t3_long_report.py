#!/usr/bin/env python3
"""
VW T3 retrofit: long tuning report (speed holding).

Run on the comma 3X after a drive:
  cd /data/openpilot && /usr/local/venv/bin/python3 tools/t3_long_report.py            # newest route
  ... tools/t3_long_report.py 000000d1--ef379849c5                                     # one route
  ... tools/t3_long_report.py 000000d1--ef379849c5 --write                             # also write /data/t3_tune.json

What it shows:
 1. Hold table: per speed band, how much accel request (out) openpilot had to send to hold the
    speed on a flat road, and where the throttle poti was. This is the "Grundgas".
 2. Oscillation: only in phases where openpilot should just hold the set speed (no lead car
    close, close to the set speed). Speed error, how often the GAS-ECU switched gas on/off
    and how much the request swung. Lower is better, compare drives before/after a change.
 3. Suggested tune: the current feedforward plus what the integrator still had to add.
    With --write it is saved to /data/t3_tune.json and used after the next openpilot start.

NOT FOR PUBLIC ROADS.
"""
import argparse
import collections
import glob
import json
import os
import statistics as st
import sys

sys.path.insert(0, '/data/openpilot')
from openpilot.tools.lib.logreader import LogReader  # noqa: E402

REALDATA = '/data/media/0/realdata'
TUNE_FILE = '/data/t3_tune.json'
GAS_ON, GAS_OFF = 0.05, 0.0      # GAS-ECU: ACCEL_EIN / gas off at <= 0
SAMPLE_NS = int(0.1e9)           # 10 Hz is enough


def load_tune():
  try:
    from opendbc.car.toyota.carcontroller import get_t3_tune
    return get_t3_tune()
  except Exception:
    pass
  tune = {'ki_bp': [0., 5., 35.], 'ki_v': [0.8, 0.5, 0.3],
          'ff_bp_kmh': [0., 15., 30., 65., 85., 105., 125.], 'ff_v': [0., 0.10, 0.15, 0.12, 0.16, 0.22, 0.25]}
  if os.path.exists(TUNE_FILE):
    tune.update(json.load(open(TUNE_FILE)))
  return tune


def interp(x, xp, fp):
  if x <= xp[0]:
    return fp[0]
  for i in range(len(xp) - 1):
    if x <= xp[i + 1]:
      return fp[i] + (fp[i + 1] - fp[i]) * (x - xp[i]) / (xp[i + 1] - xp[i])
  return fp[-1]


def newest_route():
  segs = glob.glob(f'{REALDATA}/*--*--*')
  if not segs:
    sys.exit('no routes in ' + REALDATA)
  newest = max(segs, key=os.path.getmtime)
  return newest.rsplit('--', 1)[0].rsplit('/', 1)[1]


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument('route', nargs='?', help='e.g. 000000d1--ef379849c5 (default: newest)')
  ap.add_argument('--write', action='store_true', help=f'write the suggested tune to {TUNE_FILE}')
  ap.add_argument('--share', type=float, default=0.8, help='share of the measured hold value to use (default 0.8)')
  args = ap.parse_args()

  route = args.route or newest_route()
  segs = sorted(glob.glob(f'{REALDATA}/{route}--*'), key=lambda s: int(s.rsplit('--', 1)[1]))
  if not segs:
    sys.exit(f'route {route} not found')
  tune = load_tune()
  print(f'route {route}, {len(segs)} segments')
  print(f'tune now: ki {tune["ki_v"]} @ {tune["ki_bp"]} m/s, ff {tune["ff_v"]} @ {tune["ff_bp_kmh"]} km/h\n')

  cs = cc = out = lp = lead = None
  poti = None
  pitch = 0.
  last = 0
  hold = collections.defaultdict(list)   # speed band -> (out, aTarget, poti)
  # oscillation, only while "cruising"
  cruise_s = 0.
  verr = []
  outs = []
  potis = []
  gas_switches = 0
  brake_samples = 0
  gas_on = None

  for seg in segs:
    try:
      lr = LogReader(seg + '/rlog.zst')
    except Exception:
      continue
    for m in lr:
      w = m.which()
      if w == 'carState':
        cs = m.carState
      elif w == 'carControl':
        cc = m.carControl
        pitch = cc.orientationNED[1] if len(cc.orientationNED) > 1 else 0.
      elif w == 'carOutput':
        out = m.carOutput.actuatorsOutput
      elif w == 'longitudinalPlan':
        lp = m.longitudinalPlan
      elif w == 'radarState':
        lead = m.radarState.leadOne
      elif w == 'can':
        for f in m.can:
          if f.src == 0 and f.address == 0x5F1 and len(f.dat) >= 2:
            poti = f.dat[0] << 8 | f.dat[1]
        continue
      if w != 'carState' or None in (cc, out, lp) or m.logMonoTime - last < SAMPLE_NS:
        continue
      last = m.logMonoTime
      if not cc.longActive or cs.gasPressed or cs.brakePressed:
        gas_on = None
        continue

      v = cs.vEgo * 3.6
      a_out = out.accel

      # 1. hold table: flat, steady speed, plan wants ~0
      if abs(cs.aEgo) < 0.15 and abs(lp.aTarget) < 0.1 and abs(pitch) < 0.01:
        hold[int(v // 10) * 10].append((a_out, lp.aTarget, poti))

      # 2. oscillation: no close lead, near set speed, above 30 km/h
      no_lead = lead is None or not lead.present or lead.dRel > max(40., cs.vEgo * 3.)
      if v > 30 and no_lead and cs.vCruise > 0 and abs(v - cs.vCruise) < 6 and abs(lp.aTarget) < 0.3:
        cruise_s += SAMPLE_NS * 1e-9
        verr.append(v - cs.vCruise)
        outs.append(a_out)
        if poti is not None:
          potis.append(poti)
        if a_out < -0.05:
          brake_samples += 1
        now_on = a_out >= GAS_ON if gas_on is None else (a_out > GAS_OFF if gas_on else a_out >= GAS_ON)
        if gas_on is not None and now_on != gas_on:
          gas_switches += 1
        gas_on = now_on
      else:
        gas_on = None

  print('1) HOLD TABLE (flat road, holding speed)')
  print('   km/h      n   out med   out p25..p75   ff now   poti med')
  sugg = {}
  for k in sorted(hold):
    rows = hold[k]
    if len(rows) < 20:
      continue
    o = sorted(r[0] - r[1] for r in rows)
    p = [r[2] for r in rows if r[2] is not None]
    ff_now = interp(k + 5, tune['ff_bp_kmh'], tune['ff_v'])
    sugg[k + 5] = st.median(o)
    pm = f'{st.median(p):6.0f}' if p else '     -'
    print(f'   {k:3d}-{k + 10:<4d} {len(o):5d}   {st.median(o):+.2f}    {o[len(o) // 4]:+.2f}..{o[3 * len(o) // 4]:+.2f}    {ff_now:+.2f}   {pm}')
  print('   out = what openpilot sent to the GAS-ECU. It already contains "ff now"; the rest came from the integrator.\n')

  print('2) OSCILLATION (cruising near the set speed, no lead car close)')
  if cruise_s < 60:
    print(f'   only {cruise_s:.0f} s of cruising, not enough for a statement\n')
  else:
    mins = cruise_s / 60.
    sd_v = st.pstdev(verr)
    sd_o = st.pstdev(outs)
    print(f'   cruising time        {mins:6.1f} min')
    print(f'   speed error          mean {st.mean(verr):+.1f} km/h, std {sd_v:.2f} km/h')
    print(f'   request (out)        std {sd_o:.3f} m/s2')
    print(f'   gas on/off switches  {gas_switches / mins:6.1f} per min   (GAS-ECU: on >= {GAS_ON}, off <= {GAS_OFF})')
    print(f'   brake requests       {100. * brake_samples / len(outs):5.1f} % of the time')
    if potis:
      potis.sort()
      print(f'   poti p10..p90        {potis[len(potis) // 10]}..{potis[9 * len(potis) // 10]}')
    verdict = 'smooth' if gas_switches / mins < 0.5 and sd_v < 1.0 else 'swinging'
    print(f'   -> {verdict}  (aim: < 0.5 switches/min and speed std < 1 km/h)\n')

  print('3) SUGGESTED FEEDFORWARD')
  if len(sugg) < 2:
    print('   not enough hold data\n')
    return
  bp = tune['ff_bp_kmh']
  new_v = []
  for x, cur in zip(bp, tune['ff_v'], strict=True):
    if x < 15:
      new_v.append(cur)
      continue
    near = [k for k in sugg if abs(k - x) <= 10]
    if not near:
      new_v.append(cur)
      continue
    measured = st.mean(sugg[k] for k in near)
    # the measured value is ff + integrator; move ff towards share * measured
    new_v.append(round(max(0., min(0.6, args.share * measured)), 2))
  print('   km/h   ' + '  '.join(f'{x:5.0f}' for x in bp))
  print('   now    ' + '  '.join(f'{x:5.2f}' for x in tune['ff_v']))
  print('   new    ' + '  '.join(f'{x:5.2f}' for x in new_v))
  new = dict(tune, ff_v=new_v)
  if args.write:
    with open(TUNE_FILE, 'w') as f:
      json.dump(new, f, indent=2)
    print(f'\n   written to {TUNE_FILE}. Used after the next openpilot start (reboot).')
  else:
    print(f'\n   not written. Run with --write to save it to {TUNE_FILE}.')
  print('   Rule of thumb: still swinging slowly -> lower ki_v; speed creeps away slowly -> raise ff or ki_v.')


if __name__ == '__main__':
  main()

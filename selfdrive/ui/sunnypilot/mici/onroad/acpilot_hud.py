"""ACpilot supplemental, read-only MICI HUD.

No vehicle commands, Params writes, alert suppression or modification to
engagement, torque or driver-monitoring state. Existing alert and HUD
renderers always follow this overlay. Unknown/invalid state fails closed.
"""
import math
import time

import numpy as np
import pyray as rl
from openpilot.selfdrive.ui.mici.onroad.torque_bar import arc_bar_pts, TORQUE_ANGLE_SPAN
from openpilot.system.ui.lib.shader_polygon import draw_polygon
from cereal import log
from openpilot.selfdrive.ui.ui_state import UIStatus
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached


COURSE_FONT_SIZE = 34
COURSE_WEIGHT_OFFSET = 0.65

DIRECTIONS = (
  "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
  "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW",
)


def _fresh(sm, service, started_frame, now, max_age=0.5):
  """Require new, alive, valid telemetry from this drive."""
  try:
    return (sm.recv_frame[service] > started_frame and
            sm.alive[service] and sm.valid[service] and
            0 <= now - sm.recv_time[service] <= max_age)
  except (AttributeError, KeyError, TypeError, ValueError):
    return False


def _clear_view(state, alert, bsm, now):
  """Avoid optional overlays whenever native warnings might need the view."""
  if not state.started or alert is not None or bsm:
    return False
  sm = state.sm
  if not all(_fresh(sm, topic, state.started_frame, now)
             for topic in ("selfdriveState", "carState")):
    return False
  try:
    ss, cs = sm["selfdriveState"], sm["carState"]
    # Ordinary turn signals are not alerts. The native turn/BSM
    # indication is drawn later; actual blind-spot warnings still win.
    return ss.alertSize == 0 and not cs.leftBlindspot and not cs.rightBlindspot
  except (AttributeError, KeyError, TypeError, ValueError):
    return False


def _fully_disengaged(state, now):
  """Check authoritative read-only state, including independent MADS steering."""
  if not state.started or state.status != UIStatus.DISENGAGED:
    return False
  sm = state.sm
  if not all(_fresh(sm, topic, state.started_frame, now)
             for topic in ("selfdriveState", "selfdriveStateSP", "carControl")):
    return False
  try:
    ss, sp, cc = sm["selfdriveState"], sm["selfdriveStateSP"], sm["carControl"]
    return (ss.state == log.SelfdriveState.OpenpilotState.disabled and
            not state.engaged and not ss.enabled and not sp.mads.enabled and
            not cc.enabled and not cc.latActive and not cc.longActive)
  except (AttributeError, KeyError, TypeError, ValueError):
    return False


def _mdx_eps_label(state, now):
  """EPS activity is controller feedback, never proof of delivered torque."""
  sm = state.sm
  unknown = "REQ / EPS UNKNOWN"
  if not _fresh(sm, "carStateSP", state.started_frame, now, 0.1):
    return unknown
  try:
    sp = sm["carStateSP"]
    stamp = sp.mdxEpsMonoTime
    if not stamp or not 0 <= int(now * 1e9) - stamp <= 100_000_000:
      return unknown
    if sp.mdxEpsStatus in (1, 3):
      return unknown if sp.mdxEpsActive else "REQ / EPS LOCKOUT"
    if sp.mdxEpsStatus != 0:
      return unknown
    return "REQ / EPS ACTIVE" if sp.mdxEpsActive else "REQ / EPS INACTIVE"
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return unknown


def _mdx_steering_label(state, now):
  """Separate lateral intent from the MDX controller report."""
  if not state.started or getattr(getattr(state, "CP", None), "carFingerprint", None) != "ACURA_MDX_4G":
    return None
  sm = state.sm
  if not all(_fresh(sm, k, state.started_frame, now, 0.25)
             for k in ("carState", "carControl", "selfdriveState", "selfdriveStateSP")):
    return "STEERING UNKNOWN"
  try:
    cs, cc = sm["carState"], sm["carControl"]
    if not cs.canValid:
      return "STEERING UNKNOWN"
    if cs.steerFaultTemporary or cs.steerFaultPermanent:
      return "ASSIST UNAVAILABLE"
    if cc.latActive:
      return _mdx_eps_label(state, now)
    if sm["selfdriveState"].enabled or sm["selfdriveStateSP"].mads.enabled or cs.cruiseState.enabled:
      return "NO STEER REQUEST"
  except (AttributeError, KeyError, TypeError, ValueError):
    return "STEERING UNKNOWN"
  return None


def _enum_ordinal(value):
  """Normalize a Cap'n Proto dynamic enum or a synthetic/ordinal value."""
  value = getattr(value, "raw", getattr(value, "value", value))
  return int(value)


def _dm_overlay_status(state, now, fully_disengaged):
  """Label standby/vision status without changing the monitoring policy."""
  sm = state.sm
  if not _fresh(sm, "driverMonitoringState", state.started_frame, now):
    return "unknown" if fully_disengaged else None
  try:
    dm = sm["driverMonitoringState"]
    if (dm.lockout or dm.alwaysOnLockout or
        _enum_ordinal(dm.alertLevel) != _enum_ordinal(log.DriverMonitoringState.AlertLevel.none)):
      return None  # Never present standby over an active monitoring warning.
    policy = _enum_ordinal(dm.activePolicy)
    vision = _enum_ordinal(log.DriverMonitoringState.MonitoringPolicy.vision)
    wheeltouch = _enum_ordinal(log.DriverMonitoringState.MonitoringPolicy.wheeltouch)
    if policy not in (vision, wheeltouch):
      return "unknown" if fully_disengaged else None
    # In the matching monitoring policy, awareness is reset when assistance
    # is fully off and always-on enforcement is disabled. The selected policy
    # may remain vision, so checking policy alone misses this standby case.
    if fully_disengaged and not state.always_on_dm and not dm.alwaysOn:
      return "standby"
    if policy == wheeltouch:
      return "wheeltouch"
    return None  # Native active vision indication stays authoritative.
  except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
    return "unknown" if fully_disengaged else None


def _gps_course(state, now):
  """GPS course over ground, not a magnetic compass or standstill heading."""
  sm = state.sm
  for topic in ("gpsLocationExternal", "gpsLocation"):
    if not _fresh(sm, topic, state.started_frame, now, max_age=2.0):
      continue
    try:
      gps = sm[topic]
      bearing = float(gps.bearingDeg)
      accuracy = float(gps.bearingAccuracyDeg)
      speed = float(gps.speed)
      if (not gps.hasFix or not all(map(math.isfinite, (bearing, accuracy, speed))) or
          not 0 <= bearing < 360 or not 0 < accuracy <= 20 or speed < 2.0):
        continue
      degrees = int(math.floor(bearing + 0.5)) % 360
      sector = int(math.floor((bearing + 11.25) / 22.5)) % len(DIRECTIONS)
      return DIRECTIONS[sector], f"{degrees:03d}°"
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      continue
  return None


class ACpilotHud:
  def __init__(self):
    # Per-drive cache only. A stationary GPS receiver cannot establish
    # current vehicle heading from course over ground.
    self._course_drive = None
    self._last_course = None
    self._font_bold = gui_app.font(FontWeight.BOLD)
    self._font_regular = gui_app.font(FontWeight.ROMAN)
    # Reuse the same stock textures used by the native MICI HUD.
    self._wheel = gui_app.texture("icons_mici/wheel.png", 50, 50)
    self._dm_person = gui_app.texture("icons_mici/onroad/driver_monitoring/dm_person.png", 52, 52)
    self._dm_background = gui_app.texture("icons_mici/onroad/driver_monitoring/dm_background.png", 60, 60)

  def _text(self, font, text, size, center_x, y, color):
    bounds = measure_text_cached(font, text, size)
    rl.draw_text_ex(font, text, rl.Vector2(center_x - bounds.x / 2, y), size, 0, color)

  def _course_text(self, text, center_x, y, color):
    # The native MICI fonts include Inter Bold, but no heavier weight.
    # A subpixel second pass adds a restrained amount of stroke weight.
    self._text(self._font_bold, text, COURSE_FONT_SIZE,
               center_x - COURSE_WEIGHT_OFFSET / 2, y, color)
    self._text(self._font_bold, text, COURSE_FONT_SIZE,
               center_x + COURSE_WEIGHT_OFFSET / 2, y, color)

  @staticmethod
  def _overlaps(a, b):
    return (b is not None and a.x < b.x + b.width and a.x + a.width > b.x and
            a.y < b.y + b.height and a.y + a.height > b.y)

  def _course_reading(self, state, now):
    """Use current good course in motion, explicitly mark cached course at rest."""
    if not state.started:
      self._course_drive = None
      self._last_course = None
      return None, False
    if self._course_drive != state.started_frame:
      self._course_drive = state.started_frame
      self._last_course = None
    if not _fresh(state.sm, "carState", state.started_frame, now):
      return None, False
    try:
      cs = state.sm["carState"]
      speed = float(cs.vEgo)
      if not math.isfinite(speed):
        return None, False
      if cs.standstill and abs(speed) <= 0.2:
        return self._last_course, self._last_course is not None
      # At very low speeds do not treat a lingering GPS bearing as current.
      if cs.standstill or speed < 2.0:
        return None, False
      course = _gps_course(state, now)
      if course is not None:
        self._last_course = course
      return course, False
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
      return None, False

  def _course_box(self, rect, course, cached):
    direction, degrees = course if course is not None else ("--", "---°")
    size = COURSE_FONT_SIZE
    width = max(measure_text_cached(self._font_bold, value, size).x
                for value in (*DIRECTIONS, "000°", "888°", direction, degrees)) + 18
    if width > rect.width * 0.34:
      return None
    line_height = max(measure_text_cached(self._font_bold, value, size).y
                      for value in (direction, degrees))
    last_height = measure_text_cached(self._font_regular, "LAST", 12).y + 2 if cached else 0
    return rl.Rectangle(rect.x + rect.width - width - 16, rect.y + 8,
                        width, 2 * line_height + 9 + last_height)

  def _draw_course(self, rect, course, cached, box, avoid=None):
    # Direction and degrees occupy one top-right block. Cached readings
    # remain gray and labeled LAST, never presented as a live heading.
    if box is None or self._overlaps(box, avoid):
      return
    direction, degrees = course if course is not None else ("--", "---°")
    size = COURSE_FONT_SIZE
    color = rl.WHITE if course is not None and not cached else rl.Color(175, 175, 175, 255)
    cx = box.x + box.width / 2
    line_height = max(measure_text_cached(self._font_bold, value, size).y
                      for value in (direction, degrees))
    rl.draw_rectangle_rounded(box, 0.25, 8, rl.Color(0, 0, 0, 155))
    self._course_text(direction, cx, box.y + 2, color)
    self._course_text(degrees, cx, box.y + line_height + 3, color)
    if cached:
      self._text(self._font_regular, "LAST", 12, cx, box.y + 2 * line_height + 4, color)

  def _draw_vision_status(self, rect, hud, dm_renderer, status, avoid=None):
    # Keep the native driver warning, active cone, and top-icon priority.
    if status is None or hud.drawing_top_icons():
      return
    dm_alpha = getattr(getattr(dm_renderer, "_fade_filter", None), "x", 1)
    # When a previously-active native icon is still fading, do not draw
    # a contradictory indication. In manual standby the native renderer
    # can retain its vision policy flag even after the icon has faded.
    if getattr(dm_renderer, "effective_active", True) and dm_alpha > 0.03:
      return
    dx, dy = rect.x + 16, rect.y + 10
    area = rl.Rectangle(dx, dy, 78, 60)
    if self._overlaps(area, avoid):
      return
    grey = rl.Color(172, 172, 172, 225)
    if dm_alpha <= 0.03:
      rl.draw_texture_ex(self._dm_background, rl.Vector2(dx, dy), 0.0, 1.0, rl.Color(170, 170, 170, 175))
      rl.draw_texture_ex(self._dm_person, rl.Vector2(dx + 4, dy + 4), 0.0, 1.0, grey)
    if status == "unknown":
      self._text(self._font_bold, "?", 20, dx + 68, dy + 32, grey)
      return
    label = "STBY" if status == "standby" else "VISION OFF"
    self._text(self._font_regular, label, 11, dx + 70, dy + 9, grey)
    red = rl.Color(255, 64, 64, 255)
    # Match the lower-right person-icon X in both displayed policies.
    # The status label still distinguishes standby from wheel-touch mode.
    x1, x2 = (40, 54)
    rl.draw_line_ex(rl.Vector2(dx + x1, dy + 36), rl.Vector2(dx + x2, dy + 50), 4, red)
    rl.draw_line_ex(rl.Vector2(dx + x2, dy + 36), rl.Vector2(dx + x1, dy + 50), 4, red)

  def _draw_manual_indicators(self, rect, hud, angle):
    # Wheel reads the actual measured angle. The assistance-torque arc
    # remains neutral and explicitly labeled while no assistance is active.
    grey = rl.Color(172, 172, 172, 225)
    wheel_alpha = getattr(getattr(hud, "_wheel_alpha_filter", None), "x", 255)
    if wheel_alpha <= 5 and angle is not None:
      w, h = self._wheel.width, self._wheel.height
      px = int(rect.x + 21 + w / 2)
      py = int(rect.y + rect.height - 14 - h / 2)
      rl.draw_texture_pro(self._wheel, rl.Rectangle(0, 0, w, h),
                          rl.Rectangle(px, py, w, h), (w / 2, h / 2), -angle, grey)

    torque_bar = getattr(hud, "_torque_bar", None)
    bar_alpha = getattr(getattr(torque_bar, "_torque_line_alpha_filter", None), "x", 1)
    if bar_alpha <= 0.02:
      # Exact zero-torque geometry from the native MICI arc renderer,
      # not fabricated driver or actuator torque.
      scale = getattr(torque_bar, "_scale", 1.0)
      if not math.isfinite(scale) or scale <= 0 or scale > 2:
        return
      height, radius, offset_y = 14 * scale, 1200 * scale, 22 * scale
      cx = rect.x + rect.width / 2 + 8
      cy = rect.y + rect.height + radius - offset_y
      pts = arc_bar_pts(radius + height / 2, height, -90 - TORQUE_ANGLE_SPAN / 2,
                        -90 + TORQUE_ANGLE_SPAN / 2, cap_radius=7 * scale)
      pts = pts + np.array([cx, cy], dtype=np.float32)
      draw_polygon(rect, pts, color=rl.Color(255, 255, 255, 52))
      rl.draw_circle(int(cx), int(rect.y + rect.height - offset_y - height / 2),
                     5 * scale, grey)
      self._text(self._font_regular, "ASSIST OFF", 10, cx,
                 rect.y + rect.height - offset_y - height - 13, grey)

  def _draw_manual(self, rect, hud, angle, course_box):
    # Dimming applies to the view below native overlays only; never change
    # the physical screen brightness or the native visual-alert renderer.
    rl.draw_rectangle_rec(rect, rl.Color(0, 0, 0, 42))

    # Fit the centered label to the actual MICI viewport.
    center_x = rect.x + rect.width / 2
    size = 30
    title = "DISENGAGED"
    subtitle = "Manual driving"
    title_size = measure_text_cached(self._font_bold, title, size)
    if title_size.x > rect.width * 0.77:
      size = max(16, int(size * rect.width * 0.77 / title_size.x))
      title_size = measure_text_cached(self._font_bold, title, size)
    subtitle_size = measure_text_cached(self._font_regular, subtitle, 16)
    width = max(title_size.x, subtitle_size.x) + 28
    height = title_size.y + subtitle_size.y + 17
    center_y = rect.y + rect.height * 0.49
    x, y = center_x - width / 2, center_y - height / 2
    label_rect = rl.Rectangle(x, y, width, height)
    # Leave the enlarged course block unobstructed. Prefer a slight
    # horizontal adjustment when there is room below the DM icon; on
    # narrower layouts try below the course, without covering the arc.
    if self._overlaps(label_rect, course_box):
      left_x = course_box.x - width - 6
      if left_x >= rect.x + 12 and y >= rect.y + 74:
        x = left_x
        center_x = x + width / 2
        label_rect = rl.Rectangle(x, y, width, height)
      else:
        below = course_box.y + course_box.height + 4
        if below + height <= rect.y + rect.height - 64:
          y = below
          label_rect = rl.Rectangle(x, y, width, height)

    rl.draw_rectangle_rounded(label_rect, 0.25, 8, rl.Color(0, 0, 0, 170))
    self._text(self._font_bold, title, size, center_x, y + 6, rl.WHITE)
    self._text(self._font_regular, subtitle, 16, center_x, y + 6 + title_size.y, rl.WHITE)

    self._draw_manual_indicators(rect, hud, angle)
    return label_rect

  def _draw_mdx_status(self, rect, state, now, hud, course_box):
    if hud.drawing_top_icons():
      return None
    text = _mdx_steering_label(state, now)
    if not text:
      return None
    left = rect.x + 100
    right = course_box.x - 6 if course_box is not None else rect.x + rect.width - 16
    for size in (20, 18, 16, 14):
      bounds = measure_text_cached(self._font_bold, text, size)
      width = bounds.x + 18
      if width <= right - left:
        cx = max(left + width / 2, min(rect.x + rect.width / 2, right - width / 2))
        box = rl.Rectangle(cx - width / 2, rect.y + 9, width, bounds.y + 12)
        rl.draw_rectangle_rounded(box, 0.35, 8, rl.Color(0, 0, 0, 205))
        color = rl.WHITE if text == "NO STEER REQUEST" else rl.Color(255, 199, 93, 255)
        self._text(self._font_bold, text, size, cx, box.y + 6, color)
        return box
    return None

  def render(self, rect, state, alert, hud, dm_renderer):
    now = time.monotonic()
    # Remember valid courses even when an alert temporarily owns the view.
    course, cached = self._course_reading(state, now)
    # Fail closed on small or interrupted camera layouts.
    if rect.width < 360 or rect.height < 180:
      return
    bsm = hud._has_blind_spot_detected()
    if not _clear_view(state, alert, bsm, now):
      return

    course_box = self._course_box(rect, course, cached)
    label_rect = None
    manual = _fully_disengaged(state, now)
    if manual:
      try:
        angle = float(state.sm["carState"].steeringAngleDeg)
        if not math.isfinite(angle):
          angle = None
      except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        angle = None
      label_rect = self._draw_manual(rect, hud, angle, course_box)
    else:
      label_rect = self._draw_mdx_status(rect, state, now, hud, course_box)
    self._draw_vision_status(rect, hud, dm_renderer, _dm_overlay_status(state, now, manual), avoid=label_rect)
    # Retain course in both modes, with native warning priority unchanged.
    self._draw_course(rect, course, cached, course_box, avoid=label_rect)

"""Slalom driver = state machine (S2) + steering controller (S3) in one node.

Input : ConeArray (from the simulator, the OpenCV detector or the AI model)
Output: Twist on /cmd_vel  (linear.x = throttle, angular.z = steering)

States
  IDLE     : does nothing (manual driving with the controller is possible)
  APPROACH : drive to a point next to the nearest yellow cone,
             left/right alternating; a new cone is detected when the
             nearest cone suddenly is much farther away (the old one is passed)
  SEARCH   : no yellow cone visible -> drive slowly towards the cone line,
             red cone close -> steer right, blue cone close -> steer left
  SPIN     : (only with spin_enable) a blue cone close ahead -> 2 full turns
             with fixed throttle and full steering for spin_time_s, then back
             to the slalom (passed cones and next side are kept)
  DONE     : stopped in front of the pink cone

Side rule (parameter side_rule, 04.12.)
  'alternate' (default): only yellow cones, left/right alternating (the normal slalom)
  'color'              : yellow AND red cones are slalom cones, the colour gives the side:
                         yellow -> pass on the left, red -> pass on the right.
                         Same colour twice -> same side twice = straight between them.
                         n_cones > 0: after that many passed cones a red cone counts as
                         pink (YOLO sometimes sees the pink stop cone as red).

Safety
  - Watchdog: no cone message for `watchdog_s` -> stop
  - Controller: L1 or circle -> IDLE + an immediate zero command, triangle -> start
  - Ctrl+C or a crash -> one last zero command before the node exits
  - When not driving, the node sends a few zero commands and then stays
    silent, so the PS controller can drive the car manually.

Steering convention inside this file: positive = LEFT (ROS standard).
The real car uses positive = RIGHT -> parameter steering_sign = -1.
"""
import math
import signal
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy, LaserScan
from rclpy.qos import qos_profile_sensor_data
from slalom_interfaces.msg import Cone, ConeArray


class SlalomBrain:
    """Pure logic, no ROS -> can be tested without a car or ROS."""

    def __init__(self, wheelbase=0.33, turning_radius=0.63, offset=0.55,
                 first_side_left=True, stop_dist=0.7, new_cone_jump=0.8,
                 search_steer=0.4, wall_dist=1.0, pass_max_x=1.0, pass_cooldown=8, hold_frames=4, ignore_frames=12, clear_frames=25, pink_hold=15, pink_lost_stop=1.0, steer_gain=1.0, min_lookahead=0.0, clear_always=False, side_check=False, side_max_frames=25, pink_after=0, pink_max_y=9.0,
                 spin_enable=False, spin_color=Cone.BLUE, spin_max_x=1.0, spin_max_y=1.0, spin_frames=3,
                 spin_time_s=20.0, spin_steer=1.0, spin_dir='left', spin_rearm_s=3.0,
                 blue_final=False, spin_delay_s=0.0, spin_min_passed=0, final_max_s=8.0,
                 blue_mem_s=0.0, mem_speed=0.4, color_guard_x=0.0, spin_pink_count=0, spin_max_s=15.0, blue_min_x=1.4, early_pass_x=0.0,
                 side_rule='alternate', color_lock_x=0.9, n_cones=0, color_pass_x=0.0, color_search_steer=0.0):
        self.color_pass_x = color_pass_x              # m, color mode: cone closer than this ahead counts as passed (0 = off)
        self.color_search_steer = color_search_steer  # color mode: steering while searching after a pass (0 = search_steer)
        if side_rule not in ('alternate', 'color'):
            raise ValueError(f"side_rule must be 'alternate' or 'color', not {side_rule!r}")
        self.color_sides = side_rule == 'color'
        self.color_lock_x = color_lock_x    # m, closer than this the side of the cone is kept (no flicker)
        self.n_cones = n_cones              # number of slalom cones (only color mode, 0 = unknown)
        # SPIN: a close blue cone -> 2 full turns (spin_time_s), see spin_step()
        if spin_dir not in ('left', 'right'):
            raise ValueError(f"spin_dir must be 'left' or 'right', not {spin_dir!r}")
        self.spin_enable = spin_enable
        self.spin_color = spin_color        # Cone.BLUE = 4
        self.spin_max_x = spin_max_x        # m, the blue cone must be closer than this ahead...
        self.spin_max_y = spin_max_y        # m, ...and not more than this to the side
        self.spin_frames = spin_frames      # consecutive cone messages with the close blue cone before turning (no false start)
        self.spin_time_s = spin_time_s      # s, duration of the 2 turns (measure on the car)
        self.spin_steer = spin_steer        # 0..1, steering during the turns (1 = full lock)
        self.spin_dir = 1 if spin_dir == 'left' else -1
        # 05.12. blue_final (colour mode): blue = last slalom cone, passed on the RIGHT (cone on our left),
        # then spin_delay_s straight + one full circle around it, then ONLY drive to pink and stop
        # (yellow/red/blue ignored -> the car cannot drive the slalom back).
        self.blue_final = blue_final
        self.spin_delay_s = spin_delay_s    # s straight after the trigger, so the blue cone ends up inside the circle
        self.spin_min_passed = spin_min_passed  # blue only counts after this many passed cones (YOLO sometimes says blue for yellow)
        self.blue_mem_s = blue_mem_s        # s, blue_final: remember the blue cone this long when YOLO loses it (dead reckoning), 0 = off
        self.mem_speed = mem_speed          # m/s, real speed for the dead reckoning (throttle 0.3 ~ 0.4 m/s)
        self.color_guard_x = color_guard_x  # m, colour mode: never steer towards a cone closer than this beside/ahead of us (0 = off)
        self.spin_pink_count = spin_pink_count  # blue_final: end the circle at the N-th time pink is straight ahead (0 = 75..130 % rule)
        self.early_pass_x = early_pass_x    # m, normal slalom (05.12.): cone closer than this ahead counts as passed -> turn in earlier (0 = off)
        self.blue_min_x = blue_min_x        # m, blue_mem: a NEW blue cone must be seen at least this far away
        self.spin_max_s = spin_max_s        # s, blue_final with spin_pink_count: end the circle anyway after this
        self.final_max_s = final_max_s      # s, after the circle: stop anyway if pink is not reached
        self.spin_rearm_s = spin_rearm_s    # s, after the turns: no close blue cone for this long before a new SPIN can start
        self.wheelbase = wheelbase
        self.max_steer = math.atan(wheelbase / turning_radius)  # rad
        self.offset = offset                # m, lateral distance when passing a cone
        self.first_side = 1 if first_side_left else -1
        self.stop_dist = stop_dist          # m, stop this far before the pink cone
        self.new_cone_jump = new_cone_jump  # m, jump in distance = old cone passed
        self.search_steer = search_steer    # -1..1, steering while searching
        self.wall_dist = wall_dist          # m, wall cones closer than this count
        self.pass_max_x = pass_max_x        # m, a cone only counts as passed if it was this close
        self.ignore_frames = ignore_frames  # updates after a pass in which close cones (the passed one) are ignored
        self.side_check = side_check        # LiDAR: only turn to the next side when that side is free
        self.pink_max_y = pink_max_y        # m, only a pink cone about straight ahead (|y| < this) can stop the car (wall cones are beside us)
        self.pink_after = pink_after        # pink is only believed after this many passed yellow cones (red wall cones look pink sometimes)
        self.side_max_frames = side_max_frames  # max updates to wait for a free side (then turn anyway)
        self.blocked = {1: False, -1: False}    # set by the node from /scan: +1 = left, -1 = right
        self.clear_always = clear_always    # drive straight past EVERY cone that left the view, not only the last one
        self.steer_gain = steer_gain        # factor on the cone-following steering (human data: steer earlier)
        self.min_lookahead = min_lookahead  # m, aim point at least this far ahead (human data: ease off close to the cone)
        self.pink_lost_stop = pink_lost_stop  # m, pink seen closer than this and then lost (too close for the camera) -> stop
        self.clear_frames = clear_frames    # updates to drive straight past the last yellow cone before turning to pink
        self.pink_hold = pink_hold          # updates to wait for a flickering yellow cone before turning to pink
        self.hold_frames = hold_frames      # updates to keep steering if the yellow cone drops out briefly
        self.pass_cooldown = pass_cooldown  # updates (~11 Hz) before the next pass can count
        self.reset()

    def reset(self):
        self.state = 'IDLE'
        self.side = self.first_side         # +1 = pass on the left, -1 = right
        self.passed = 0
        self.last_x = None
        self.since_pass = 999
        self.missing = 0
        self.last_steer = 0.0
        self.clear = 0
        self.pink_recent = 0
        self.end_phase = False
        self.pink_close = 0
        self.last_y = 0.0
        self.side_wait = 0
        self.lost_dir = 0              # +1/-1 = cone lost before passing it, it was left/right
        self.spin_seen = 0             # consecutive messages with a close blue cone
        self.spin_t0 = None            # time the turns started
        self.spin_prev = 'APPROACH'    # state to go back to after the turns
        self.spin_armed = True         # False after the turns until the blue cone is out of sight
        self.spin_gone_t = None        # time the close blue cone was last missing (start of 'out of sight')
        self.spins = 0                 # number of SPINs done
        self.final = False             # blue_final: circle done, only pink matters
        self.blue_mem = None           # blue_final: remembered blue cone (x, y) in the car frame
        self.blue_age = 0.0
        self.pink_events = 0           # times pink came straight ahead during the circle
        self.pink_event_t = -99.0
        self.out_steer = 0.0           # last steering actually sent (for the dead reckoning)
        self.final_t = 0.0
        self.final_close = 0
        self.color_for = -1            # color mode: pass count for which the side was set from the colour

    def start(self):
        self.reset()
        self.state = 'APPROACH'

    def stop(self):
        self.state = 'IDLE'

    def spin_step(self, cones, now):
        """Blue-cone turns. Call with every cone message BEFORE update().
        cones: list of (color, x, y); now: time in s.
        Returns the steering (-1..1, positive = left) while turning, or None = no SPIN,
        drive the normal slalom with update(). update() is not called during SPIN, so
        the slalom memory (passed, side, last cone) is the same before and after."""
        if not self.spin_enable or self.state in ('IDLE', 'DONE') or self.final:
            return None
        if self.state == 'SPIN':
            if now - self.spin_t0 < self.spin_delay_s:
                return 0.0                  # blue_final: straight on until the blue cone is beside us
            e = now - self.spin_t0 - self.spin_delay_s
            if self.blue_final:
                # end the circle when the pink cone is straight ahead (after at least 75 % of the circle),
                # at the latest after 130 % -> a slightly wrong spin_time_s does not matter
                pink_ahead = [1 for c, x, y in cones if c == Cone.PINK and x > 0.0
                              and abs(math.atan2(y, x)) < math.radians(12.0)]
                if self.spin_pink_count > 0:
                    # t71: pink comes straight ahead after ~half a circle (car would drive back to red after 360);
                    # the 2nd time = 180 + 360 = 540 degrees around blue -> then pink
                    if pink_ahead and now - self.pink_event_t > 2.0:
                        self.pink_events += 1
                        self.pink_event_t = now
                    if self.pink_events < self.spin_pink_count and e < self.spin_max_s:
                        return self.spin_dir * self.spin_steer
                elif e < 0.75 * self.spin_time_s or (e < 1.3 * self.spin_time_s and not pink_ahead):
                    return self.spin_dir * self.spin_steer
            elif e < self.spin_time_s:
                return self.spin_dir * self.spin_steer
            if self.blue_final:
                self.final = True           # circle done -> from now on only pink
                self.state = 'APPROACH'
                return None
            self.state = self.spin_prev     # turns done -> back to the slalom
            self.spin_armed = False         # the same blue cone must not start the turns again
            self.spin_gone_t = None
            self.spin_seen = 0
        near = [x for c, x, y in cones
                if c == self.spin_color and 0.0 < x < self.spin_max_x and abs(y) < self.spin_max_y]
        if self.blue_final and self.passed < self.spin_min_passed:
            near = []
        if near:
            self.spin_seen += 1
            self.spin_gone_t = None
        else:
            self.spin_seen = 0
            if self.spin_gone_t is None:
                self.spin_gone_t = now
        if not self.spin_armed:
            if self.spin_gone_t is None or now - self.spin_gone_t < self.spin_rearm_s:
                return None
            self.spin_armed = True          # blue cone out of sight long enough -> ready for the next one
        if self.spin_seen >= self.spin_frames:
            self.spin_prev = self.state if self.state in ('APPROACH', 'SEARCH') else 'APPROACH'
            self.state = 'SPIN'
            self.spin_t0 = now
            self.spin_seen = 0
            self.spins += 1
            return self.spin_dir * self.spin_steer
        return None

    def pursuit(self, tx, ty):
        """Pure pursuit: steering (-1..1, positive = left) to reach point (tx, ty)."""
        ld = math.hypot(tx, ty)
        if ld < 1e-3:
            return 0.0
        alpha = math.atan2(ty, tx)
        delta = math.atan(2.0 * self.wheelbase * math.sin(alpha) / ld)
        return max(-1.0, min(1.0, delta / self.max_steer))

    def augment(self, cones, dt):
        """blue_final: add the remembered blue cone when YOLO does not see it (moved with our own motion)."""
        if not (self.blue_final and self.blue_mem_s > 0.0) or self.final or self.state in ('IDLE', 'DONE'):
            return cones
        if self.blue_mem is not None:                 # dead reckoning: move the point by our own motion
            v = self.mem_speed
            dth = v / self.wheelbase * math.tan(max(-1.0, min(1.0, self.out_steer)) * self.max_steer) * dt
            x, y = self.blue_mem[0] - v * dt, self.blue_mem[1]
            self.blue_mem = (math.cos(dth) * x + math.sin(dth) * y, -math.sin(dth) * x + math.cos(dth) * y)
            self.blue_age += dt
        # t72: YOLO called a close red cone 'blue' (0.95 m) -> wrong side. A blue cone only counts if it was first
        # seen farther than blue_min_x (the real one is seen at 2-3 m) or is close to the remembered one.
        others = [c for c in cones if c[0] != Cone.BLUE]
        good = []
        for c, x, y in cones:
            if c != Cone.BLUE or x <= 0.0:
                continue
            if x > self.blue_min_x or (self.blue_mem is not None and math.hypot(x - self.blue_mem[0], y - self.blue_mem[1]) < 0.6):
                good.append((x, y))
        if good and self.passed >= self.spin_min_passed:
            self.blue_mem, self.blue_age = min(good), 0.0
        if self.blue_mem is not None and self.blue_age < self.blue_mem_s and self.blue_mem[0] > 0.0:
            return others + [(Cone.BLUE, self.blue_mem[0], self.blue_mem[1])]
        return others

    def guard(self, cones, steer):
        """colour mode: do not turn into a cone that is right beside / just ahead of us."""
        if steer is None or not self.color_sides or self.color_guard_x <= 0.0 or self.state == 'SPIN':
            return steer
        for c, x, y in cones:
            if c in (Cone.YELLOW, Cone.RED, Cone.BLUE) and 0.0 < x < self.color_guard_x and abs(y) < 0.6 and y * steer > 0.0:
                return 0.0
        return steer

    def final_step(self, cones, dt=0.09):
        """blue_final after the circle: drive to the pink cone and stop, ignore every other colour."""
        self.final_t += dt
        pink = [(x, y) for c, x, y in cones if c == Cone.PINK and x > 0.0]
        if pink:
            px, py = min(pink)
            if px < self.stop_dist:
                self.state = 'DONE'
                return None
            if px < self.pink_lost_stop:
                self.final_close = 3
            return self.pursuit(px, py)
        if self.final_close > 0:            # pink was close and is now below the camera view -> there
            self.final_close -= 1
            if self.final_close == 0:
                self.state = 'DONE'
                return None
        if self.final_t > self.final_max_s:
            self.state = 'DONE'
            return None
        return 0.0                          # pink not seen (yet) -> straight on

    def update(self, cones):
        """cones: list of (color, x, y). Returns steering -1..1 (positive = left) or None = stop."""
        if self.state in ('IDLE', 'DONE'):
            return None
        if self.final:
            return self.final_step(cones)
        self.since_pass += 1
        can_pass = (self.last_x is not None and self.last_x < self.pass_max_x
                    and self.since_pass >= self.pass_cooldown)

        # slalom cones: (x, y, colour). Normal slalom: only yellow. Color mode: yellow + red.
        red_is_pink = self.color_sides and 0 < self.n_cones <= self.passed
        slalom_cols = (Cone.YELLOW, Cone.RED) if self.color_sides and not red_is_pink else (Cone.YELLOW,)
        if self.color_sides and self.blue_final and self.passed >= self.spin_min_passed:
            slalom_cols = slalom_cols + (Cone.BLUE,)   # blue = pass on the right (side -1), then circle
        pink_cols = (Cone.PINK, Cone.RED) if red_is_pink else (Cone.PINK,)
        yellow = sorted([(x, y, c) for c, x, y in cones if c in slalom_cols and x > 0.0])
        pink = [(x, y) for c, x, y in cones if c in pink_cols and x > 0.0] if self.passed >= self.pink_after else []
        self.pink_recent = 30 if pink else max(0, self.pink_recent - 1)
        ahead = [(x, y) for x, y in pink if abs(y) < self.pink_max_y]
        if ahead and min(ahead)[0] < self.pink_lost_stop:
            self.pink_close = 3             # pink is close ahead
        elif not pink and self.pink_close > 0:
            self.pink_close -= 1
            if self.pink_close == 0 and self.end_phase:   # close pink vanished (below the camera view) -> we are there
                self.state = 'DONE'
                return None
        if self.color_sides and self.color_pass_x > 0.0:   # color mode: cone almost beside us = passed -> turn to the next one now
            yellow = [t for t in yellow if t[0] > self.color_pass_x]
        if not self.color_sides and self.early_pass_x > 0.0:
            # 05.12.: the cone beside us no longer is the target -> the next one takes over earlier
            yellow = [t for t in yellow if t[0] > self.early_pass_x]
        if self.since_pass < self.ignore_frames:   # just passed -> do not chase the passed cone again
            yellow = [t for t in yellow if t[0] > self.pass_max_x]

        # pink cone close and no yellow cone in front of it -> stop
        if ahead:
            px, py = min(ahead)
            if px < self.stop_dist and (not yellow or yellow[0][0] > px):
                self.state = 'DONE'
                return None

        if yellow:
            x, y, col = yellow[0]
            early = (not self.color_sides and self.early_pass_x > 0.0 and self.last_x is not None
                     and self.last_x < self.early_pass_x + 0.25)
            if not early and self.last_x is not None and x > self.last_x + self.new_cone_jump and self.missing < self.hold_frames:
                # near cone vanished, only a far one is seen -> could be flicker, confirm over a few updates
                self.missing += 1
                return self.last_steer
            if can_pass and x > self.last_x + self.new_cone_jump:
                self.side = -self.side      # old cone passed -> other side for the next one
                self.passed += 1
                self.since_pass = 0
            if self.color_sides and (x >= self.color_lock_x or self.color_for != self.passed):
                # first sight of the next cone decides the side, even if it is already close;
                # later only while it is still farther than color_lock_x (no colour flicker close to it)
                self.side = 1 if col == Cone.YELLOW else -1   # yellow -> left, red -> right
                if col == Cone.BLUE and self.blue_final:
                    self.side = -self.spin_dir   # circle right -> pass blue on its left (blue on our right)
                self.color_for = self.passed
            self.last_x = x
            self.last_y = y
            self.lost_dir = 0
            self.state = 'APPROACH'
            self.missing = 0
            self.last_steer = max(-1.0, min(1.0, self.steer_gain * self.pursuit(max(x, self.min_lookahead), y + self.side * self.offset)))
            return self.last_steer

        # yellow cone dropped out for a moment (detection flicker) -> keep the last steering
        # far cone flickers out more often -> wait longer (pink_hold) before searching
        hold = self.hold_frames if (self.last_x is None or self.last_x < self.pass_max_x) else self.pink_hold
        if self.color_sides and self.color_pass_x > 0.0 and self.last_x is not None and self.last_x < self.color_pass_x + 0.2:
            hold = 0                        # color mode: the cone was passed on purpose -> do not keep the old steering
        if self.last_x is not None and self.missing < hold:
            self.missing += 1
            return self.last_steer

        if pink:                            # last yellow passed -> drive to the pink cone
            if self.last_x is not None and self.last_x < self.pass_max_x:
                # the last yellow cone just left the view -> count it and first drive straight past it
                self.side = -self.side
                self.passed += 1
                self.since_pass = 0
                self.last_x = None
                self.clear = self.clear_frames
                self.end_phase = True
            if self.last_x is not None and self.missing < self.pink_hold:
                # yellow cone still ahead but flickering -> keep going for it, do not turn to pink yet
                self.missing += 1
                return self.last_steer
            if self.clear > 0:
                self.clear -= 1
                self.state = 'APPROACH'
                return 0.0
            px, py = min(pink)
            self.state = 'APPROACH'
            return self.pursuit(px, py)

        # nothing to follow -> SEARCH
        if self.state == 'APPROACH' and self.last_x is not None:
            if can_pass:                    # the cone we followed has left the view = passed
                self.side = -self.side
                self.passed += 1
                self.since_pass = 0
                self.lost_dir = 0
                if self.pink_recent > 0 or self.clear_always:   # passed cone is still beside us -> first drive straight past it
                    self.clear = self.clear_frames
                    self.end_phase = True
            else:                           # lost it before passing -> turn back towards it
                self.lost_dir = 1 if self.last_y > 0 else -1
            self.last_x = None
        self.state = 'SEARCH'
        reds = [x for c, x, y in cones if c == Cone.RED and 0 < x < self.wall_dist]
        blues = [x for c, x, y in cones if c == Cone.BLUE and 0 < x < self.wall_dist]
        if reds and not blues:
            return -self.search_steer       # left wall close -> right
        if blues and not reds:
            return self.search_steer        # right wall close -> left
        if self.clear > 0:                  # just passed a cone that is still beside us -> straight, do not cut into it
            self.clear -= 1
            return 0.0
        if self.lost_dir:                   # cone left the view before we passed it -> look for it again
            return self.lost_dir * self.search_steer
        # we are on the -side of the line now -> steer back towards it
        if self.side_check and self.blocked.get(self.side) and self.side_wait < self.side_max_frames:
            self.side_wait += 1             # passed cone still beside us on that side -> straight first
            return 0.0
        self.side_wait = 0
        if self.color_sides and self.color_search_steer > 0.0:
            return self.side * self.color_search_steer
        return self.side * self.search_steer


class TrackBrain(SlalomBrain):
    """Slalom with memory: every cone is kept in a small map (car frame) and moved
    with the car's own motion (dead reckoning from speed + steering). So a cone that
    left the camera view is still known -> the car keeps a smooth line around it and
    already steers to the next cone instead of searching blind with full lock."""

    def __init__(self, dr_speed=0.4, switch_x=0.35, gate=0.45, max_age=40,
                 fov_deg=25.0, unseen_drop=12, spacing=2.0, max_steer_cmd=0.8, lookahead=0.9, beside=0.3, min_pass_travel=1.0, virtual_max=3.0, near_range=2.2, **kw):
        self.dr_speed = dr_speed      # m/s real speed at the normal throttle (bag 23.11: ~0.4)
        self.switch_x = switch_x      # m, cone this close ahead (beside the car) = passed -> next cone
        self.gate = gate              # m, max distance to match a detection with a known cone
        self.max_age = max_age        # updates a cone is kept without seeing it
        self.fov_deg = fov_deg        # deg, half camera view (cones beyond it are not expected to be seen)
        self.unseen_drop = unseen_drop  # updates in view but not seen -> was a false detection, drop
        self.max_steer_cmd = max_steer_cmd
        self.near_range = near_range    # m, detections closer than this have a reliable distance
        self.virtual_max = virtual_max  # m, guess the next cone only this far after a pass (dead reckoning drifts)
        self.spacing = spacing        # m, cone spacing (used to guess the next cone when it is not seen yet)
        self.lookahead = lookahead    # m, pure pursuit distance along the planned path (bigger = smoother)
        self.min_pass_travel = min_pass_travel  # m driven before the next cone can count as passed
        self.beside = beside          # m, straight piece of path beside each cone (before and after it)
        super().__init__(**kw)

    def reset(self):
        super().reset()
        self.tracks = []              # dicts: color, x, y, age, hits, miss
        self.target = None
        self.last_u = 0.0
        self.pink_seen = False
        self.travel = 99.0            # m driven since the last pass
        self.tracks.append({'color': -1, 'x': 0.0, 'y': 0.0, 'age': 0, 'hits': 99, 'miss': 0, 'seen': True, 'near': 99})  # start point (car is aimed along the line)

    def move(self, dt):
        """Shift all known cones by the car's motion during dt (car frame: x forward, y left)."""
        if self.state in ('IDLE', 'DONE') or dt <= 0.0:
            return
        ds = self.dr_speed * dt
        self.travel += ds
        dyaw = ds / self.wheelbase * math.tan(self.last_u * self.max_steer)
        dx, dy = ds * math.cos(dyaw / 2), ds * math.sin(dyaw / 2)
        c, s = math.cos(-dyaw), math.sin(-dyaw)
        for t in self.tracks:
            px, py = t['x'] - dx, t['y'] - dy
            t['x'], t['y'] = c * px - s * py, s * px + c * py

    def associate(self, cones):
        for t in self.tracks:
            t['age'] += 1
            t['seen'] = False
        for color, x, y in cones:
            if color not in (Cone.YELLOW, Cone.PINK) or x <= 0.0:
                continue
            best, bd = None, self.gate
            for t in self.tracks:
                if t['color'] == color and not t['seen']:
                    dd = math.hypot(t['x'] - x, t['y'] - y)
                    if dd < bd:
                        best, bd = t, dd
            if best is None:
                self.tracks.append({'color': color, 'x': x, 'y': y, 'age': 0, 'hits': 1, 'miss': 0, 'seen': True,
                                    'near': 1 if math.hypot(x, y) < self.near_range else 0})
            else:
                dd = math.hypot(x, y)
                w = 0.7 if dd < 1.5 else (0.4 if dd < self.near_range else 0.15)   # far = inaccurate distance
                if dd < self.near_range:
                    best['near'] = best.get('near', 0) + 1
                best['x'] += w * (x - best['x'])
                best['y'] += w * (y - best['y'])
                best['age'] = 0
                best['hits'] += 1
                best['miss'] = 0
                best['seen'] = True
        keep = []
        for t in self.tracks:
            in_view = 0.4 < t['x'] < 1.8 and abs(math.degrees(math.atan2(t['y'], t['x']))) < self.fov_deg
            if not t['seen'] and in_view:
                t['miss'] += 1
            if t['color'] == -1:
                if t['x'] > -2.5:
                    keep.append(t)
                continue
            if t['x'] < -2.5 or (t['age'] > self.max_age and t['x'] > 0.0) or t['miss'] > self.unseen_drop:
                if t is self.target:
                    self.target = None
                continue
            keep.append(t)
        # merge duplicates (one cone seen as two)
        merged = []
        for t in sorted(keep, key=lambda q: -q['hits']):
            if any(m['color'] == t['color'] and math.hypot(m['x'] - t['x'], m['y'] - t['y']) < 0.35 for m in merged):
                if t is self.target:
                    self.target = None
                continue
            merged.append(t)
        self.tracks = merged

    def update(self, cones, dt=0.09):
        if self.state in ('IDLE', 'DONE'):
            return None
        self.move(dt)
        self.associate(cones)

        yellow = sorted([t for t in self.tracks if t['color'] == Cone.YELLOW and t['hits'] >= 2],
                        key=lambda t: t['x'])
        pink = sorted([t for t in self.tracks if t['color'] == Cone.PINK and t['hits'] >= 2],
                      key=lambda t: t['x'])
        pink_seen_now = [(x, y) for c, x, y in cones if c == Cone.PINK and x > 0.0]
        if pink_seen_now:
            self.pink_seen = True

        # current target passed? (it is now beside the car)
        if self.target is not None and self.target['x'] < self.switch_x:
            if self.travel >= self.min_pass_travel:
                self.side = -self.side
                self.passed += 1
                self.since_pass = 0
                self.travel = 0.0
            for t in self.tracks:              # forget duplicates of the passed cone
                if t is not self.target and t['color'] == Cone.YELLOW and \
                        math.hypot(t['x'] - self.target['x'], t['y'] - self.target['y']) < 0.6:
                    t['x'] = min(t['x'], self.target['x'])
            self.target = None
        ahead_all = [t for t in yellow if t['x'] >= self.switch_x]
        ahead = [t for t in ahead_all if t.get('near', 0) >= 2]      # seen close enough to trust
        origin = [t for t in self.tracks if t['color'] == -1]
        behind = [t for t in yellow if t['x'] < self.switch_x]
        no_pink_ahead = not any(p['x'] > 0.3 for p in pink)
        guess_ok = bool(behind) and no_pink_ahead and self.travel < self.virtual_max and \
            (len(behind) >= 2 or bool(origin))
        if not ahead and ahead_all and not guess_ok:
            ahead = ahead_all                                          # only far cones known and no better guess
        yellow = [t for t in yellow if t['x'] < self.switch_x or t in ahead]   # path only through trusted cones
        if ahead:
            self.target = ahead[0]
        else:
            self.target = None
            # no trusted cone ahead -> guess it from the cones already passed (same line, same spacing)
            if guess_ok:
                a, b = (behind[-2] if len(behind) >= 2 else origin[0]), behind[-1]
                n = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
                if 1.0 < n < 3.5:
                    gx = b['x'] + self.spacing * (b['x'] - a['x']) / n
                    gy = b['y'] + self.spacing * (b['y'] - a['y']) / n
                    if gx < self.switch_x and self.travel >= self.min_pass_travel:
                        # we drove past the guessed cone without ever seeing it -> count it, remember it
                        self.side = -self.side
                        self.passed += 1
                        self.since_pass = 0
                        self.travel = 0.0
                        self.tracks.append({'color': Cone.YELLOW, 'x': gx, 'y': gy, 'age': 0, 'hits': 2,
                                            'miss': 0, 'seen': True, 'near': 2})
                    elif gx >= self.switch_x:
                        yellow = yellow + [{'color': Cone.YELLOW, 'x': gx, 'y': gy, 'virtual': True}]
                        self.virtual = yellow[-1]

        # stop: pink close and no yellow cone in front of it
        if pink:
            p = pink[0]
            no_yellow_before = (self.target is None or self.target['x'] > p['x'])
            if p['x'] < self.stop_dist and no_yellow_before and self.passed > 0 and p.get('near', 0) >= 2:
                self.state = 'DONE'
                return None

        virtual = getattr(self, 'virtual', None)
        self.virtual = None
        if self.target is not None or virtual is not None:
            tx, ty = self.path_point(yellow, pink)
            u = self.steer_gain * self.pursuit(tx, ty)
            self.state = 'APPROACH'
        elif pink:
            p = pink[0]
            u = self.pursuit(max(p['x'], 0.3), p['y'])
            self.state = 'APPROACH'
        else:
            self.state = 'SEARCH'
            u = self.side * self.search_steer
            if self.side_check and self.blocked.get(self.side) and self.side_wait < self.side_max_frames:
                self.side_wait += 1
                u = 0.0
            else:
                self.side_wait = 0
        u = max(-self.max_steer_cmd, min(self.max_steer_cmd, u))
        self.last_u = u
        self.last_steer = u
        return u

    def path_point(self, yellow, pink):
        """Plan a path through the points beside the next cones (alternating sides),
        with a short straight piece beside each cone, and return the point on it
        `lookahead` metres away from the car (pure pursuit on a path)."""
        cones = [t for t in yellow if t['x'] >= self.switch_x][:2]
        behind = [t for t in yellow if t['x'] < self.switch_x]
        line = cones + (pink[:1] if len(cones) < 2 else [])
        if not line:
            return self.lookahead, 0.0
        # direction of the cone line
        if len(line) >= 2:
            ax, ay, bx, by = line[0]['x'], line[0]['y'], line[1]['x'], line[1]['y']
        elif behind:
            ax, ay, bx, by = behind[-1]['x'], behind[-1]['y'], line[0]['x'], line[0]['y']
        else:
            ax, ay, bx, by = 0.0, 0.0, line[0]['x'], line[0]['y']
        n = math.hypot(bx - ax, by - ay) or 1.0
        dx, dy = (bx - ax) / n, (by - ay) / n
        nx, ny = -dy, dx                       # left normal of the line
        pts = [(0.0, 0.0)]
        if behind and behind[-1]['x'] > -self.beside and not behind[-1].get('virtual'):
            q = behind[-1]                     # cone we just passed: first finish the straight piece beside it
            ps = -self.side
            ex, ey = q['x'] + ps * self.offset * nx + self.beside * dx, q['y'] + ps * self.offset * ny + self.beside * dy
            if ex > 0.05:
                pts.append((ex, ey))
        side = self.side
        for t in cones:
            px, py = t['x'] + side * self.offset * nx, t['y'] + side * self.offset * ny
            pts += [(px - self.beside * dx, py - self.beside * dy), (px + self.beside * dx, py + self.beside * dy)]
            side = -side
        if len(cones) < 2:
            if pink and (not cones or pink[0]['x'] > cones[-1]['x']):
                pts.append((pink[0]['x'], pink[0]['y']))
            else:
                lx, ly = pts[-1]
                pts.append((lx + 2.0 * dx, ly + 2.0 * dy))
        # walk along the path from the car
        ld = self.lookahead
        for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
            if math.hypot(x2, y2) >= ld:
                # intersection of segment with circle radius ld (take the far solution)
                fx, fy = x2 - x1, y2 - y1
                a = fx * fx + fy * fy
                b = 2 * (x1 * fx + y1 * fy)
                c = x1 * x1 + y1 * y1 - ld * ld
                disc = max(0.0, b * b - 4 * a * c)
                tt = (-b + math.sqrt(disc)) / (2 * a) if a > 1e-9 else 1.0
                tt = max(0.0, min(1.0, tt))
                return x1 + tt * fx, y1 + tt * fy
        return pts[-1]


class Driver(Node):
    def __init__(self):
        super().__init__('driver')
        p = self.declare_parameter
        cones_topic = p('cones_topic', '/cones/opencv').value
        cmd_topic = p('cmd_topic', '/cmd_vel').value
        self.throttle = p('throttle', 0.3).value
        self.search_throttle = p('search_throttle', 0.3).value
        self.steering_sign = p('steering_sign', -1.0).value     # real car: positive = right
        self.steering_trim = p('steering_trim', 0.0).value      # real car pulls right -> about -0.05
        self.watchdog_s = p('watchdog_s', 0.5).value
        self.btn_start = p('button_start', 3).value             # triangle
        self.btn_stop = p('button_stop', 1).value               # circle
        self.btn_manual = p('button_manual', 9).value           # L1 = human takes over
        autostart = p('autostart', False).value                 # True for the simulator
        kw = dict(
            wheelbase=p('wheelbase', 0.33).value,
            turning_radius=p('turning_radius', 0.63).value,
            offset=p('offset', 0.55).value,
            first_side_left=p('first_side_left', True).value,
            stop_dist=p('stop_dist', 0.7).value,
            new_cone_jump=p('new_cone_jump', 0.8).value,
            search_steer=p('search_steer', 0.4).value,
            wall_dist=p('wall_dist', 1.0).value,
            pass_max_x=p('pass_max_x', 1.0).value,
            pass_cooldown=p('pass_cooldown', 8).value,
            hold_frames=p('hold_frames', 4).value,
            ignore_frames=p('ignore_frames', 12).value,
            clear_frames=p('clear_frames', 25).value,
            pink_hold=p('pink_hold', 15).value,
            pink_lost_stop=p('pink_lost_stop', 1.0).value,
            steer_gain=p('steer_gain', 1.0).value,
            min_lookahead=p('min_lookahead', 0.0).value,
            clear_always=p('clear_always', False).value,
            side_check=p('side_check', False).value,
            side_max_frames=p('side_max_frames', 25).value,
            pink_after=p('pink_after', 0).value,
            pink_max_y=p('pink_max_y', 9.0).value,
            spin_enable=p('spin_enable', False).value,
            spin_color=p('spin_color', Cone.BLUE).value,
            spin_max_x=p('spin_max_x', 1.0).value,
            spin_max_y=p('spin_max_y', 1.0).value,
            spin_frames=p('spin_frames', 3).value,
            spin_time_s=p('spin_time_s', 20.0).value,
            spin_steer=p('spin_steer', 1.0).value,
            spin_dir=p('spin_dir', 'left').value,
            spin_rearm_s=p('spin_rearm_s', 3.0).value,
            blue_mem_s=p('blue_mem_s', 0.0).value,
            mem_speed=p('mem_speed', 0.4).value,
            color_guard_x=p('color_guard_x', 0.0).value,
            spin_pink_count=p('spin_pink_count', 0).value,
            spin_max_s=p('spin_max_s', 15.0).value,
            blue_min_x=p('blue_min_x', 1.4).value,
            early_pass_x=p('early_pass_x', 0.0).value,
            blue_final=p('blue_final', False).value,
            spin_delay_s=p('spin_delay_s', 0.0).value,
            spin_min_passed=p('spin_min_passed', 0).value,
            final_max_s=p('final_max_s', 8.0).value,
            side_rule=p('side_rule', 'alternate').value,
            color_lock_x=p('color_lock_x', 0.9).value,
            n_cones=p('n_cones', 0).value,
            color_pass_x=p('color_pass_x', 0.0).value,
            color_search_steer=p('color_search_steer', 0.0).value)
        # wall guard (04.12.): LiDAR sees something close ahead-left -> steer at least wall_guard to the right (and mirrored)
        self.wall_guard = p('wall_guard', 0.0).value          # 0 = off
        self.wall_front = p('wall_box_front', 0.6).value      # m ahead of the LiDAR
        self.wall_back = p('wall_box_back', 0.0).value        # m behind the LiDAR
        self.wall_out = p('wall_box_out', 0.45).value          # m sideways (cones are passed at 0.5 -> normally not inside)
        self.far_side_y = p('far_side_y', 0.0).value          # color mode: camera-only cones farther sideways are ignored (0 = off)
        self.wall_min_len = p('wall_min_len', 0.35).value    # m, points in the box must be this long along x = wall, not a cone
        self.wall = 0                                         # +1 = wall left, -1 = wall right, 0 = free
        self.last_wall = 0
        self.spin_throttle = p('spin_throttle', 0.3).value
        self.mode = p('mode', 'classic').value          # 'classic' = old logic, 'track' = cone map + path
        if self.mode == 'track':
            self.brain = TrackBrain(dr_speed=p('dr_speed', 0.4).value, switch_x=p('switch_x', 0.35).value,
                                    lookahead=p('lookahead', 0.8).value, beside=p('beside', 0.0).value,
                                    min_pass_travel=p('min_pass_travel', 1.0).value, virtual_max=p('virtual_max', 1.5).value,
                                    max_steer_cmd=p('max_steer_cmd', 0.8).value, **kw)
        else:
            self.brain = SlalomBrain(**kw)
        self.last_cones_t = None
        self.lidar_yaw = math.radians(p('lidar_yaw_deg', 5.0).value)   # same as fusion yaw_offset_deg
        self.box_back = p('side_box_back', 0.3).value     # m behind the LiDAR
        self.box_front = p('side_box_front', 0.4).value   # m ahead of the LiDAR
        self.box_in = p('side_box_in', 0.12).value        # m, inner edge (ignore own car)
        self.box_out = p('side_box_out', 0.6).value       # m, outer edge sideways
        self.side_min_pts = p('side_min_points', 3).value
        self.last_blocked = None
        self.create_subscription(LaserScan, p('scan_topic', '/scan').value, self.on_scan, qos_profile_sensor_data)

        self.pub = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(ConeArray, cones_topic, self.on_cones, 10)
        self.create_subscription(Joy, '/joy', self.on_joy, 10)
        self.create_timer(0.1, self.check_watchdog)
        self.last_msg_time = None
        self.zeros_to_send = 0
        self.last_state = None
        if autostart:
            self.brain.start()
        self.get_logger().info(f'Driver ready on {cones_topic} -> {cmd_topic}. '
                               f'{"Driving." if autostart else "Press triangle to start."}')

    # ---------- inputs ----------
    def on_joy(self, msg):
        def pressed(i):
            return 0 <= i < len(msg.buttons) and msg.buttons[i] == 1
        if pressed(self.btn_manual) or pressed(self.btn_stop):
            if self.brain.state not in ('IDLE', 'DONE'):
                self.get_logger().warn('STOP by controller')
                self.brain.stop()
                self.send(0.0, 0.0)         # stop NOW, even if no cone message comes anymore
                self.zeros_to_send = 5
        elif pressed(self.btn_start) and self.brain.state in ('IDLE', 'DONE'):
            self.get_logger().info('START by controller')
            self.brain.start()

    def on_scan(self, scan):
        left = right = 0
        for i, r in enumerate(scan.ranges):
            if not (scan.range_min < r < scan.range_max) or math.isinf(r) or math.isnan(r):
                continue
            a = scan.angle_min + i * scan.angle_increment - self.lidar_yaw
            x, y = r * math.cos(a), r * math.sin(a)
            if -self.box_back < x < self.box_front:
                if self.box_in < y < self.box_out:
                    left += 1
                elif -self.box_out < y < -self.box_in:
                    right += 1
        self.brain.blocked = {1: left >= self.side_min_pts, -1: right >= self.side_min_pts}
        if self.wall_guard > 0.0:
            wl, wr = [], []
            for i, r in enumerate(scan.ranges):
                if not (scan.range_min < r < scan.range_max) or math.isinf(r) or math.isnan(r):
                    continue
                a = scan.angle_min + i * scan.angle_increment - self.lidar_yaw
                x, y = r * math.cos(a), r * math.sin(a)
                if -self.wall_back < x < self.wall_front:
                    if self.box_in < y < self.wall_out:
                        wl.append(x)
                    elif -self.wall_out < y < -self.box_in:
                        wr.append(x)
            wl = len(wl) >= self.side_min_pts and max(wl) - min(wl) > self.wall_min_len
            wr = len(wr) >= self.side_min_pts and max(wr) - min(wr) > self.wall_min_len
            self.wall = 1 if wl and not wr else (-1 if wr and not wl else 0)
        b = (self.brain.blocked[1], self.brain.blocked[-1])
        if b != self.last_blocked:
            self.get_logger().info(f'LiDAR side: left {"BLOCKED" if b[0] else "free"} | right {"BLOCKED" if b[1] else "free"}')
            self.last_blocked = b

    def on_cones(self, msg):
        self.last_msg_time = self.get_clock().now()
        cones = [(c.color, c.x, c.y) for c in msg.cones
                 if not (self.far_side_y > 0.0 and self.brain.color_sides and c.confidence < 0.9 and abs(c.y) > self.far_side_y)]
        now = self.last_msg_time.nanoseconds * 1e-9
        dt = 0.09 if self.last_cones_t is None else min(0.5, max(0.0, now - self.last_cones_t))
        self.last_cones_t = now
        try:
            cones = self.brain.augment(cones, dt)
            steer = self.brain.spin_step(cones, now)
            if steer is None:
                steer = self.brain.update(cones, dt) if self.mode == 'track' else self.brain.update(cones)
                steer = self.brain.guard(cones, steer)
            self.brain.out_steer = steer if steer is not None else 0.0
        except Exception as e:                       # never keep driving with a broken brain
            self.get_logger().error(f'BRAIN ERROR {e!r} -> stop')
            self.brain.stop()
            steer = None
        self.log_state()
        if steer is None:
            if self.zeros_to_send:
                self.send(0.0, 0.0)
                self.zeros_to_send -= 1
            return
        self.zeros_to_send = 5              # if we stop later, send a few zeros
        if self.wall_guard > 0.0 and self.brain.state in ('APPROACH', 'SEARCH') and self.wall:
            steer = min(steer, -self.wall_guard) if self.wall > 0 else max(steer, self.wall_guard)
        if self.wall != self.last_wall and self.wall_guard > 0.0:
            self.get_logger().info(f'WALL GUARD: {["free", "wall LEFT -> right", "wall RIGHT -> left"][self.wall]}')
            self.last_wall = self.wall
        speed = {'SEARCH': self.search_throttle, 'SPIN': self.spin_throttle}.get(self.brain.state, self.throttle)
        self.send(speed, steer)

    def check_watchdog(self):
        if self.brain.state in ('IDLE', 'DONE'):
            return
        now = self.get_clock().now()
        if self.last_msg_time is None or (now - self.last_msg_time).nanoseconds * 1e-9 > self.watchdog_s:
            self.get_logger().warn('WATCHDOG: no cone data -> stop', throttle_duration_sec=1.0)
            self.send(0.0, 0.0)

    # ---------- output ----------
    def send(self, speed, steer_left_positive):
        cmd = Twist()
        cmd.linear.x = float(speed)
        steer = self.steering_sign * steer_left_positive + (self.steering_trim if speed else 0.0)
        cmd.angular.z = float(max(-1.0, min(1.0, steer)))
        self.pub.publish(cmd)

    def log_state(self):
        b = self.brain
        key = (b.state, b.passed, b.side)
        if key != self.last_state:
            side = 'left' if b.side > 0 else 'right'
            extra = f' | spin {b.spins} for {b.spin_time_s:.1f} s' if b.state == 'SPIN' else ''
            rule = ' | colour rule' if b.color_sides else ''
            self.get_logger().info(f'State {b.state} | passed {b.passed} | next side {side} | mode {self.mode}{rule}{extra}')
            self.last_state = key


def main():
    # Ctrl+C only raises a flag, checked by the loop below. Not the defaults, because:
    #  - rclpy's own handler shuts ROS down *before* our cleanup, so the final zero
    #    could not be published ("publisher's context is invalid");
    #  - a KeyboardInterrupt landing inside rclpy's message handling can turn into
    #    a RuntimeError ("Unable to convert call argument") and crash the node.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_requested = threading.Event()
    signal.signal(signal.SIGINT, lambda signum, frame: stop_requested.set())
    node = Driver()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while rclpy.ok() and not stop_requested.is_set():
            executor.spin_once(timeout_sec=0.1)
    finally:
        # The car keeps executing the last command -> always leave a zero behind,
        # also when the node stops because of an unexpected error.
        node.send(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""
Comprehensive motor test suite - DUAL UART, ALL TESTS SIMULTANEOUS
Both TILT and PAN motors move at the same time in every test.
"""
import time
import sys
import threading
from driver import MksServoBus
from pantilt import PanTiltAxis, MSTEP

# Dual UART configuration
COM_PORT_TILT = "COM9"
COM_PORT_PAN = "COM5"
BAUD_RATE = 115200
TILT_RATIO = 4.0
PAN_RATIO = 5.0

ANGLE_TOL = 0.3    # acceptable position error per verify (degrees)
CUMUL_TOL = 1.0    # acceptable cumulative error

class TestRunner:
    def __init__(self, tilt_bus, pan_bus, tilt, pan):
        self.tilt_bus = tilt_bus
        self.pan_bus = pan_bus
        self.tilt = tilt
        self.pan = pan
        self.axes = [tilt, pan]
        self.errors = []
        self._current_test = ""

    def log_error(self, msg):
        self.errors.append((self._current_test, msg))
        print(f"  !! {msg}")

    def validate_positions(self, label=""):
        """Read encoder for both axes, check against tracked position."""
        for axis in self.axes:
            old_to = axis.bus._ser.timeout
            axis.bus._ser.timeout = 10.0
            try:
                live = axis.get_live_angle()
                tracked = axis.current_angle
                diff = abs(live - tracked)
                if diff > ANGLE_TOL:
                    msg = f"[{label}] {axis.name}: tracked={tracked:.1f}° encoder={live:.1f}° drift={diff:.1f}°"
                    self.log_error(msg)
                    axis.sync_from_encoder()
                    print(f"     -> re-synced to {axis.current_angle:.1f}°")
            except Exception as e:
                self.log_error(f"[{label}] {axis.name}: encoder read failed: {e}")
            finally:
                axis.bus._ser.timeout = old_to

    def move_both_simultaneous(self, angle_tilt, angle_pan):
        """Move both axes at the same time using threading."""
        def _move_axis(axis, angle):
            axis.move_to(angle, quiet=True)

        t1 = threading.Thread(target=_move_axis, args=(self.tilt, angle_tilt))
        t2 = threading.Thread(target=_move_axis, args=(self.pan, angle_pan))
        t1.start()
        t2.start()
        t1.join()
        t2.join()

    def verify(self, axis, expected, label=""):
        """Read encoder, compare to expected."""
        old_to = axis.bus._ser.timeout
        axis.bus._ser.timeout = 10.0
        try:
            axis.sync_from_encoder()
            true = axis.current_angle
            err = abs(true - expected)
            ok = err < ANGLE_TOL
            tag = "OK" if ok else "FAIL"
            print(f"    {axis.name} {tag} exp={expected:>7.1f}° got={true:>7.1f}° err={err:.2f}°")
            if not ok:
                self.log_error(f"{axis.name} {label}: expected={expected:.1f}° got={true:.1f}° err={err:.2f}°")
            return err, true, ok
        finally:
            axis.bus._ser.timeout = old_to

    def run_test(self, test_func, name):
        """Run a test with pre/post position validation."""
        self._current_test = name
        print(f"\n{'='*60}")
        print(f"  {name}")
        print(f"{'='*60}")

        self.validate_positions(f"{name} PRE")
        pre = {ax.name: ax.current_angle for ax in self.axes}
        print(f"  positions: TILT={pre['TILT']:.1f}° PAN={pre['PAN']:.1f}°")

        errors_before = len(self.errors)
        t0 = time.time()
        test_func(self)
        elapsed = time.time() - t0
        errors_during = len(self.errors) - errors_before

        self.validate_positions(f"{name} POST")
        post = {ax.name: ax.current_angle for ax in self.axes}
        status = "PASS" if errors_during == 0 else f"FAIL ({errors_during} errors)"
        print(f"  [{status}] {name} ({elapsed:.1f}s) | TILT={post['TILT']:.1f}° PAN={post['PAN']:.1f}°")
        time.sleep(1.0)

    def print_summary(self):
        print(f"\n{'='*60}")
        print(f"  TEST SUMMARY")
        print(f"{'='*60}")
        for ax in self.axes:
            ax.sync_from_encoder()
            print(f"  {ax.name}: final={ax.current_angle:.2f}° pulses={ax.current_pulses}")
        if self.errors:
            print(f"\n  {len(self.errors)} ERRORS LOGGED:")
            for test_name, msg in self.errors:
                print(f"    [{test_name}] {msg}")
        else:
            print(f"\n  ALL TESTS PASSED — no position errors detected")
        print(f"{'='*60}")


# =====================================================================
# TEST 1: Full-range sweep (SIMULTANEOUS)
# =====================================================================
def test1(runner):
    tilt_pts = [-30, -20, -10, 0, 10, 20, 30, 40, 50, 60, 70, 80, 0]
    pan_pts  = [-90, -60, -30, 0, 30, 60, 90, 0]

    # Find max length to sync
    max_len = max(len(tilt_pts), len(pan_pts))
    tilt_pts_sync = tilt_pts + [tilt_pts[-1]] * (max_len - len(tilt_pts))
    pan_pts_sync = pan_pts + [pan_pts[-1]] * (max_len - len(pan_pts))

    print(f"\n  Full sweep SIMULTANEOUS:")
    print(f"  TILT: {tilt_pts}")
    print(f"  PAN:  {pan_pts}")

    passes_t, passes_p = 0, 0
    for i in range(max_len):
        runner.move_both_simultaneous(float(tilt_pts_sync[i]), float(pan_pts_sync[i]))
        time.sleep(0.1)

        # Verify only if in valid range
        if i < len(tilt_pts):
            _, _, ok = runner.verify(runner.tilt, float(tilt_pts[i]))
            passes_t += ok
        if i < len(pan_pts):
            _, _, ok = runner.verify(runner.pan, float(pan_pts[i]))
            passes_p += ok

    print(f"  TILT: {passes_t}/{len(tilt_pts)} passed")
    print(f"  PAN: {passes_p}/{len(pan_pts)} passed")


# =====================================================================
# TEST 2: Limit enforcement (SIMULTANEOUS)
# =====================================================================
def test2(runner):
    # Test TILT limits
    print(f"\n  TILT limits [-30°, 80°] + PAN limits [-90°, 90°]")

    # Try to exceed limits simultaneously
    print(f"    Attempt over-limit: TILT→100°, PAN→110°")
    before_t = runner.tilt.current_angle
    before_p = runner.pan.current_angle
    runner.move_both_simultaneous(100.0, 110.0)
    time.sleep(0.1)
    moved_t = abs(runner.tilt.current_angle - before_t)
    moved_p = abs(runner.pan.current_angle - before_p)
    ok_t = moved_t < 1.0
    ok_p = moved_p < 1.0
    print(f"    TILT moved {moved_t:.1f}° {'OK' if ok_t else 'FAIL'}")
    print(f"    PAN moved {moved_p:.1f}° {'OK' if ok_p else 'FAIL'}")
    if not ok_t:
        runner.log_error(f"TILT: over-limit move moved {moved_t:.1f}°")
    if not ok_p:
        runner.log_error(f"PAN: over-limit move moved {moved_p:.1f}°")

    # Try under-limit simultaneously
    print(f"    Attempt under-limit: TILT→-50°, PAN→-110°")
    before_t = runner.tilt.current_angle
    before_p = runner.pan.current_angle
    runner.move_both_simultaneous(-50.0, -110.0)
    time.sleep(0.1)
    moved_t = abs(runner.tilt.current_angle - before_t)
    moved_p = abs(runner.pan.current_angle - before_p)
    ok_t = moved_t < 1.0
    ok_p = moved_p < 1.0
    print(f"    TILT moved {moved_t:.1f}° {'OK' if ok_t else 'FAIL'}")
    print(f"    PAN moved {moved_p:.1f}° {'OK' if ok_p else 'FAIL'}")
    if not ok_t:
        runner.log_error(f"TILT: under-limit move moved {moved_t:.1f}°")
    if not ok_p:
        runner.log_error(f"PAN: under-limit move moved {moved_p:.1f}°")

    # Move to exact limits simultaneously
    print(f"    Move to limits: TILT→80°, PAN→90°")
    runner.move_both_simultaneous(80.0, 90.0)
    time.sleep(0.1)
    runner.verify(runner.tilt, 80.0, "at max limit")
    runner.verify(runner.pan, 90.0, "at max limit")

    print(f"    Move to min limits: TILT→-30°, PAN→-90°")
    runner.move_both_simultaneous(-30.0, -90.0)
    time.sleep(0.1)
    runner.verify(runner.tilt, -30.0, "at min limit")
    runner.verify(runner.pan, -90.0, "at min limit")


# =====================================================================
# TEST 3: Full-range cumulative error (multiple cycles) - SIMULTANEOUS
# =====================================================================
def test3(runner):
    cycles = 5
    print(f"\n  Full-range cumulative sweep: {cycles}× SIMULTANEOUS")
    print(f"  TILT: [-30°→80°→-30°→0°], PAN: [-90°→90°→-90°→0°]")

    errs_t, errs_p = [], []

    for cyc in range(cycles):
        print(f"\n    Cycle {cyc + 1}/{cycles}:")

        # Move to max
        print(f"      Moving to max (TILT 80°, PAN 90°)")
        runner.move_both_simultaneous(80.0, 90.0)
        et, _, _ = runner.verify(runner.tilt, 80.0)
        ep, _, _ = runner.verify(runner.pan, 90.0)

        # Move to min
        print(f"      Moving to min (TILT -30°, PAN -90°)")
        runner.move_both_simultaneous(-30.0, -90.0)
        et, _, _ = runner.verify(runner.tilt, -30.0)
        ep, _, _ = runner.verify(runner.pan, -90.0)

        # Return to zero
        print(f"      Return to zero (TILT 0°, PAN 0°)")
        runner.move_both_simultaneous(0.0, 0.0)
        et, _, _ = runner.verify(runner.tilt, 0.0)
        ep, _, _ = runner.verify(runner.pan, 0.0)
        errs_t.append(et)
        errs_p.append(ep)

    print(f"\n  Cumulative error trend:")
    print(f"  TILT @ 0°: {[f'{e:.2f}' for e in errs_t]}")
    print(f"  PAN @ 0°: {[f'{e:.2f}' for e in errs_p]}")

    if max(errs_t) >= CUMUL_TOL:
        runner.log_error(f"TILT max cumulative error {max(errs_t):.2f}° > {CUMUL_TOL}°")
    if max(errs_p) >= CUMUL_TOL:
        runner.log_error(f"PAN max cumulative error {max(errs_p):.2f}° > {CUMUL_TOL}°")


# =====================================================================
# TEST 4: Encoder read reliability (SIMULTANEOUS)
# =====================================================================
def test4(runner):
    print(f"\n  Rapid encoder reads (50 per axis, motors stationary)")
    for axis in runner.axes:
        ok_count = 0
        fail_count = 0
        vals = []
        for _ in range(50):
            try:
                _, v = axis.motor.read_encoder()
                ok_count += 1
                vals.append(v)
            except Exception:
                fail_count += 1
        if vals:
            spread = (max(vals) - min(vals)) / 65536 * 360 / axis.gear_ratio
            print(f"    {axis.name}: {ok_count}/50 OK, spread={spread:.3f}°")
            if spread > 1.0:
                runner.log_error(f"{axis.name}: encoder spread {spread:.3f}° > 1° (instability)")
        else:
            print(f"    {axis.name}: 0/50 OK — all reads failed")
        if fail_count > 0:
            runner.log_error(f"{axis.name}: {fail_count}/50 encoder reads failed")


# =====================================================================
# TEST 5: Smooth small-step rotation (SIMULTANEOUS)
# =====================================================================
def test5(runner):
    step = 1.0  # 1° steps
    tilt_range = (-20, 40)
    pan_range = (-60, 60)

    # Build angle sequences
    tilt_angles = list(range(tilt_range[0], tilt_range[1] + 1, int(step)))
    tilt_angles.extend(range(tilt_range[1] - int(step), tilt_range[0] - 1, -int(step)))
    tilt_angles.append(0.0)

    pan_angles = list(range(pan_range[0], pan_range[1] + 1, int(step)))
    pan_angles.extend(range(pan_range[1] - int(step), pan_range[0] - 1, -int(step)))
    pan_angles.append(0.0)

    # Sync to same length
    max_len = max(len(tilt_angles), len(pan_angles))
    tilt_angles_sync = tilt_angles + [0.0] * (max_len - len(tilt_angles))
    pan_angles_sync = pan_angles + [0.0] * (max_len - len(pan_angles))

    print(f"\n  Smooth {int(step)}° steps SIMULTANEOUS:")
    print(f"  TILT: {len(tilt_angles)} moves, PAN: {len(pan_angles)} moves")

    max_err_t, max_err_p = 0.0, 0.0
    verify_count = 0

    for i in range(max_len):
        runner.move_both_simultaneous(tilt_angles_sync[i], pan_angles_sync[i])

        # Verify every 10th move or last move
        if i % 10 == 0 or i == max_len - 1:
            if i < len(tilt_angles):
                e, _, _ = runner.verify(runner.tilt, tilt_angles[i])
                max_err_t = max(max_err_t, e)
            if i < len(pan_angles):
                e, _, _ = runner.verify(runner.pan, pan_angles[i])
                max_err_p = max(max_err_p, e)
            verify_count += 1

    print(f"  TILT: {len(tilt_angles)} moves, max_err={max_err_t:.3f}° ({verify_count} verified)")
    print(f"  PAN: {len(pan_angles)} moves, max_err={max_err_p:.3f}° ({verify_count} verified)")


# =====================================================================
# MAIN
# =====================================================================
def main():
    print("Motor Position Test Suite - DUAL UART (SIMULTANEOUS)")
    print(f"TILT: {COM_PORT_TILT} | PAN: {COM_PORT_PAN} | Baud: {BAUD_RATE}")
    print(f"Limits: Tilt [-30°,80°] Pan [-90°,90°]")
    print(f"Tolerance: {ANGLE_TOL}° per move, {CUMUL_TOL}° cumulative\n")

    try:
        tilt_bus = MksServoBus(port=COM_PORT_TILT, baudrate=BAUD_RATE, timeout=30.0, debug=False)
        pan_bus = MksServoBus(port=COM_PORT_PAN, baudrate=BAUD_RATE, timeout=30.0, debug=False)
    except Exception as e:
        print(f"FATAL: {e}")
        sys.exit(1)

    tilt = PanTiltAxis("TILT", tilt_bus, 0xE1, TILT_RATIO, -30.0, 80.0)
    pan = PanTiltAxis("PAN", pan_bus, 0xE2, PAN_RATIO, -90.0, 90.0)

    tilt.init_motor()
    time.sleep(0.1)
    pan.init_motor()

    runner = TestRunner(tilt_bus, pan_bus, tilt, pan)
    runner.validate_positions("INIT")
    print(f"  START: TILT={tilt.current_angle:.1f}° PAN={pan.current_angle:.1f}°")

    all_tests = [
        (test1, "TEST 1: Full-range sweep (SIMULTANEOUS)"),
        (test2, "TEST 2: Limit enforcement (SIMULTANEOUS)"),
        (test3, "TEST 3: Cumulative error (SIMULTANEOUS)"),
        (test4, "TEST 4: Encoder reliability"),
        (test5, "TEST 5: Smooth rotation (SIMULTANEOUS)"),
    ]

    try:
        for test_func, name in all_tests:
            runner.run_test(test_func, name)
        runner.print_summary()
    except KeyboardInterrupt:
        print("\nInterrupted!")
        runner.print_summary()
    finally:
        for a in [tilt, pan]:
            try:
                a.motor.stop()
            except:
                pass
        try:
            tilt_bus.close()
        except:
            pass
        try:
            pan_bus.close()
        except:
            pass
        print("Bus closed.")

if __name__ == "__main__":
    main()

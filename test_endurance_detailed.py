"""
Extended endurance test with detailed CSV logging and safety checks.
Logs every single move: command, actual position, error.
Safety: monitors TILT axis to prevent out-of-bounds.
Duration: 5 minutes continuous.
"""
import time
import sys
import threading
import csv
import math
from datetime import datetime
from driver import MksServoBus
from pantilt import PanTiltAxis, MSTEP

COM_PORT_TILT = "COM9"
COM_PORT_PAN = "COM5"
BAUD_RATE = 115200

# Safety limits (with generous margin for encoder tolerance)
TILT_MIN = -30.0 - 2.0  # -32 (encoder can read ±0.1, give buffer)
TILT_MAX = 80.0 + 2.0   # 82
PAN_MIN = -90.0 - 2.0   # -92
PAN_MAX = 90.0 + 2.0    # 92

class DetailedLogger:
    """Log all moves to CSV file."""
    def __init__(self, filename):
        self.filename = filename
        self.file = open(filename, 'w', newline='', buffering=1)
        self.writer = csv.writer(self.file)
        # Write header
        self.writer.writerow([
            'timestamp', 'test_name', 'move_num',
            'cmd_tilt', 'cmd_pan',
            'actual_tilt', 'actual_pan',
            'error_tilt', 'error_pan',
            'notes'
        ])
        print(f"[LOG] Detailed log file: {filename}\n")

    def log_move(self, test_name, move_num, cmd_tilt, cmd_pan, actual_tilt, actual_pan, notes=""):
        err_t = abs(actual_tilt - cmd_tilt)
        err_p = abs(actual_pan - cmd_pan)
        ts = datetime.now().strftime('%H:%M:%S.%f')[:-3]
        self.writer.writerow([
            ts, test_name, move_num,
            f"{cmd_tilt:.2f}", f"{cmd_pan:.2f}",
            f"{actual_tilt:.2f}", f"{actual_pan:.2f}",
            f"{err_t:.4f}", f"{err_p:.4f}",
            notes
        ])

    def close(self):
        self.file.close()

def move_both_simultaneous(tilt, pan, angle_tilt, angle_pan):
    """Move both axes at the same time using threading."""
    def _move_axis(axis, angle):
        axis.move_to(angle, quiet=True)

    t1 = threading.Thread(target=_move_axis, args=(tilt, angle_tilt))
    t2 = threading.Thread(target=_move_axis, args=(pan, angle_pan))
    t1.start()
    t2.start()
    t1.join()
    t2.join()

def check_safety(tilt, pan):
    """Check if motors are within safe bounds. Return (safe, message)"""
    if tilt.current_angle < TILT_MIN or tilt.current_angle > TILT_MAX:
        msg = f"SAFETY: TILT {tilt.current_angle:.2f} OUT OF BOUNDS [{TILT_MIN}, {TILT_MAX}]"
        return False, msg
    if pan.current_angle < PAN_MIN or pan.current_angle > PAN_MAX:
        msg = f"SAFETY: PAN {pan.current_angle:.2f} OUT OF BOUNDS [{PAN_MIN}, {PAN_MAX}]"
        return False, msg
    return True, "OK"

def main():
    print("=" * 80)
    print("  EXTENDED ENDURANCE TEST - Detailed CSV Logging + Safety")
    print("=" * 80)
    print(f"Ports: TILT={COM_PORT_TILT}, PAN={COM_PORT_PAN}")
    print(f"Safety Limits: TILT [{TILT_MIN}, {TILT_MAX}], PAN [{PAN_MIN}, {PAN_MAX}]")
    print(f"Duration: 5 minutes")
    print("Mode: SIMULTANEOUS (both motors at same time)\n")

    # Create logger
    log_filename = f"endurance_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
    logger = DetailedLogger(log_filename)

    try:
        tilt_bus = MksServoBus(port=COM_PORT_TILT, baudrate=BAUD_RATE, timeout=30.0, debug=False)
        pan_bus = MksServoBus(port=COM_PORT_PAN, baudrate=BAUD_RATE, timeout=30.0, debug=False)
    except Exception as e:
        print(f"FATAL: {e}")
        logger.close()
        sys.exit(1)

    tilt = PanTiltAxis("TILT", tilt_bus, 0xE1, 4.0, -30.0, 80.0)
    pan = PanTiltAxis("PAN", pan_bus, 0xE2, 5.0, -90.0, 90.0)

    print("[INIT] Configuring motors...")
    tilt.init_motor()
    time.sleep(0.1)
    pan.init_motor()
    print(f"[INIT] Ready\n")

    all_errors_tilt = []
    all_errors_pan = []
    test_aborted = False

    try:
        # TEST 1: Extended endurance - 5 minutes of continuous motion
        print("=" * 80)
        print("  TEST 1: Extended Endurance (5 min continuous motion)")
        print("=" * 80)
        print("  Pattern: Diagonal sweep full range repeatedly")
        print("  Logging: Every move recorded to CSV\n")

        endurance_positions = [
            (-30.0, -90.0), (0.0, -60.0), (30.0, -30.0), (80.0, 0.0),
            (60.0, 60.0), (30.0, 90.0), (0.0, 60.0), (-30.0, 30.0),
            (-20.0, 0.0), (20.0, -60.0), (60.0, -90.0), (80.0, -30.0),
            (40.0, 30.0), (10.0, 90.0), (-10.0, 0.0), (0.0, -90.0),
        ]

        endurance_start = time.time()
        endurance_duration = 5 * 60  # 5 minutes
        move_count = 0

        print(f"Started at {time.strftime('%H:%M:%S')}")
        print(f"Check safety limits every 50 moves\n")

        while time.time() - endurance_start < endurance_duration:
            for target_t, target_p in endurance_positions:
                # Check safety BEFORE move
                safe, msg = check_safety(tilt, pan)
                if not safe:
                    print(f"\n[SAFETY ABORT] {msg}")
                    logger.log_move("TEST1", move_count, target_t, target_p,
                                  tilt.current_angle, pan.current_angle,
                                  f"ABORT: {msg}")
                    test_aborted = True
                    break

                move_count += 1

                # Execute move
                move_both_simultaneous(tilt, pan, target_t, target_p)
                err_t = abs(tilt.current_angle - target_t)
                err_p = abs(pan.current_angle - target_p)
                all_errors_tilt.append(err_t)
                all_errors_pan.append(err_p)

                # Log the move
                notes = ""
                if err_t > 0.5:
                    notes += f"TILT_HIGH_ERR({err_t:.3f}) "
                if err_p > 0.5:
                    notes += f"PAN_HIGH_ERR({err_p:.3f}) "

                logger.log_move("TEST1", move_count,
                              target_t, target_p,
                              tilt.current_angle, pan.current_angle,
                              notes)

                # Print progress every 50 moves
                if move_count % 50 == 0:
                    elapsed = time.time() - endurance_start
                    print(f"  [{elapsed:6.1f}s] Move {move_count:4d}: " +
                          f"T={tilt.current_angle:7.2f}(e={err_t:.3f}), " +
                          f"P={pan.current_angle:7.2f}(e={err_p:.3f})")

                    # Check safety every 50 moves and print
                    safe, msg = check_safety(tilt, pan)
                    status = "[OK]" if safe else f"[WARN: {msg}]"
                    print(f"             Safety check: {status}")

                if time.time() - endurance_start >= endurance_duration:
                    break

            if test_aborted:
                break

        elapsed = time.time() - endurance_start
        print(f"\n[COMPLETE] Endurance test finished in {elapsed:.1f}s ({move_count} moves)")

        if not test_aborted:
            # Final safety check
            safe, msg = check_safety(tilt, pan)
            if safe:
                print(f"[SAFETY] Final check PASSED - all axes within limits")
            else:
                print(f"[SAFETY] WARNING: {msg}")

            print(f"\nError Statistics:")
            print(f"  TILT: max={max(all_errors_tilt):.3f} deg, " +
                  f"avg={sum(all_errors_tilt)/len(all_errors_tilt):.3f} deg")
            print(f"  PAN: max={max(all_errors_pan):.3f} deg, " +
                  f"avg={sum(all_errors_pan)/len(all_errors_pan):.3f} deg")

        print("\n" + "=" * 80)
        print("  TEST COMPLETE")
        print("=" * 80)
        print(f"\nCSV Log File: {log_filename}")
        print("Open in Excel/Python to plot and analyze all positions and errors\n")

    except KeyboardInterrupt:
        print("\n[USER] Test interrupted")
    except Exception as e:
        print(f"\n[ERROR] {e}")
        import traceback
        traceback.print_exc()
    finally:
        logger.close()
        try:
            tilt.motor.stop()
            pan.motor.stop()
        except:
            pass
        try:
            tilt_bus.close()
            pan_bus.close()
        except:
            pass
        print("[CLEANUP] Motors stopped and buses closed.")

if __name__ == "__main__":
    main()

"""
Comprehensive test with VARIABLE SPEED - uses raw command format:
"pan_angle:pan_speed tilt_angle:tilt_speed\n"

Tests:
- TEST 1: Extended endurance with variable speeds
- TEST 2: Speed comparison (30, 200, 500 RPM)
- TEST 3: Rapid direction changes with varied speeds
- TEST 4: High-frequency motion with dynamic speeds
- TEST 5: Smooth sweeps with continuous speed variation

All simultaneous, detailed logging, raw command format.
"""
import time
import sys
import threading
import csv
from datetime import datetime
from driver import MksServoBus
from pantilt import PanTiltAxis, MSTEP

COM_PORT_TILT = "COM9"
COM_PORT_PAN = "COM5"
BAUD_RATE = 115200

# Safety limits
TILT_MIN = -30.0 - 2.0
TILT_MAX = 80.0 + 2.0
PAN_MIN = -90.0 - 2.0
PAN_MAX = 90.0 + 2.0

class DetailedLogger:
    """Log all moves to CSV file AND console with raw command format."""
    def __init__(self, filename):
        self.filename = filename
        self.file = open(filename, 'w', newline='', buffering=1)
        self.writer = csv.writer(self.file)
        self.writer.writerow([
            'timestamp', 'test_name', 'move_num',
            'pan_angle', 'pan_speed',
            'tilt_angle', 'tilt_speed',
            'notes'
        ])
        print(f"[LOG] Detailed log file: {filename}\n")

    def log_command(self, test_name, move_num, pan_angle, pan_speed, tilt_angle, tilt_speed, notes=""):
        ts = datetime.now().strftime('%H:%M:%S.%f')[:-3]

        # Write to CSV
        self.writer.writerow([
            ts, test_name, move_num,
            f"{pan_angle:.2f}", f"{pan_speed:.1f}",
            f"{tilt_angle:.2f}", f"{tilt_speed:.1f}",
            notes
        ])

        # Print to console - raw command format
        cmd_format = f"{pan_angle:.2f}:{pan_speed:.1f} {tilt_angle:.2f}:{tilt_speed:.1f}"
        note_str = f" [{notes}]" if notes else ""

        print(f"[{ts}] {test_name:5} #{move_num:04d} | CMD: {cmd_format}{note_str}")

    def close(self):
        self.file.close()

def send_dual_command(tilt_axis, pan_axis, pan_angle, pan_speed, tilt_angle, tilt_speed):
    """Send raw command to both axes simultaneously using threading."""
    def _send_pan():
        pan_axis.send_raw_command(pan_angle, pan_speed)

    def _send_tilt():
        tilt_axis.send_raw_command(tilt_angle, tilt_speed)

    t1 = threading.Thread(target=_send_pan)
    t2 = threading.Thread(target=_send_tilt)
    t1.start()
    t2.start()
    t1.join()
    t2.join()

def check_safety(tilt, pan):
    """Check if motors are within safe bounds."""
    if tilt.current_angle < TILT_MIN or tilt.current_angle > TILT_MAX:
        return False, f"TILT {tilt.current_angle:.2f} out of bounds"
    if pan.current_angle < PAN_MIN or pan.current_angle > PAN_MAX:
        return False, f"PAN {pan.current_angle:.2f} out of bounds"
    return True, "OK"

def main():
    print("=" * 90)
    print("  VARIABLE SPEED TEST - Raw Command Format (angle:speed)")
    print("=" * 90)
    print(f"Ports: TILT={COM_PORT_TILT}, PAN={COM_PORT_PAN}")
    print(f"Command Format: pan_angle:pan_speed tilt_angle:tilt_speed")
    print(f"Safety: TILT [{TILT_MIN}, {TILT_MAX}], PAN [{PAN_MIN}, {PAN_MAX}]")
    print("All tests: SIMULTANEOUS dual-axis control")
    print("Estimated total time: 20 minutes\n")

    log_filename = f"variable_speed_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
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

    test_aborted = False
    move_count = 0

    try:
        # =====================================================================
        # TEST 1: Extended endurance with VARIABLE SPEEDS
        # =====================================================================
        print("=" * 90)
        print("  TEST 1: Extended Endurance with Variable Speeds (5 min)")
        print("=" * 90)
        print("  Speed variation: 100-400 RPM depending on distance\n")

        endurance_positions = [
            (-30.0, -90.0), (0.0, -60.0), (30.0, -30.0), (80.0, 0.0),
            (60.0, 60.0), (30.0, 90.0), (0.0, 60.0), (-30.0, 30.0),
            (-20.0, 0.0), (20.0, -60.0), (60.0, -90.0), (80.0, -30.0),
            (40.0, 30.0), (10.0, 90.0), (-10.0, 0.0), (0.0, -90.0),
        ]

        start_time = time.time()
        duration = 5 * 60
        test1_moves = 0
        current_pan = 0.0
        current_tilt = 0.0

        while time.time() - start_time < duration:
            for target_pan, target_tilt in endurance_positions:
                safe, msg = check_safety(tilt, pan)
                if not safe:
                    print(f"[SAFETY ABORT] {msg}")
                    test_aborted = True
                    break

                move_count += 1
                test1_moves += 1

                # Calculate speed based on distance (closer = faster, farther = slower)
                pan_dist = abs(target_pan - current_pan)
                tilt_dist = abs(target_tilt - current_tilt)

                pan_speed = 100 + (pan_dist * 3)  # 100-370 RPM
                tilt_speed = 100 + (tilt_dist * 2.5)  # 100-350 RPM

                pan_speed = min(pan_speed, 400)  # Cap at 400 RPM
                tilt_speed = min(tilt_speed, 400)

                send_dual_command(tilt, pan, target_pan, pan_speed, target_tilt, tilt_speed)
                logger.log_command("TEST1", test1_moves, target_pan, pan_speed, target_tilt, tilt_speed)

                current_pan = target_pan
                current_tilt = target_tilt

                if test1_moves % 50 == 0:
                    elapsed = time.time() - start_time
                    print(f"  [{elapsed:6.1f}s] Move {test1_moves:4d} completed")

                if time.time() - start_time >= duration:
                    break

            if test_aborted:
                break

        print(f"  TEST 1 Complete: {test1_moves} moves\n")
        time.sleep(1.0)

        # =====================================================================
        # TEST 2: Speed Extremes (30, 200, 500 RPM)
        # =====================================================================
        print("=" * 90)
        print("  TEST 2: Speed Extremes Comparison")
        print("=" * 90)

        speeds = [
            (30, "VERY_SLOW"),
            (200, "NORMAL"),
            (500, "VERY_FAST"),
        ]

        speed_positions = [
            (0.0, 0.0), (60.0, 45.0), (80.0, 90.0), (40.0, 60.0),
            (-20.0, 0.0), (-30.0, -90.0), (30.0, -45.0), (0.0, 0.0),
        ]

        test2_moves = 0
        for rpm, speed_name in speeds:
            print(f"\n  Speed: {rpm} RPM ({speed_name})")

            for i, (target_pan, target_tilt) in enumerate(speed_positions, 1):
                safe, msg = check_safety(tilt, pan)
                if not safe:
                    print(f"  [SAFETY] {msg}")
                    test_aborted = True
                    break

                move_count += 1
                test2_moves += 1

                send_dual_command(tilt, pan, target_pan, rpm, target_tilt, rpm)
                logger.log_command("TEST2", test2_moves, target_pan, rpm, target_tilt, rpm, speed_name)

                if i % 2 == 0:
                    print(f"    Move {i}/8 @ {rpm} RPM")

                time.sleep(0.1)

            if test_aborted:
                break

        print(f"\n  TEST 2 Complete: {test2_moves} moves\n")
        time.sleep(1.0)

        # =====================================================================
        # TEST 3: Rapid Reversals with Variable Speeds
        # =====================================================================
        print("=" * 90)
        print("  TEST 3: Rapid Direction Changes (variable speeds)")
        print("=" * 90)

        reversals = [
            (60.0, 60.0), (-20.0, -60.0), (70.0, 80.0), (-30.0, -80.0),
            (50.0, 45.0), (-25.0, -45.0), (75.0, 85.0), (-28.0, -75.0),
            (0.0, 0.0),
        ]

        test3_moves = 0
        for cycle in range(1, 4):
            print(f"\n  Cycle {cycle}/3:")

            for target_pan, target_tilt in reversals:
                safe, msg = check_safety(tilt, pan)
                if not safe:
                    test_aborted = True
                    break

                move_count += 1
                test3_moves += 1

                # Vary speed based on cycle: slow->normal->fast
                speeds_by_cycle = [100, 200, 350]
                pan_speed = speeds_by_cycle[cycle - 1]
                tilt_speed = speeds_by_cycle[cycle - 1]

                send_dual_command(tilt, pan, target_pan, pan_speed, target_tilt, tilt_speed)
                logger.log_command("TEST3", test3_moves, target_pan, pan_speed, target_tilt, tilt_speed, f"CYCLE{cycle}")

                if test3_moves % 15 == 0:
                    print(f"    Move {test3_moves:4d} @ {pan_speed} RPM")

            if test_aborted:
                break

        print(f"\n  TEST 3 Complete: {test3_moves} moves\n")
        time.sleep(1.0)

        # =====================================================================
        # TEST 4: High-Frequency with Dynamic Speeds
        # =====================================================================
        print("=" * 90)
        print("  TEST 4: High-Frequency Motion (dynamic speeds)")
        print("=" * 90)

        hf_positions = [(0.0, 0.0), (60.0, 60.0), (-30.0, -90.0), (80.0, 90.0)]
        test4_moves = 0

        for cycle in range(1, 21):
            for idx, (target_pan, target_tilt) in enumerate(hf_positions):
                safe, msg = check_safety(tilt, pan)
                if not safe:
                    test_aborted = True
                    break

                move_count += 1
                test4_moves += 1

                # Speed increases with each cycle (more urgent)
                base_speed = 150 + (cycle * 10)
                base_speed = min(base_speed, 500)

                send_dual_command(tilt, pan, target_pan, base_speed, target_tilt, base_speed)
                logger.log_command("TEST4", test4_moves, target_pan, base_speed, target_tilt, base_speed, f"CYCLE{cycle}")

            if cycle % 5 == 0:
                print(f"  Cycle {cycle}/20: Speed {base_speed} RPM")

            if test_aborted:
                break

        print(f"\n  TEST 4 Complete: {test4_moves} moves\n")
        time.sleep(1.0)

        # =====================================================================
        # TEST 5: Smooth Sweeps with Continuous Speed Variation
        # =====================================================================
        print("=" * 90)
        print("  TEST 5: Smooth Sweeps (0.5 degree steps, variable speed)")
        print("=" * 90)

        test5_moves = 0

        # TILT sweep 60->80 with variable speed
        print(f"\n  Sweep: TILT 60->80 deg (50 steps)")
        for step in range(0, 41):
            target_tilt = 60.0 + (step * 0.5)
            target_pan = 0.0

            safe, msg = check_safety(tilt, pan)
            if not safe:
                test_aborted = True
                break

            move_count += 1
            test5_moves += 1

            # Speed varies with position (slower at edges, faster in middle)
            speed_factor = 1.0 - (abs(step - 20) / 20.0 * 0.5)  # 0.5 to 1.0
            base_speed = 200
            speed = base_speed + (speed_factor * 150)  # 200-350 RPM

            send_dual_command(tilt, pan, target_pan, base_speed, target_tilt, speed)
            logger.log_command("TEST5", test5_moves, target_pan, base_speed, target_tilt, speed, "TILT_SWEEP")

            if (step + 1) % 10 == 0:
                print(f"    Step {step+1}/40: Speed {speed:.1f} RPM")

            if test_aborted:
                break

        # PAN sweep -45->45 with variable speed
        print(f"\n  Sweep: PAN -45->45 deg (60 steps)")
        for step in range(0, 61):
            target_pan = -45.0 + (step * 1.5)
            target_tilt = 0.0

            safe, msg = check_safety(tilt, pan)
            if not safe:
                test_aborted = True
                break

            move_count += 1
            test5_moves += 1

            # Speed varies with position
            speed_factor = 1.0 - (abs(step - 30) / 30.0 * 0.4)
            base_speed = 200
            speed = base_speed + (speed_factor * 200)  # 200-400 RPM

            send_dual_command(tilt, pan, target_pan, speed, target_tilt, base_speed)
            logger.log_command("TEST5", test5_moves, target_pan, speed, target_tilt, base_speed, "PAN_SWEEP")

            if (step + 1) % 15 == 0:
                print(f"    Step {step+1}/60: Speed {speed:.1f} RPM")

            if test_aborted:
                break

        print(f"\n  TEST 5 Complete: {test5_moves} moves\n")

        # =====================================================================
        # Final Summary
        # =====================================================================
        print("=" * 90)
        print("  VARIABLE SPEED TEST COMPLETE")
        print("=" * 90)
        print(f"\nTotal moves: {move_count}")
        print(f"  TEST 1 (Endurance): {test1_moves}")
        print(f"  TEST 2 (Speed extremes): {test2_moves}")
        print(f"  TEST 3 (Reversals): {test3_moves}")
        print(f"  TEST 4 (High-freq): {test4_moves}")
        print(f"  TEST 5 (Sweeps): {test5_moves}")

        print(f"\nCSV Log: {log_filename}")
        print("Raw command format: pan_angle:pan_speed tilt_angle:tilt_speed")
        print("=" * 90 + "\n")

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
        print("[CLEANUP] Complete.")

if __name__ == "__main__":
    main()

import sys
import time
from driver import MksServoBus

# ============================================================================
# CONFIGURATION - CHANGE THIS
# ============================================================================
TEST_AXIS = "TILT"  # Options: "TILT", "PAN"

COM_PORT_TILT = "COM10"
COM_PORT_PAN = "COM15"
BAUD_RATE = 115200

# Global Motor Settings
MSTEP = 16
STEPS_PER_REV = 200
PULSES_PER_MOTOR_REV = MSTEP * STEPS_PER_REV

class PanTiltAxis:
    def __init__(self, name, bus, address, gear_ratio, min_angle, max_angle):
        self.name = name
        self.bus = bus
        self.address = address
        self.gear_ratio = gear_ratio
        self.min_angle = min_angle
        self.max_angle = max_angle
        
        # Calculate how many pulses equal 1 full revolution of the output shaft
        self.pulses_per_shaft_rev = int(PULSES_PER_MOTOR_REV * gear_ratio)
        
        self.current_angle = 0.0
        self.current_pulses = 0
        
        self.motor = bus.motor(address)
        self.zero_carry = 0
        self.zero_value = 0
        self._tick_count = 0  # increments on every operation for logging

    def init_motor(self):
        print(f"[{self.name}] Configuring motor at UART address 0x{self.address:02X}...")
        self.motor.set_mode_uart()
        self.motor.set_enable(True)       # Enable motor to lock position
        self.motor.set_mstep(MSTEP)
        self.motor.zero_set_current_position() # Ensure internal motor position starts at 0
        
        # Record the hardware encoder value at this confirmed zero position
        try:
            self.zero_carry, self.zero_value = self.motor.read_encoder()
            print(f"[{self.name}] Recorded absolute zero encoder value: carry={self.zero_carry}, val={self.zero_value}")
        except Exception as e:
            print(f"[{self.name}] Warning: Could not read initial encoder value: {e}")
            self.zero_carry, self.zero_value = 0, 0

    def send_raw_command(self, angle, speed_rpm):
        """Send raw command to servo (format: angle:speed).
        Used for direct speed control with custom firmware.
        Updates tracking after sending.
        """
        # Limit check
        if not (self.min_angle <= angle <= self.max_angle):
            print(f"[{self.name}] REJECTED: {angle}° outside [{self.min_angle}°, {self.max_angle}°]")
            return

        # Send command (will be received by servo firmware)
        self.bus.send_raw_command(f"{angle:.2f}:{speed_rpm:.1f}\n")

        # Update tracking
        self.current_angle = angle
        self.current_pulses = int(round((angle / 360.0) * self.pulses_per_shaft_rev))

        # Brief settle time
        import time
        time.sleep(0.05)

    def move_to(self, target_angle, rpm=200, quiet=False, no_wait=False):
        """Move to target angle with specified RPM.

        Parameters:
            target_angle: Target angle in degrees
            rpm: Motor speed in RPM (default 200)
            quiet: If True, suppress logging
            no_wait: If True, skip settling sleep (for continuous joystick control)
        """
        # Limit check
        if not (self.min_angle <= target_angle <= self.max_angle):
            print(f"[{self.name}] REJECTED: {target_angle}° outside [{self.min_angle}°, {self.max_angle}°]")
            return

        # RPM range check
        if rpm < 1 or rpm > 500:
            print(f"[{self.name}] WARNING: RPM {rpm} outside range [1, 500], clamping")
            rpm = max(1, min(rpm, 500))

        # Read initial position once
        try:
            curr_carry, curr_value = self.motor.read_encoder()
            current_angle = self._read_encoder_angle(curr_carry, curr_value)
        except:
            current_angle = self.current_angle

        # How far do we need to go?
        remaining = target_angle - current_angle
        if abs(remaining) < 0.3:
            self.current_angle = target_angle
            self.current_pulses = int(round((target_angle / 360.0) * self.pulses_per_shaft_rev))
            return

        # Send motor command (single large command - no chunking)
        pulses_needed = int(abs(remaining) * self.pulses_per_shaft_rev / 360.0)
        direction_cw = remaining > 0

        if not quiet:
            self._read_and_log(f"move {current_angle:.1f}°→{target_angle}°  remaining={remaining:.1f}° pulses={pulses_needed} rpm={rpm}")

        try:
            # Send command to driver with specified RPM
            self.motor.run_pulses(rpm=rpm, pulses=pulses_needed, mstep=MSTEP, direction_cw=direction_cw)
            if not no_wait:
                time.sleep(0.2)  # Let motor settle after motion completes
        except Exception as e:
            print(f"[{self.name}] Move failed: {e}")
            return

        # Final position from encoder (verification only) - skip in no_wait mode for speed
        if not no_wait:
            try:
                curr_carry, curr_value = self.motor.read_encoder()
                self.current_angle = self._read_encoder_angle(curr_carry, curr_value)
                self.current_pulses = int(round((self.current_angle / 360.0) * self.pulses_per_shaft_rev))
            except:
                self.current_angle = target_angle
                self.current_pulses = int(round((target_angle / 360.0) * self.pulses_per_shaft_rev))
        else:
            # In no_wait mode, just update tracking immediately
            self.current_angle = target_angle
            self.current_pulses = int(round((target_angle / 360.0) * self.pulses_per_shaft_rev))

    def _read_encoder_angle(self, curr_carry, curr_value):
        """Compute output shaft angle from raw encoder carry+value."""
        encoder_diff = (self.zero_carry * 65536 + self.zero_value) - (curr_carry * 65536 + curr_value)
        return (encoder_diff / 65536.0 / self.gear_ratio) * 360.0

    def _rezero_encoder(self, curr_carry, curr_value):
        """Re-establish encoder zero reference using current tracked position.
        
        Called when encoder carry has drifted beyond the valid range (happens
        after many back-and-forth motor rotations). We trust current_angle
        (maintained by pulse counting which is exact) and adjust the zero
        reference so future encoder reads are correct.
        """
        # Compute what the encoder diff SHOULD be for current_angle
        expected_diff = (self.current_angle / 360.0) * self.gear_ratio * 65536.0
        new_zero_raw = int(curr_carry * 65536 + curr_value + expected_diff)
        self.zero_carry = new_zero_raw // 65536
        self.zero_value = new_zero_raw % 65536
        print(f"[{self.name}] encoder re-zeroed (carry drift, tracked={self.current_angle:.1f}°)")

    def _read_and_log(self, action=""):
        """Read encoder, log raw values + computed angle vs tracked position."""
        self._tick_count += 1
        try:
            c, v = self.motor.read_encoder()
            enc_angle = self._read_encoder_angle(c, v)
            tracked = self.current_angle
            diff = enc_angle - tracked
            print(f"[{self.name}][{self._tick_count:>5}] enc={enc_angle:>8.2f}°(c={c},v={v}) trk={tracked:>8.2f}° d={diff:>+6.2f}° | {action}")
        except Exception as e:
            print(f"[{self.name}][{self._tick_count:>5}] enc=ERR({e}) trk={self.current_angle:>8.2f}° | {action}")

    def get_live_angle(self):
        try:
            curr_carry, curr_value = self.motor.read_encoder()
            angle = self._read_encoder_angle(curr_carry, curr_value)
            if not (self.min_angle - 5.0 <= angle <= self.max_angle + 5.0):
                # Carry has drifted — re-zero and return tracked angle
                self._rezero_encoder(curr_carry, curr_value)
                return self.current_angle
            return angle
        except Exception:
            return self.current_angle

    def sync_from_encoder(self):
        """Read encoder and reconcile current_angle + current_pulses."""
        try:
            curr_carry, curr_value = self.motor.read_encoder()
            true_angle = self._read_encoder_angle(curr_carry, curr_value)

            if not (self.min_angle - 5.0 <= true_angle <= self.max_angle + 5.0):
                # Encoder carry has drifted — re-zero reference from tracked position
                self._rezero_encoder(curr_carry, curr_value)
                return

            if abs(true_angle - self.current_angle) > (self.max_angle - self.min_angle):
                # Implausible jump — likely glitch, keep tracked position
                print(f"[{self.name}] sync rejected jump {self.current_angle:.1f}° → {true_angle:.1f}°")
                return

            self.current_angle = true_angle
            self.current_pulses = int(round((true_angle / 360.0) * self.pulses_per_shaft_rev))
        except Exception as e:
            print(f"[{self.name}] sync failed: {e}")

    def recover_to_zero(self):
        print(f"[{self.name}] Initiating emergency recovery: Sending 'Goto 0' command...")
        try:
            self.bus._ser.reset_input_buffer()
            self.motor.zero_goto()
            print(f"[{self.name}] Waiting for motor to return to zero...")
            
            recovered = False
            for i in range(10):
                time.sleep(1.0)
                try:
                    curr_carry, curr_value = self.motor.read_encoder()
                    print(f"[{self.name}] -> Recovery encoder check: carry={curr_carry}, val={curr_value}")
                    if (curr_carry == self.zero_carry and abs(curr_value - self.zero_value) < 1500) or (curr_carry == 0 and curr_value < 10):
                        recovered = True
                        break
                except:
                    pass
                    
            if recovered:
                print(f"[{self.name}] \nRecovery successful! Motor returned to physical 0.")
                self.current_angle = 0.0
                self.current_pulses = 0
            else:
                print(f"\n[{self.name}] [FATAL] Recovery failed: Motor did not confirm return to 0 degrees.")
                print(f"[{self.name}] Angle tracking is NOT reset to protect hardware bounds. Resolve jam manually.")
        except Exception as rec_err:
            print(f"\n[{self.name}] [FATAL] Failed to execute 'Goto 0': {rec_err}. Angle tracking frozen.")


def main():
    print(f"\n{'='*80}")
    print(f"  SINGLE AXIS CONTROL - {TEST_AXIS}")
    print(f"{'='*80}\n")

    axis = None
    bus = None

    try:
        if TEST_AXIS == "TILT":
            print(f"[INIT] Connecting TILT motor on {COM_PORT_TILT}...")
            bus = MksServoBus(port=COM_PORT_TILT, baudrate=BAUD_RATE, timeout=30.0, debug=False)
            axis = PanTiltAxis(
                name="TILT",
                bus=bus,
                address=0xE1,
                gear_ratio=4.0,
                min_angle=-30.0,
                max_angle=80.0
            )
            axis.init_motor()
            print(f"[OK] TILT ready: -30° to +80°\n")

        elif TEST_AXIS == "PAN":
            print(f"[INIT] Connecting PAN motor on {COM_PORT_PAN}...")
            bus = MksServoBus(port=COM_PORT_PAN, baudrate=BAUD_RATE, timeout=30.0, debug=False)
            axis = PanTiltAxis(
                name="PAN",
                bus=bus,
                address=0xE2,
                gear_ratio=5.0,
                min_angle=-90.0,
                max_angle=90.0
            )
            axis.init_motor()
            print(f"[OK] PAN ready: -90° to +90°\n")
        else:
            print(f"[ERROR] Unknown axis: {TEST_AXIS}. Use 'TILT' or 'PAN'")
            sys.exit(1)

        print(f"Usage: '[angle] [rpm]' or just '[angle]' (default RPM=200)")
        print(f"Examples:")
        print(f"  45        -> Move to 45° @ 200 RPM")
        print(f"  -20 150   -> Move to -20° @ 150 RPM")
        print(f"  q         -> Quit\n")

        while True:
            try:
                user_input = input(f"{TEST_AXIS}> ").strip()

                if not user_input:
                    continue

                if user_input.lower() == 'q':
                    break

                parts = user_input.split()

                try:
                    target_angle = float(parts[0])
                    rpm = float(parts[1]) if len(parts) > 1 else 200.0
                except (ValueError, IndexError):
                    print("Error: Use format '[angle] [rpm]' (e.g., '45 200')")
                    continue

                print(f"  Moving to {target_angle}° @ {rpm:.0f} RPM...")
                axis.move_to(target_angle, rpm=rpm, quiet=False)

            except EOFError:
                break

    except KeyboardInterrupt:
        print("\n[STOP]")
    except Exception as e:
        print(f"\n[ERROR] {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("\n[CLEANUP]")
        try:
            if axis:
                axis.motor.stop()
                axis.motor.set_enable(False)
        except:
            pass
        try:
            if bus:
                bus.close()
        except:
            pass
        print("[OK] Done")

if __name__ == "__main__":
    main()

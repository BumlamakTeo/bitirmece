"""
Joystick control for drone tracking system.
Axis 2: angle target (-30° to +80°)
Axis 5: speed control (300 RPM @ -1.0, 165 RPM @ 0, 50 RPM @ +1.0)

Uses background thread for motor control so joystick stays responsive.
"""
import pygame
import time
import sys
import threading
from driver import MksServoBus
from pantilt import PanTiltAxis

COM_PORT_TILT = "COM10"
BAUD_RATE = 115200
AXIS_ANGLE = 2
AXIS_SPEED = 5
RPM_THRESHOLD = 150  # Use increments below this, full-distance above

class MotorController(threading.Thread):
    def __init__(self, tilt):
        super().__init__(daemon=True)
        self.tilt = tilt
        self.target_angle = 0.0
        self.target_rpm = 200
        self.running = True
        self.lock = threading.Lock()
        self.last_direction = 0  # Track direction for reversal detection

    def set_target(self, angle, rpm):
        with self.lock:
            self.target_angle = angle
            self.target_rpm = int(rpm)

    def run(self):
        while self.running:
            with self.lock:
                target = self.target_angle
                rpm = self.target_rpm

            # Check if movement needed
            angle_diff = target - self.tilt.current_angle

            if abs(angle_diff) > 0.1 and rpm > 0:
                current_direction = 1 if angle_diff > 0 else -1

                # If direction reversed, stop motor immediately
                if self.last_direction != 0 and self.last_direction != current_direction:
                    try:
                        self.tilt.motor.stop()
                        time.sleep(0.05)
                    except:
                        pass

                self.last_direction = current_direction

                try:
                    # At low RPM: use small 5° increments (responsive)
                    # At high RPM: use full distance (smooth, no vibration)
                    if rpm < RPM_THRESHOLD:
                        # Low speed: incremental control
                        increment_angle = 5.0
                        send_angle = target if abs(angle_diff) <= increment_angle else (self.tilt.current_angle + (increment_angle if angle_diff > 0 else -increment_angle))
                    else:
                        # High speed: full distance command
                        send_angle = target

                    pulses = int(abs(send_angle - self.tilt.current_angle) * self.tilt.pulses_per_shaft_rev / 360.0)
                    if pulses > 0:
                        self.tilt.motor.run_pulses(
                            rpm=rpm,
                            pulses=pulses,
                            mstep=16,
                            direction_cw=(send_angle > self.tilt.current_angle)
                        )
                        self.tilt.current_angle = send_angle
                except Exception as e:
                    print(f"[ERROR] {e}")
            else:
                self.last_direction = 0
                time.sleep(0.01)

    def stop(self):
        self.running = False

def main():
    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print("[ERROR] No joystick")
        pygame.quit()
        sys.exit(1)

    joystick = pygame.joystick.Joystick(0)
    joystick.init()

    print(f"[OK] {joystick.get_name()}")

    try:
        tilt_bus = MksServoBus(port=COM_PORT_TILT, baudrate=BAUD_RATE, timeout=30.0, debug=False)
    except Exception as e:
        print(f"[ERROR] {e}")
        pygame.quit()
        sys.exit(1)

    tilt = PanTiltAxis("TILT", tilt_bus, 0xE1, 4.0, -30.0, 80.0)
    tilt.init_motor()

    # Start background motor thread
    motor = MotorController(tilt)
    motor.start()

    print("Ready.\nAxis 2: angle (-30° to +80°)\nAxis 5: speed (300 RPM @ -1.0, 50 RPM @ +1.0)\n")

    loop_count = 0
    try:
        while True:
            pygame.event.pump()
            axis_angle = joystick.get_axis(AXIS_ANGLE)
            axis_speed = joystick.get_axis(AXIS_SPEED)

            # Map angle: -1.0 = -30°, 0 = 0°, +1.0 = 80°
            if axis_angle >= 0:
                target_angle = axis_angle * 80.0
            else:
                target_angle = axis_angle * 30.0

            # Map speed: -1.0 = 300 RPM, 0 = 175 RPM, +1.0 = 50 RPM
            rpm = 175 - (axis_speed * 125)
            rpm = max(50, min(300, rpm))

            # Send target to motor thread (non-blocking)
            motor.set_target(target_angle, rpm)

            # Print every 20 loops
            if loop_count % 20 == 0:
                print(f"Angle: {axis_angle:>7.3f} | Speed: {axis_speed:>7.3f} | "
                      f"Target: {target_angle:>7.2f}° | Current: {tilt.current_angle:>7.2f}° | RPM: {rpm:>3.0f}")

            loop_count += 1
            time.sleep(0.02)  # 50 Hz joystick read

    except KeyboardInterrupt:
        print("\n[STOP]")
    finally:
        motor.stop()
        motor.join(timeout=1)
        try:
            tilt.motor.stop()
            tilt_bus.close()
        except:
            pass
        pygame.quit()

if __name__ == "__main__":
    main()

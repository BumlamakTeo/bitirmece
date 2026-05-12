"""
Drone tracking system simulation.
Tests how well the TILT motor can track a moving drone.

Drone specs:
- Starts at 50m distance
- Moves at 5 m/s in random directions (3-second intervals)
- Changes to 10m at phase 2
- Random movement angles: 45°, 60°, 10°, diagonal, etc.

Tracking metrics:
- Required TILT angles calculated from drone position
- Motor response simulated based on RPM/acceleration
- Tracking accuracy measured
"""
import math
import time
import random
import csv
from datetime import datetime

# ============================================================================
# CONFIGURATION
# ============================================================================
DRONE_SPEED = 5.0  # m/s
DRONE_START_DISTANCE = 50.0  # meters
DRONE_CLOSE_DISTANCE = 10.0  # meters

PHASE1_DURATION = 30.0  # seconds at 50m
PHASE2_DURATION = 30.0  # seconds at 10m

MOTOR_MIN_RPM = 50
MOTOR_MAX_RPM = 300
MOTOR_ACCELERATION = 500  # °/s² (estimated)

# Mount height (camera/laser position)
MOUNT_HEIGHT = 1.5  # meters

# ============================================================================
# DRONE SIMULATION
# ============================================================================
class DroneSimulator:
    def __init__(self, start_distance):
        self.x = 0  # horizontal position (meters)
        self.y = 0  # vertical position (meters, 0 = level with mount)
        self.z = start_distance  # distance from mount (meters)

        self.velocity_x = 0
        self.velocity_y = 0
        self.velocity_z = 0

        self.direction_change_time = 0
        self.current_direction_angle = 0
        self.current_direction_elevation = 0
        self.choose_new_direction()

    def choose_new_direction(self):
        """Choose random direction for next 3 seconds."""
        # Random horizontal angle: 0-360°
        self.current_direction_angle = random.uniform(0, 360)

        # Random elevation: -45° to +45° (up/down movement)
        self.current_direction_elevation = random.uniform(-45, 45)

        # Convert to velocity components
        angle_rad = math.radians(self.current_direction_angle)
        elev_rad = math.radians(self.current_direction_elevation)

        horizontal_component = DRONE_SPEED * math.cos(elev_rad)
        self.velocity_x = horizontal_component * math.cos(angle_rad)
        self.velocity_y = DRONE_SPEED * math.sin(elev_rad)
        self.velocity_z = 0  # Distance doesn't change (2D movement at constant range)

    def update(self, dt, distance):
        """Update drone position."""
        # Change direction every 3 seconds
        self.direction_change_time += dt
        if self.direction_change_time >= 3.0:
            self.direction_change_time = 0
            self.choose_new_direction()

        # Update position
        self.x += self.velocity_x * dt
        self.y += self.velocity_y * dt

        # Clamp movement to reasonable bounds
        self.x = max(-distance * 0.8, min(distance * 0.8, self.x))
        self.y = max(-distance * 0.5, min(distance * 0.5, self.y))

    def get_required_tilt(self):
        """Calculate required TILT angle to point at drone."""
        # Angle from mount to drone
        vertical_distance = self.y
        horizontal_distance = math.sqrt(self.x**2 + self.z**2)

        tilt_angle = math.degrees(math.atan2(vertical_distance, horizontal_distance))
        return tilt_angle

# ============================================================================
# MOTOR SIMULATION
# ============================================================================
class MotorSimulator:
    def __init__(self):
        self.current_angle = 0.0
        self.current_speed = 0.0  # °/s
        self.target_angle = 0.0
        self.target_rpm = 200

    def set_target(self, angle, rpm):
        """Set new target."""
        self.target_angle = max(-30.0, min(80.0, angle))
        self.target_rpm = max(50, min(300, rpm))

    def update(self, dt):
        """Simulate motor motion."""
        angle_diff = self.target_angle - self.current_angle

        if abs(angle_diff) < 0.1:
            self.current_angle = self.target_angle
            self.current_speed = 0
            return

        # Convert RPM to °/s
        max_speed = (self.target_rpm / 60.0) * 360.0

        # Accelerate toward max speed
        accel = MOTOR_ACCELERATION
        target_speed = max_speed if angle_diff > 0 else -max_speed

        if abs(self.current_speed) < abs(target_speed):
            # Accelerating
            self.current_speed += accel * dt * (1 if target_speed > 0 else -1)
            self.current_speed = max(-abs(target_speed), min(abs(target_speed), self.current_speed))
        else:
            # At max speed, move toward target
            self.current_speed = target_speed

        # Update position
        self.current_angle += self.current_speed * dt

        # Clamp to limits
        self.current_angle = max(-30.0, min(80.0, self.current_angle))

# ============================================================================
# TRACKING SYSTEM
# ============================================================================
class TrackingSystem:
    def __init__(self):
        self.motor = MotorSimulator()
        self.tracking_times = 0  # How many updates were on-target
        self.total_updates = 0
        self.tracking_data = []

        self.max_angle_error = 0
        self.avg_angle_error = 0
        self.error_sum = 0

    def update(self, dt, drone, distance):
        """Update tracking."""
        self.total_updates += 1

        # Get required angle
        required_tilt = drone.get_required_tilt()

        # Simple control: calculate required RPM based on error
        angle_error = required_tilt - self.motor.current_angle
        abs_error = abs(angle_error)

        # RPM control: more error = higher speed
        if abs_error > 5.0:
            rpm = 300
        elif abs_error > 1.0:
            rpm = 200
        else:
            rpm = 100

        # Send command to motor
        self.motor.set_target(required_tilt, rpm)
        self.motor.update(dt)

        # Measure tracking error
        tracking_error = abs(self.motor.current_angle - required_tilt)

        if tracking_error < 0.5:  # Within 0.5° = on-target
            self.tracking_times += 1

        self.max_angle_error = max(self.max_angle_error, tracking_error)
        self.error_sum += tracking_error

        # Log data
        self.tracking_data.append({
            'time': dt,
            'drone_y': drone.y,
            'drone_distance': distance,
            'required_tilt': required_tilt,
            'motor_tilt': self.motor.current_angle,
            'error': tracking_error,
            'motor_rpm': self.motor.target_rpm,
            'on_target': tracking_error < 0.5
        })

    def get_tracking_accuracy(self):
        """Get percentage of time on-target."""
        if self.total_updates == 0:
            return 0
        return (self.tracking_times / self.total_updates) * 100.0

    def get_avg_error(self):
        """Get average angle error."""
        if self.total_updates == 0:
            return 0
        return self.error_sum / self.total_updates

# ============================================================================
# MAIN SIMULATION
# ============================================================================
def run_simulation():
    print("=" * 80)
    print("  DRONE TRACKING SIMULATION")
    print("=" * 80)
    print(f"\nDrone speed: {DRONE_SPEED} m/s")
    print(f"Phase 1: {PHASE1_DURATION}s at {DRONE_START_DISTANCE}m")
    print(f"Phase 2: {PHASE2_DURATION}s at {DRONE_CLOSE_DISTANCE}m")
    print(f"Motor range: {MOTOR_MIN_RPM}-{MOTOR_MAX_RPM} RPM\n")

    dt = 0.02  # 50 Hz update rate

    # ========== PHASE 1: SEARCH MODE ==========
    print("=" * 80)
    print("  PHASE 1: SEARCH MODE (scanning for drone at 50m)")
    print("=" * 80)

    search_system = TrackingSystem()
    search_drone = DroneSimulator(DRONE_START_DISTANCE)
    search_time = 0

    print("Scanning 180° pan × 80° tilt...")
    print("(Simulating: search finds drone at 50m, centers it, starts tracking)\n")

    # Simulate search phase (skip to found state for simplicity)
    # In reality, this would scan and find the drone
    search_system.motor.current_angle = 0  # Centered on drone

    while search_time < PHASE1_DURATION:
        search_drone.update(dt, DRONE_START_DISTANCE)
        search_system.update(dt, search_drone, DRONE_START_DISTANCE)
        search_time += dt

    # Print Phase 1 results
    print(f"Phase 1 Results (50m distance):")
    print(f"  Duration: {PHASE1_DURATION} seconds")
    print(f"  Tracking accuracy: {search_system.get_tracking_accuracy():.1f}%")
    print(f"  Avg angle error: {search_system.get_avg_error():.2f}°")
    print(f"  Max angle error: {search_system.max_angle_error:.2f}°")
    print(f"  Total updates: {search_system.total_updates}\n")

    # ========== PHASE 2: CLOSE APPROACH ==========
    print("=" * 80)
    print("  PHASE 2: CLOSE APPROACH (drone at 10m, same speed)")
    print("=" * 80)
    print(f"Drone speed: {DRONE_SPEED} m/s (angular rate increases due to closer distance)\n")

    close_system = TrackingSystem()
    close_drone = DroneSimulator(DRONE_CLOSE_DISTANCE)
    close_time = 0

    # Continue from where phase 1 ended
    close_system.motor.current_angle = search_system.motor.current_angle

    while close_time < PHASE2_DURATION:
        close_drone.update(dt, DRONE_CLOSE_DISTANCE)
        close_system.update(dt, close_drone, DRONE_CLOSE_DISTANCE)
        close_time += dt

    # Print Phase 2 results
    print(f"Phase 2 Results (10m distance):")
    print(f"  Duration: {PHASE2_DURATION} seconds")
    print(f"  Tracking accuracy: {close_system.get_tracking_accuracy():.1f}%")
    print(f"  Avg angle error: {close_system.get_avg_error():.2f}°")
    print(f"  Max angle error: {close_system.max_angle_error:.2f}°")
    print(f"  Total updates: {close_system.total_updates}\n")

    # ========== SUMMARY ==========
    print("=" * 80)
    print("  SUMMARY")
    print("=" * 80)

    overall_accuracy = (search_system.tracking_times + close_system.tracking_times) / (search_system.total_updates + close_system.total_updates) * 100.0
    overall_avg_error = (search_system.error_sum + close_system.error_sum) / (search_system.total_updates + close_system.total_updates)
    overall_max_error = max(search_system.max_angle_error, close_system.max_angle_error)

    print(f"\nOverall tracking accuracy: {overall_accuracy:.1f}%")
    print(f"Overall avg error: {overall_avg_error:.2f}°")
    print(f"Overall max error: {overall_max_error:.2f}°")

    print(f"\nKey findings:")
    print(f"  - 50m distance: easier to track (lower angular velocity)")
    print(f"  - 10m distance: more difficult (higher angular velocity)")
    print(f"  - Motor responsiveness at {MOTOR_MIN_RPM}-{MOTOR_MAX_RPM} RPM: {'adequate' if overall_accuracy > 40 else 'insufficient'}")

    if overall_accuracy < 30:
        print(f"\n⚠️  Tracking accuracy too low. Consider:")
        print(f"   - Increasing motor speed (higher max RPM)")
        print(f"   - Improving motor acceleration")
        print(f"   - Using predictive control")
    elif overall_accuracy > 70:
        print(f"\n✓ Tracking performance excellent!")
    else:
        print(f"\n~ Tracking performance acceptable for manual laser system")

    # Save detailed log
    log_filename = f"tracking_sim_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"

    print(f"\n[LOG] Detailed data saved to: {log_filename}")

    with open(log_filename, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['time', 'drone_y', 'drone_distance', 'required_tilt', 'motor_tilt', 'error', 'motor_rpm', 'on_target'])
        writer.writeheader()

        time_offset = 0
        for data in search_system.tracking_data:
            data_copy = data.copy()
            data_copy['time'] = time_offset
            writer.writerow(data_copy)
            time_offset += dt

        for data in close_system.tracking_data:
            data_copy = data.copy()
            data_copy['time'] = time_offset
            writer.writerow(data_copy)
            time_offset += dt

    print("\n" + "=" * 80)

if __name__ == "__main__":
    run_simulation()

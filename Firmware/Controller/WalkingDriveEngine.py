"""Carl motor-only walking entry point; defaults match WalkingDriveEngine.groovy."""
from DynamicWalking import DynamicWalking


class WalkingDriveEngine(DynamicWalking):
    DRIVE_TYPE = 'carl_dynamic_walking'
    SUPPORTS_DRIVE_ARC = True
    SUPPORTS_VELOCITY_ADAPTER = True
    HAS_GYROSCOPE = False

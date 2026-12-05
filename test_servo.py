
from scservo_sdk import PortHandler, COMM_SUCCESS
from scservo_sdk.sms_sts import sms_sts
import time

# ==========================================
# CONFIGURATION
# ==========================================

PORT = "COM12"
BAUDRATE = 1000000

SERVO_IDS = [1, 2, 3]

MOVE_COUNTS = 300
SPEED = 300
ACCELERATION = 25

starting_positions = {}
torque_enabled = []

# ==========================================
# INITIALIZE
# ==========================================

port = PortHandler(PORT)
servo = sms_sts(port)


def check(result, error, operation):
    if result != COMM_SUCCESS or error != 0:
        raise RuntimeError(
            f"{operation} failed: "
            f"{servo.getTxRxResult(result)}"
        )


try:

    if not port.openPort():
        raise RuntimeError("Could not open COM12")

    if not port.setBaudRate(BAUDRATE):
        raise RuntimeError("Could not set baud rate")

    print("\n================================")
    print("       THREE SERVO TEST")
    print("================================")

    # ======================================
    # 1. DETECT ALL THREE SERVOS
    # ======================================

    print("\nChecking servo communication...")

    for servo_id in SERVO_IDS:

        model, result, error = servo.ping(servo_id)

        if result != COMM_SUCCESS or error != 0:
            raise RuntimeError(
                f"Servo ID {servo_id} not detected. "
                "No motors will be moved."
            )

        print(f"Servo ID {servo_id} detected. Model: {model}")

    # ======================================
    # 2. READ INITIAL POSITIONS
    # ======================================

    print("\nReading initial positions...")

    for servo_id in SERVO_IDS:

        position, result, error = servo.ReadPos(servo_id)

        check(result, error, f"Read servo {servo_id}")

        if not 0 <= position <= 4095:
            raise RuntimeError(
                f"Unexpected position for servo {servo_id}"
            )

        starting_positions[servo_id] = position

        print(
            f"Servo {servo_id} starting position: {position}"
        )

    # ======================================
    # 3. CALCULATE SAFE TARGET POSITIONS
    # ======================================

    target_positions = {}

    for servo_id in SERVO_IDS:

        start = starting_positions[servo_id]

        target = start + MOVE_COUNTS

        if target > 4095:
            target = start - MOVE_COUNTS

        if not 0 <= target <= 4095:
            raise RuntimeError(
                f"Invalid target for servo {servo_id}"
            )

        target_positions[servo_id] = target

    # ======================================
    # 4. ENABLE TORQUE
    # ======================================

    print("\nEnabling torque...")

    for servo_id in SERVO_IDS:

        result, error = servo.write1ByteTxRx(
            servo_id, 40, 1
        )

        check(result, error, f"Enable torque on servo {servo_id}")

        torque_enabled.append(servo_id)

        print(f"Servo {servo_id}: Torque enabled")

    # ======================================
    # 5. MOVE EACH SERVO INDEPENDENTLY
    # ======================================

    print("\nMoving servos independently...")

    for servo_id in SERVO_IDS:

        start = starting_positions[servo_id]
        target = target_positions[servo_id]

        print(
            f"\nMoving servo {servo_id}: "
            f"{start} -> {target}"
        )

        result, error = servo.WritePosEx(
            servo_id,
            target,
            SPEED,
            ACCELERATION
        )

        check(result, error, f"Move servo {servo_id}")

        time.sleep(2)

        position, result, error = servo.ReadPos(servo_id)

        check(result, error, f"Verify servo {servo_id}")

        print(
            f"Servo {servo_id} actual position: {position}"
        )

    # ======================================
    # 6. RETURN ALL THREE TO STARTING POSITIONS
    # ======================================

    print("\nReturning all servos to starting positions...")

    for servo_id in SERVO_IDS:

        target = starting_positions[servo_id]

        print(f"Returning servo {servo_id} to {target}")

        result, error = servo.WritePosEx(
            servo_id,
            target,
            SPEED,
            ACCELERATION
        )

        check(result, error, f"Return servo {servo_id}")

    time.sleep(7)

    # ======================================
    # 7. VERIFY FINAL POSITIONS
    # ======================================

    print("\nFinal position verification:")

    for servo_id in SERVO_IDS:

        position, result, error = servo.ReadPos(servo_id)

        check(result, error, f"Final read servo {servo_id}")

        print(
            f"Servo {servo_id}: "
            f"Initial = {starting_positions[servo_id]}, "
            f"Final = {position}"
        )

    print("\nThree-servo test completed successfully!")

finally:

    # ======================================
    # 8. DISABLE TORQUE
    # ======================================

    print("\nDisabling torque...")

    for servo_id in torque_enabled:

        result, error = servo.write1ByteTxRx(
            servo_id, 40, 0
        )

        if result != COMM_SUCCESS or error != 0:
            print(
                f"Warning: Could not disable torque "
                f"on servo {servo_id}"
            )
        else:
            print(f"Servo {servo_id}: Torque disabled")

    if port.is_open:
        port.closePort()

    print("\nSerial connection closed.")

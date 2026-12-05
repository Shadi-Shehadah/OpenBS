
from scservo_sdk import PortHandler, COMM_SUCCESS
from scservo_sdk.sms_sts import sms_sts

PORT = "COM12"
BAUDRATE = 1000000

OLD_ID = 1
NEW_ID = 3

port = PortHandler(PORT)
servo = sms_sts(port)

try:
    if not port.openPort():
        raise RuntimeError("Could not open COM12")

    if not port.setBaudRate(BAUDRATE):
        raise RuntimeError("Could not set baud rate")

    # Check new servo
    model, result, error = servo.ping(OLD_ID)

    if result != COMM_SUCCESS:
        raise RuntimeError("New servo not detected at ID 1")

    print("Servo detected. Model:", model)

    # Disable torque
    result, error = servo.write1ByteTxRx(OLD_ID, 40, 0)
    if result != COMM_SUCCESS or error != 0:
        raise RuntimeError("Could not disable torque")

    # Unlock EEPROM
    result, error = servo.write1ByteTxRx(OLD_ID, 55, 0)
    if result != COMM_SUCCESS or error != 0:
        raise RuntimeError("EEPROM unlock failed")

    # Change ID from 1 to 3
    result, error = servo.write1ByteTxRx(OLD_ID, 5, NEW_ID)
    if result != COMM_SUCCESS or error != 0:
        raise RuntimeError("ID change failed")

    # Lock EEPROM using new ID
    result, error = servo.write1ByteTxRx(NEW_ID, 55, 1)
    if result != COMM_SUCCESS or error != 0:
        raise RuntimeError("EEPROM lock failed")

    # Verify
    model, result, error = servo.ping(NEW_ID)

    if result == COMM_SUCCESS:
        print("\nSUCCESS!")
        print("New servo ID:", NEW_ID)
        print("Model:", model)
    else:
        print("ID changed, but verification failed.")

finally:
    if port.is_open:
        port.closePort()

    print("Connection closed.")

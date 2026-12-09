# Library imports
from vex import *

# Brain
brain = Brain()

# Controller
controller = Controller(PRIMARY)

# Left motors
lmotor_1 = Motor(Ports.PORT1, GearSetting.RATIO_6_1, True)
lmotor_2 = Motor(Ports.PORT2, GearSetting.RATIO_18_1, True)
lmotor_3 = Motor(Ports.PORT3, GearSetting.RATIO_6_1, True)

lmotors = MotorGroup(lmotor_1, lmotor_2, lmotor_3)

# Right motors
rmotor_1 = Motor(Ports.PORT4, GearSetting.RATIO_18_1)
rmotor_2 = Motor(Ports.PORT5, GearSetting.RATIO_6_1)
rmotor_3 = Motor(Ports.PORT6, GearSetting.RATIO_6_1)

rmotors = MotorGroup(rmotor_1, rmotor_2, rmotor_3)

# Claw
claw = Pneumatics(brain.three_wire_port.a)

# Toggle
toggle = Pneumatics(brain.three_wire_port.b)


# Lift motors
lift_1 = Motor(Ports.PORT10, GearSetting.RATIO_6_1)
lift_2 = Motor(Ports.PORT11, GearSetting.RATIO_6_1)
lift = MotorGroup(lift_1, lift_2)
lift.set_stopping(HOLD)
lift.set_position(0)

# Lift functions
def raise_lift():
    lift.spin_to_position(5, TURNS, 50, VelocityUnits.PERCENT, wait = False)

def lower():
    lift.spin_to_position(-1, TURNS, 30, VelocityUnits.PERCENT, wait = False)

def stop():
    lift.stop()

# Claw functions
def open_claw():
    claw.open()

def close_claw():
    claw.close()

# Toggle functions
def open_toggle():
    toggle.open()

def close_toggle():
    toggle.close()

# User control
while True:
    # Set up variables for easy access
    fwd_back = controller.axis3.position()
    left_right = controller.axis4.position()

    
    # Backward
    if (fwd_back < -10):
        lmotors.spin(REVERSE, abs(fwd_back), PERCENT)
        rmotors.spin(REVERSE, abs(fwd_back), PERCENT)
    
    # Forward
    elif (fwd_back > 10):
        lmotors.spin(FORWARD, abs(fwd_back), PERCENT)
        rmotors.spin(FORWARD, abs(fwd_back), PERCENT)
    
    # Left
    elif (left_right < -10):
        lmotors.spin(REVERSE, abs(left_right)/2, PERCENT)
        rmotors.spin(FORWARD, abs(left_right)/2, PERCENT)
    
    # Right
    elif (left_right > 10):
        lmotors.spin(FORWARD, abs(left_right)/2, PERCENT)
        rmotors.spin(REVERSE, abs(left_right)/2, PERCENT)

    # Safety block
    else:
        lmotors.stop()
        rmotors.stop()
    
    # Lift
    # Raise
    controller.buttonL1.pressed(raise_lift)

    # Lower
    controller.buttonL2.pressed(lower)

    # Stop
    controller.buttonA.pressed(stop)

    # Claw
    # Open
    controller.buttonR1.pressed(open_claw)

    # Close
    controller.buttonR2.pressed(close_claw)

    # Toggle
    # Open
    controller.buttonX.pressed(open_toggle)

    # Close
    controller.buttonB.pressed(close_toggle)

    wait(20,MSEC)
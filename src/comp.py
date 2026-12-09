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
lift_1 = Motor(Ports.PORT10, GearSetting.RATIO_18_1)
lift_2 = Motor(Ports.PORT11, GearSetting.RATIO_18_1, True)
lift = MotorGroup(lift_1, lift_2)
lift.set_stopping(HOLD)
lift.set_position(0, DEGREES)

# Lift functions
def raise_lift():
    lift.spin_to_position(10, TURNS, 50, VelocityUnits.PERCENT, wait = False)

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

# Register button callbacks once
controller.buttonL1.pressed(raise_lift)
controller.buttonL2.pressed(lower)
controller.buttonA.pressed(stop)
controller.buttonR1.pressed(open_claw)
controller.buttonR2.pressed(close_claw)
controller.buttonX.pressed(open_toggle)
controller.buttonB.pressed(close_toggle)

# Autonomous
def autonomous():
    pass

# User control
def user_control():
    while True:
        # Set up variables for easy access
        fwd_back = controller.axis3.position()
        left_right = -controller.axis4.position()

        fwd_volts = fwd_back * 0.12
        turn_volts = left_right * 0.12

        if abs(fwd_volts) < 0.25:
            fwd_volts = 0
        if abs(turn_volts) < 0.25:
            turn_volts = 0

        left_volts = fwd_volts + turn_volts
        right_volts = fwd_volts - turn_volts

        max_voltage = max(abs(left_volts), abs(right_volts))
        if max_voltage > 12:
            scale = 12 / max_voltage
            left_volts *= scale
            right_volts *= scale

        lmotors.spin(REVERSE, left_volts, VOLT)
        rmotors.spin(REVERSE, right_volts, VOLT)
        
        wait(20,MSEC)

competition = Competition(user_control, autonomous)
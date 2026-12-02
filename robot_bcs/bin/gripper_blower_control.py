"""
gripper_blower_action.py
----------------------------------------------------------------------------------------------------

Description:
    This script provides an easy-to-use interface for controlling gripper and blower actions.
    It replaces the need for long ROS commands by providing a simple keyboard-based control system.
    The user can use designated keys to open/close grippers and activate/deactivate blowers.
    The script displays the current state of the grippers and blowers on the terminal screen.

Usage:
    Run the script and use the following keys to control the grippers and blowers:

    Close grippers:
    --------------------------------
    left:   middle: right:
    q       w       e

    Toggle blowers:
    --------------------------------
    left:   middle: right:
    a       s       d

    Open grippers:
    --------------------------------
    left:   middle: right:
    z       x       c

    Press CTRL-C to quit.

Author:
    Benjamin Hotte

Date:
    April 6, 2023
"""



import sys
import termios
import tty
import subprocess
import select
import atexit

LEFT_BLOWER_REG = 55
MID_BLOWER_REG = 56
RIGHT_BLOWER_REG = 57
LEFT_GRIPPER_REG = 58
MID_GRIPPER_REG = 59
RIGHT_GRIPPER_REG = 60

REGISTERS = [
    LEFT_BLOWER_REG,
    MID_BLOWER_REG,
    RIGHT_BLOWER_REG,
    LEFT_GRIPPER_REG,
    MID_GRIPPER_REG,
    RIGHT_GRIPPER_REG
]

CLEAR_TERMINAL_STR = '\033[2J\033[3J\033[H'

states = {}

msg = """
Gripper/Blower Actions

Close grippers:
--------------------------------
left:   middle: right:
q       w       e

Toggle blowers:
--------------------------------
left:   middle: right:
a       s       d

Open grippers:
--------------------------------
left:   middle: right:
z       x       c

--------------------------------
CTRL-C to quit

"""


def initialize_states():
    print("Starting the script...")
    for reg in REGISTERS:
        update_state(reg)


def update_state(reg):
    global states
    value = read_register(reg)
    if reg in [LEFT_GRIPPER_REG, MID_GRIPPER_REG, RIGHT_GRIPPER_REG]:
        reg_name = str(reg)
        reg_state = "Opened" if value==0 else "Closed"
    elif reg in [LEFT_BLOWER_REG, MID_BLOWER_REG, RIGHT_BLOWER_REG]:
        reg_name = str(reg)
        reg_state = "Deactivated" if value==0 else "Activated"
    states[reg_name] = reg_state

def get_states_msg():
    global states
    state_msg = """
           Left            Middle         Right
--------------------------------------------------
Gripper:  {0:<15} {1:<15} {2:<15}
Blower:   {3:<15} {4:<15} {5:<15}
""".format(states[str(LEFT_GRIPPER_REG)], states[str(MID_GRIPPER_REG)], states[str(RIGHT_GRIPPER_REG)],
           states[str(LEFT_BLOWER_REG)], states[str(MID_BLOWER_REG)], states[str(RIGHT_BLOWER_REG)])
    return state_msg

def display_msg():    
    global msg
    state_msg = get_states_msg()
    print(CLEAR_TERMINAL_STR, end='')
    print(msg)
    print(state_msg)
    
def disable_echo():
    global original_settings
    fd = sys.stdin.fileno()
    original_settings = termios.tcgetattr(fd)
    new_settings = termios.tcgetattr(fd)
    new_settings[3] = new_settings[3] & ~termios.ECHO
    termios.tcsetattr(fd, termios.TCSANOW, new_settings)

def enable_echo(old_settings=None):
    global original_settings
    if old_settings is None:
        old_settings = original_settings
    fd = sys.stdin.fileno()
    termios.tcsetattr(fd, termios.TCSANOW, old_settings)

def write_to_register(reg, value, msg):
    if msg:
        print(msg)
    disable_echo()
    bash_command = f"""rosservice call /nexus/write_plc_register "reg: {reg}
value: {value}" """
    subprocess.run(bash_command, shell=1, check=1)
    enable_echo()
    update_state(reg)
    display_msg()

def read_register(reg):
    disable_echo()
    bash_command = f'rosservice call /nexus/read_plc_register "reg: {reg}"'
    result = subprocess.run(bash_command, shell=True, capture_output=True, text=True)
    enable_echo()    
    output = result.stdout
    value = int(output.split(':')[1].strip())
    return value

def toggle_blower(reg, msg):
    print(msg)
    value = read_register(reg)
    value = 1 - value
    write_to_register(reg, value, None)

KEY_TO_FUNCTION = {
    'q': lambda: write_to_register(LEFT_GRIPPER_REG, 1, "Closing Left Gripper..."),
    'w': lambda: write_to_register(MID_GRIPPER_REG, 1, "Closing Middle Gripper..."),
    'e': lambda: write_to_register(RIGHT_GRIPPER_REG, 1, "Closing Right Gripper..."),
    'a': lambda: toggle_blower(LEFT_BLOWER_REG, 'Toggling Left Blower...'),
    's': lambda: toggle_blower(MID_BLOWER_REG, 'Toggling Middle Blower...'),
    'd': lambda: toggle_blower(RIGHT_BLOWER_REG, 'Toggling Right Blower...'),
    'z': lambda: write_to_register(LEFT_GRIPPER_REG, 0, "Opening Left Gripper..."),
    'x': lambda: write_to_register(MID_GRIPPER_REG, 0, "Opening Middle Gripper..."),
    'c': lambda: write_to_register(RIGHT_GRIPPER_REG, 0, "Opening Right Gripper..."),
}

def getch():
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ready, _, _ = select.select([sys.stdin], [], [], 0.1)
        if ready:
            ch = sys.stdin.read(1)
        else:
            ch = None
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return ch


if __name__ == "__main__":

    atexit.register(enable_echo)
    original_settings = None
    initialize_states()
    display_msg()
    try:
        while 1:
            key = getch()
            if key is not None:
                if ord(key) == 3:  # ASCII value for Ctrl+C
                    raise KeyboardInterrupt
                elif key in KEY_TO_FUNCTION:
                    KEY_TO_FUNCTION[key]()
    except KeyboardInterrupt:
        print("\nExiting due to Ctrl+C.")


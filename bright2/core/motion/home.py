from bright2.core.motion.constants import HOME_BODY

def execute_home(robot, stage, event):
    # Retract at the current body pose before moving lift/head.
    event('arms_home')
    robot.enable_test()
    robot.execute(stage['trajectory'], stage['start'], stage['goal'])
    robot.idle()
    event('lift_home')
    robot.move_lift()
    event('head_home')
    robot.move_head()
    robot.idle()
    return robot.wait_body(HOME_BODY, {})

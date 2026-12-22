# Leader–follower robot (2022)

University of Michigan embedded-systems team project. A pair of physical Zumo
robots used STM32F411 Nucleo boards for a leader–follower demonstration.

The leader was manually controlled and communicated directional commands using
an Arduino-driven LED unit. The follower used a PixyCam to detect the colour
signals, ultrasonic range sensing, and PWM motor commands for motion
and following behaviour. PID distance control was part of the final team demonstration.

This is a team project to which I contributed; the retained source files
document the integrated firmware rather than a complete individual work
product. The retained follower firmware snapshot implements threshold-based control.
The PID implementation demonstrated by the team is not present in these archived files;
they do not reproduce that final demonstration.

## Archive contents

- [Leader firmware](leaderbot.c): controller input, GPIO and motor PWM.
- [Follower firmware](followerbot_integrated.c): I²C camera communication,
  ultrasonic timing and motor-control logic.

These are retained source snapshots, not a standalone build. The generated
STM32 project files, board configuration, headers and dependencies are not
included. No new hardware validation or reproduction claim is made.

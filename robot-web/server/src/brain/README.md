# brain

Things the robot does by itself:

- `Jobs`: wander, patrol and go home when idle. See "Tasks" in the top README.
- `IdleTimeout`: stops ROS after some minutes without a speed command.

Speech and other behaviors of the old server may follow.

It has to work with no browser connected, so it must never import from `gateway/`. ESLint enforces that.

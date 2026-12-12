# Environment report

**Status: not yet filled in.**

Per spec Section 3.1, this must be the FIRST thing written, before any
dependency installation. Run the discovery commands listed there
(`uname -a`, `ros2 --version`, `gz sim --version`, memory/CPU checks,
etc. — use macOS-appropriate equivalents if inspecting the Mac host,
not Linux-only commands blindly) and record actual findings:

- Host OS and version
- CPU architecture (arm64 / x86_64)
- RAM
- ROS distribution selected and why
- Gazebo distribution selected and why
- RMW implementation
- GPU/rendering availability
- Whether simulation runs locally or on a remote Ubuntu host
- Exact commands used to build and launch

Do not proceed to Milestone 2 (spec Section 14) until this is complete
and the environment can launch and render a simple Gazebo world.

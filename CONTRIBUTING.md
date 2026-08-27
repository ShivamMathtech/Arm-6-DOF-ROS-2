# Contributing

Use feature branches and focused pull requests. Before submitting, run `make audit`, `colcon build --symlink-install`, and `colcon test`. New behavior requires tests and documentation. Do not add proprietary protocols, credentials, generated build output, or safety claims. Public APIs follow semantic versioning; record user-visible changes in `CHANGELOG.md`.

C++ must compile as C++17 with warnings enabled. Python follows PEP 8. Keep the control path bounded and free of blocking I/O; perform planning, logging and network operations outside control callbacks.

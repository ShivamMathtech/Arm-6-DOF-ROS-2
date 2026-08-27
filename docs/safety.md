# Safety boundary

This project is a research/development reference implementation and is not a certified industrial safety controller.

Software validation improves fault containment but cannot provide safe torque off, safe stop, safe speed, guarded-space monitoring, enabling-device behavior, or emergency stopping. A physical deployment requires a standards-based risk assessment, certified safety PLC/relays and drives, hardwired E-stops, interlocked guarding, rated sensors, validated stop distances, commissioning procedures, training and regulatory compliance.

Never expose an uncommissioned robot to people. Treat every unverified joint direction, unit, tool mass, payload, collision model, brake, watchdog and restart path as hazardous until validated.

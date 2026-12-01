"""Live monitor (separate process, ROS 2 read-only subscriptions + local web dashboard).

Isolation contract: nothing in insight_capture.recorder imports this package; the monitor never writes into a session
directory and never publishes. Killing the monitor cannot affect a recording."""

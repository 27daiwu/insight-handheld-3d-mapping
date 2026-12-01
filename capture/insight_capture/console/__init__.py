"""宸镜 Insight Capture Console: local Web control plane on top of the existing CLI (never a second recorder).

Design rules (see capture/WEB_CONSOLE_API.md):
* The recorder runs as a detached supervisor (own session) started by `insight-capture record`; the console only *launches* CLI
  sub-commands from a fixed whitelist and *reads* session.json / manifest.json / delivery.json / process state from disk.
  Closing the browser, reloading it, or restarting the console cannot affect a recording.
* Nothing here keeps authoritative state in memory: every API answer is recomputed from the filesystem and the process table.
* Nothing here writes into a session directory except through the CLI (record/stop/deliver/inspect --repair)."""
CONSOLE_VERSION = "1.0"

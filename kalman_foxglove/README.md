# Kalman Foxglove
**What is foxglove?** - Look it up [here](https://foxglove.dev/). It's basically a RViz, but more complicated, with more stuff and it's what's actually being used with more advanced projects. RViz - quickly spin up something. FoxGlove - you have a polished industry grade panel with all the options to break stuff in new fun places.

**Is it just visualization?** - Apparently we're gonna move whole ground station to it. FoxGlove allows us to write plugins/extensions/panels/whatnot in TypeScript and has their own api for subscribing and doing other things with ROS2 directly from TypeScript without making any sort of middleman or whatever other fixes and hacks. For now the main thing is to move stuff from RViz to FoxGlove (which is pretty much done).

**What's this package?** - It contains only premade layouts for foxglove and a launch script for foxglove bridge. It doesn't contain code or anything like that.

# How to run it?

- You have to have **FoxGlove Studio** installed on your host machine (not really since you can use [studio.foxglove.dev](https://studio.foxglove.dev/), but the installed desktop app is better, especially when you're working offline). FoxGlove will ask you to make a free account, and since their website panel doesn't work on firefox, you need to have some kind of chromium based browser (for logging in).

- Launch **FoxGlove Bridge** (and auto-launch FoxGlove Studio on the host) using:
  ```bash
  ros2 launch kalman_foxglove foxglove.launch.py
  ```
  When run inside Distrobox, the launch file automatically uses `distrobox-host-exec` to start Foxglove Studio on the host (`foxglove-studio`, falling back to `xdg-open` for the `foxglove://` URI handler) and connects it to `ws://localhost:8765`.

- Useful launch arguments:
  - `launch_studio:=false` — start only `foxglove_bridge` (e.g. on the rover or if you want to connect manually / via browser).
  - `launch_bridge:=false host:=<rover-ip>` — open Foxglove Studio on the host and connect directly to a remote rover's bridge.
  - `port:=8765` — override the WebSocket port.
  - `studio_cmd:=/path/to/Foxglove.AppImage` — override the host executable if Foxglove Studio isn't in `PATH` and doesn't register `foxglove://`.

- **Manual connection** (if you disabled auto-launch or use the web app): click **"Open Connection"** on the top right near "Open local file(s)", select **Foxglove WebSocket**, and connect to `ws://localhost:8765` (or `ws://<rover-ip>:8765`).

# Cafe butler robot: every command, in order

Open terminals with Ctrl+Alt+T. Run part A once.

## A. Install the new files (once)
```bash
cd ~/Downloads
unzip -o cafe_butler_src.zip -d ~/cafe_ws/src      # replaces cafe_butler/, adds butler_interfaces/
ls ~/cafe_ws/src                                    # cafe_butler  butler_interfaces  COMMANDS.md
grep -q "cafe_ws/install/setup.bash" ~/.bashrc || echo "source ~/cafe_ws/install/setup.bash" >> ~/.bashrc
grep -q "TURTLEBOT3_MODEL" ~/.bashrc || echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
source ~/.bashrc
cd ~/cafe_ws && rm -rf build install log
colcon build --symlink-install && source install/setup.bash
```
Build must end with `2 packages finished`.

## B. Make the map (once, skip if maps/cafe.yaml already exists)
```bash
ls ~/cafe_ws/src/cafe_butler/maps
```
If empty, use 4 terminals:
```bash
# T1
ros2 launch cafe_butler cafe_world.launch.py
# T2
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
# T3
rviz2          # Fixed Frame: map. Add Map (/map), LaserScan (/scan), TF
# T4  (press z a few times first, drive slowly round every table and back to the start)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```
Save, then close everything (Ctrl+C in all 4) and rebuild:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/cafe_ws/src/cafe_butler/maps/cafe
pkill -9 gzserver; pkill -9 gzclient
cd ~/cafe_ws && colcon build --symlink-install && source install/setup.bash
```

## C. Run the whole demo (one command)
```bash
pkill -9 gzserver; pkill -9 gzclient
ros2 launch cafe_butler cafe_butler.launch.py
```
Wait until the terminal shows `[IDLE] home`. In RViz the robot should sit on the map at home.
If it is not localised, click 2D Pose Estimate at home (0, 0) facing +x.

## D. Control terminal (open a second terminal)
```bash
ros2 topic echo /butler/status          # live state (optional third terminal)
```
Short forms used below:
```bash
ORDER()   { ros2 service call /butler/place_order  butler_interfaces/srv/PlaceOrder  "{tables: [$1]}"; }
CANCEL()  { ros2 service call /butler/cancel_order butler_interfaces/srv/CancelOrder "{table: $1}"; }
CONFIRM() { ros2 service call /butler/confirm      butler_interfaces/srv/Confirm     "{location: '$1'}"; }
```
Paste those three lines once per terminal.

## E. The 7 test cases
| # | Do this | Expected path |
|---|---|---|
| 1 | `ros2 param set /butler_node require_confirmation false` then `ORDER 1` | home → kitchen → table1 → home |
| 2 | `ros2 param set /butler_node require_confirmation true` then `ORDER 2`, confirm nothing | home → kitchen, waits 15 s → home |
| 3a | `ORDER 3`, do not confirm at kitchen | kitchen, timeout → home |
| 3b | `ORDER 3`, at kitchen run `CONFIRM kitchen`, do not confirm at table | kitchen → table3, timeout → kitchen → home |
| 4a | `ORDER 2`, `CONFIRM kitchen`, while driving to the table run `CANCEL 2` | → kitchen → home |
| 4b | `ORDER 2`, while driving to the kitchen run `CANCEL 2` | → home |
| 5 | `ORDER 1,2,3`, `CONFIRM kitchen`, then `CONFIRM table1`, `CONFIRM table2`, `CONFIRM table3` at each table | kitchen → table1 → table2 → table3 → home |
| 6 | `ORDER 1,2,3`, `CONFIRM kitchen`, skip table1, confirm table2 and table3 | kitchen → t1 (timeout) → t2 → t3 → kitchen → home |
| 7 | `ORDER 1,2,3`, `CONFIRM kitchen`, then `CANCEL 2`, confirm table1 and table3 | kitchen → t1 → t3 → kitchen → home |

Tip for the video: `ros2 param set /butler_node confirmation_timeout 10.0` to keep it short.

## F. Commit and push after each milestone
```bash
cd ~/cafe_ws/src
git add -A
git commit -m "Milestone N: <what works>"
git push
```

## G. If something fails
| Message | Fix |
|---|---|
| Package 'cafe_butler' not found | `source ~/cafe_ws/install/setup.bash` |
| gzserver process has died, exit 255 | `pkill -9 gzserver; pkill -9 gzclient`, launch again |
| `canonicalize_version` error on build | `pip3 install --user setuptools==58.2.0` |
| map_server cannot open cafe.yaml | Part B not done, or no rebuild after saving the map |
| Butler stuck at WAITING_FOR_NAV2 | Nav2 still starting, or the map is missing |
| Robot drives to the wrong place | Check the poses in `config/cafe.yaml` against the map |

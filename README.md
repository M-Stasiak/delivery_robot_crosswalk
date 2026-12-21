# delivery_robot_crosswalk  — Robot kurierski na przejściu dla pieszych

## Uruchomienie

**Terminal 1 — Symulacja**

```bash
ros2 launch crosswalk_sim sim.launch.py
```

**Terminal 2 — Serwer akcji**

```bash
ros2 run delivery_robot_crosswalk crosswalk_server.py --ros-args -p use_sim_time:=true
```

**Terminal 3 — Rozpoczęcie przejazdu przez akcję ROS 2**

Po wyświetleniu komunikatu `Goal received` w terminalu 2 wyślij żądanie przejazdu.

```bash
ros2 action send_goal /crosswalk delivery_robot_crosswalk/action/Crosswalk "{timeout_sec: 300.0}" --feedback
```
